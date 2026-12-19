# Copyright (c) 2026, Team SOBITS
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
#
# * Neither the name of the copyright holder nor the names of its
#   contributors may be used to endorse or promote products derived from this
#   software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""
Inference visualizer: what the policy predicted vs what the robot did, in a Rerun web viewer.

Reads the deploy node's ~/action_chunk feed, TF, the commanded EE targets, joint states and
the model's input cameras. One recording per episode (deploy ~/status), optionally saved as .rrd.
"""

from collections import deque
import os
from typing import Deque, Dict, Optional, Tuple

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import rerun as rr
from sensor_msgs.msg import CompressedImage, Image, JointState
from sobits_interfaces.msg import VlaStatus
from sobits_vla_visualization import rerun_scene as rs
from sobits_vla_visualization.chunk_track import Chunk, quat_to_matrix
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import tf2_ros
import yaml


class InferenceViz(Node):

    def __init__(self) -> None:
        super().__init__('sobits_vla_inference_viz')
        p = self.declare_parameter
        robot = p('robot', 'yubi_floating').value
        deploy = p('deploy_node', 'sobits_vla_deploy').value
        self._fixed = p('fixed_frame', 'base_footprint').value
        self._extra_cams = list(p('extra_cameras', ['']).value)
        self._target_topic = p('pose_target_topic', '/{robot}/hand_{side}/pose_target').value
        self._trail_s = float(p('trail_s', 8.0).value)
        self._history = int(p('history_chunks', 4).value)
        self._image_hz = float(p('image_hz', 10.0).value)
        save_dir = os.path.expanduser(p('save_dir', '').value)
        bind_ip = p('bind_ip', '127.0.0.1').value
        web_port = int(p('web_port', 9090).value)
        grpc_port = int(p('grpc_port', 9876).value)
        self._robot = robot

        # The relay lives as long as the recording it was started on: keep that one for good.
        self._server_rec = rr.RecordingStream(rs.APP_ID, recording_id='relay')
        url = rr.serve_relay(grpc_port=grpc_port, bind_ip=bind_ip, server_memory_limit='4GiB',
                             recording=self._server_rec)
        rr.serve_web_viewer(bind_ip=bind_ip, web_port=web_port, open_browser=False, connect_to=url)
        self.get_logger().info(f'Rerun viewer: http://{bind_ip}:{web_port}  (gRPC {url})')
        self._rec = rs.Recorder(url, save_dir)

        self._urdf_path = ''
        self._limits: Dict[str, Tuple[float, float]] = {}
        self._static_tf: Dict[str, tuple] = {}
        self._chunk: Optional[Chunk] = None
        self._prev: Dict[str, Deque[np.ndarray]] = {}
        self._meas: Dict[str, Deque[Tuple[int, np.ndarray]]] = {}
        self._cmd: Dict[str, Deque[Tuple[int, np.ndarray]]] = {}
        self._joints: Dict[str, float] = {}
        self._cams: Dict[str, str] = {}
        self._cam_last: Dict[str, int] = {}
        self._target_subs: Dict[str, object] = {}
        self._tf_last: Dict[str, int] = {}
        self._root_tcp: Dict[str, np.ndarray] = {}
        self._chunk_live = False
        self._episode = 0
        self._start_recording('idle')

        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, f'/{robot}/robot_description', self._on_urdf, latched)
        self.create_subscription(TFMessage, '/tf', lambda m: self._on_tf(m, False), 100)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self._on_tf(m, True),
                                 static_qos)
        self.create_subscription(String, f'/{robot}/{deploy}/action_chunk', self._on_chunk, 10)
        self.create_subscription(VlaStatus, f'/{robot}/{deploy}/status', self._on_status, latched)
        self.create_subscription(JointState, f'/{robot}/joint_states', self._on_joints, 10)
        for topic in self._extra_cams:
            if topic:
                self._subscribe_camera(topic.split('/')[-4] if topic.count('/') >= 4
                                       else topic.strip('/').replace('/', '_'), topic)
        self.create_timer(1.0 / float(p('tick_hz', 20.0).value), self._tick)

    # ---- recordings -------------------------------------------------------------------
    def _blueprint(self):
        sides = self._chunk.sides() if self._chunk else []
        return rs.blueprint(self._fixed, list(self._cams), sides)

    def _start_recording(self, name: str) -> None:
        self._rec.start(name, self._blueprint())
        if self._urdf_path:
            rs.log_urdf(self._rec, self._urdf_path)
        for args in self._static_tf.values():
            rs.log_transform(self._rec, *args, static=True)
        self._bind_ee_frames()
        for store in (self._prev, self._meas, self._cmd):
            store.clear()

    def _bind_ee_frames(self) -> None:
        if self._chunk is None:
            return
        frames = {}
        for side in self._chunk.sides():
            ref = self._chunk.ee_frames.get(side, [None, self._fixed])[1]
            for leaf in ('path', 'rows', 'previous', 'axes'):
                frames[f'/ee/{side}/chunk/{leaf}'] = ref
            for kind in ('meas', 'cmd'):
                for leaf in ('trail', 'now'):
                    frames[f'/ee/{side}/{kind}/{leaf}'] = self._fixed
            shade = {k: v.get(side, rs.COLORS[k]) for k, v in rs.SIDE_ERR_COLORS.items()}
            rs.style_series(self._rec, f'/plots/err/{side}/chunk', shade['chunk'],
                            f'{side}: chunk row due - measured')
            rs.style_series(self._rec, f'/plots/err/{side}/cmd', shade['cmd'],
                            f'{side}: commanded - measured')
            for a, col in zip('xyz', rs.AXIS_COLORS):
                rs.style_series(self._rec, f'/plots/pos/{side}/{a}/pred', col, f'{a} predicted',
                                dashed=True)
                rs.style_series(self._rec, f'/plots/pos/{side}/{a}/meas', col, f'{a} measured')
        rs.bind_frames(self._rec, frames)

    def _on_status(self, msg: VlaStatus) -> None:
        if msg.event == VlaStatus.EVENT_STARTED:
            self._episode += 1
            name = f'{msg.episode_name or "episode_%d" % self._episode}_{msg.task_name}'.strip('_')
            self._start_recording(name)
            self._chunk_live = True
            self._rec.set_time(Time.from_msg(msg.stamp).nanoseconds)
            rs.log_text(self._rec, f'start {name} policy={msg.policy}')
            self.get_logger().info(f'recording {name} {self._rec.path}')
        elif msg.event in (VlaStatus.EVENT_STOPPED, VlaStatus.EVENT_EPISODE_DONE):
            self._rec.set_time(Time.from_msg(msg.stamp).nanoseconds)
            rs.log_text(self._rec, f'stop outcome={msg.outcome} steps={msg.steps}', 'WARN')
            # The reset moves the hands home; a stale chunk there would read as a tracking miss.
            rs.clear_ee(self._rec)
            self._chunk_live = False
            for store in (self._prev, self._meas, self._cmd):
                store.clear()
            self._rec.flush()

    # ---- inputs -----------------------------------------------------------------------
    def _on_urdf(self, msg: String) -> None:
        self._urdf_path = rs.write_urdf(msg.data)
        self._limits = rs.joint_limits(self._urdf_path)
        rs.log_urdf(self._rec, self._urdf_path)

    def _on_tf(self, msg: TFMessage, static: bool) -> None:
        for tf in msg.transforms:
            child = tf.child_frame_id.lstrip('/')
            t_ns = Time.from_msg(tf.header.stamp).nanoseconds
            if not static:
                # TF arrives far above the control rate; 30 Hz per frame is plenty to watch.
                if t_ns - self._tf_last.get(child, -10**18) < 33_000_000:
                    continue
                self._tf_last[child] = t_ns
            tr, q = tf.transform.translation, tf.transform.rotation
            args = (tf.header.frame_id.lstrip('/'), child, [tr.x, tr.y, tr.z],
                    [q.x, q.y, q.z, q.w])
            if static:
                self._static_tf[child] = args
            else:
                self._rec.set_time(t_ns)
            rs.log_transform(self._rec, *args, static=static)

    def _on_joints(self, msg: JointState) -> None:
        self._joints.update(zip(msg.name, msg.position))

    def _on_chunk(self, msg: String) -> None:
        chunk = Chunk.from_json(msg.data)
        first = self._chunk is None
        old = self._chunk
        self._chunk = chunk
        if first:
            for name, topic in chunk.cameras.items():
                self._subscribe_camera(name, topic)
            self._bind_ee_frames()
            rr.send_blueprint(self._blueprint(), recording=self._rec.rec)
        self._rec.set_time(chunk.stamp_ns)
        self._chunk_live = True
        for side in chunk.sides():
            self._ensure_target_sub(side)
            prev = self._prev.setdefault(side, deque(maxlen=self._history))
            if old is not None and side in old.sides():
                prev.append(old.positions(side))
            key = chunk.grip_key(side)
            rs.log_chunk(self._rec, side, chunk, prev, self._limits.get(key) if key else None)

    def _ensure_target_sub(self, side: str) -> None:
        if not self._target_topic or side in self._target_subs:
            return
        topic = self._target_topic.format(robot=self._robot, side=side)
        self._target_subs[side] = self.create_subscription(
            PoseStamped, topic, lambda m, s=side: self._on_target(m, s), 10)

    def _on_target(self, msg: PoseStamped, side: str) -> None:
        """pose_target drives the hand root; shift it to the TCP so it compares with the chunk."""
        tcp = self._chunk.ee_frames.get(side, [None])[0] if self._chunk else None
        T_root_tcp = self._root_to_tcp(tcp) if tcp else None
        if T_root_tcp is None:
            return
        q, t = msg.pose.orientation, msg.pose.position
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        T[:3, 3] = [t.x, t.y, t.z]
        p = (T @ T_root_tcp)[:3, 3]
        frame = msg.header.frame_id.lstrip('/')
        if frame and frame != self._fixed:
            M = self._lookup(self._fixed, frame)
            if M is None:
                return
            p = M[:3, :3] @ p + M[:3, 3]
        self._push(self._cmd, side, Time.from_msg(msg.header.stamp).nanoseconds, p)

    def _root_to_tcp(self, tcp: str) -> Optional[np.ndarray]:
        """Hand root = the frame on the TCP's TF chain whose parent is the fixed frame."""
        if tcp in self._root_tcp:
            return self._root_tcp[tcp]
        parents = {k: v.get('parent') for k, v in
                   (yaml.safe_load(self._tf_buffer.all_frames_as_yaml()) or {}).items()}
        root, seen = tcp, set()
        while parents.get(root) not in (None, self._fixed) and root not in seen:
            seen.add(root)
            root = parents[root]
        if parents.get(root) != self._fixed:
            return None
        M = self._lookup(root, tcp)
        if M is not None:
            self._root_tcp[tcp] = M
        return M

    def _lookup(self, target: str, source: str) -> Optional[np.ndarray]:
        try:
            tf = self._tf_buffer.lookup_transform(target, source, Time()).transform
        except tf2_ros.TransformException:
            return None
        M = np.eye(4)
        M[:3, :3] = quat_to_matrix(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w)
        M[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
        return M

    def _subscribe_camera(self, name: str, topic: str) -> None:
        if name in self._cams:
            return
        self._cams[name] = topic
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        compressed = topic.endswith('compressed')
        self.create_subscription(CompressedImage if compressed else Image, topic,
                                 lambda m, n=name: self._on_image(m, n), qos)
        rr.send_blueprint(self._blueprint(), recording=self._rec.rec)

    def _on_image(self, msg, name: str) -> None:
        t_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if t_ns - self._cam_last.get(name, -10**18) < 1e9 / self._image_hz:
            return
        self._cam_last[name] = t_ns
        self._rec.set_time(t_ns)
        if isinstance(msg, CompressedImage):
            rs.log_image(self._rec, name, bytes(msg.data), msg.format)
            return
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        rs.log_image(self._rec, name, b'', array=arr[:, :, ::-1] if 'bgr' in msg.encoding else arr)

    # ---- per tick: measured TCP, trails, errors -------------------------------------
    def _push(self, store, side: str, t_ns: int, p: np.ndarray) -> None:
        trail = store.setdefault(side, deque())
        trail.append((t_ns, p))
        while trail and t_ns - trail[0][0] > self._trail_s * 1e9:
            trail.popleft()

    def _tick(self) -> None:
        chunk = self._chunk
        if chunk is None or not self._chunk_live:
            return
        for side in chunk.sides():
            tcp, ref = chunk.ee_frames.get(side, [None, self._fixed])
            if not tcp:
                continue
            try:
                tf = self._tf_buffer.lookup_transform(ref, tcp, Time())
            except tf2_ros.TransformException:
                continue
            t_ns = Time.from_msg(tf.header.stamp).nanoseconds
            tr = tf.transform.translation
            p_ref = np.array([tr.x, tr.y, tr.z])
            if ref == self._fixed:
                p_fixed = p_ref
            else:
                M = self._lookup(self._fixed, tcp)
                if M is None:
                    continue
                p_fixed = M[:3, 3]
            self._push(self._meas, side, t_ns, p_fixed)
            self._rec.set_time(t_ns)
            rs.log_trail(self._rec, f'/ee/{side}/meas', [q for _, q in self._meas[side]],
                         rs.COLORS['meas'])
            rs.log_trail(self._rec, f'/ee/{side}/cmd', [q for _, q in self._cmd.get(side, [])],
                         rs.COLORS['cmd'])
            self._log_errors(chunk, side, t_ns, p_ref, p_fixed)

    def _log_errors(self, chunk: Chunk, side: str, t_ns: int, p_ref, p_fixed) -> None:
        i = chunk.row_index_at(t_ns) if self._chunk_live else None
        if i is not None:
            pred = chunk.positions(side)[i]
            rs.log_scalar(self._rec, f'/plots/err/{side}/chunk',
                          float(np.linalg.norm(pred - p_ref)))
            for a, v_pred, v_meas in zip('xyz', pred, p_ref):
                rs.log_scalar(self._rec, f'/plots/pos/{side}/{a}/pred', v_pred)
                rs.log_scalar(self._rec, f'/plots/pos/{side}/{a}/meas', v_meas)
            key = chunk.grip_key(side)
            if key:
                rs.log_scalar(self._rec, f'/plots/grip/{key}/pred', chunk.column(key)[i])
                if key in self._joints:
                    rs.log_scalar(self._rec, f'/plots/grip/{key}/meas', self._joints[key])
        cmd = self._cmd.get(side)
        if cmd:
            rs.log_scalar(self._rec, f'/plots/err/{side}/cmd',
                          float(np.linalg.norm(cmd[-1][1] - p_fixed)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InferenceViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._rec.flush()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
