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
Inference visualizer: what the policy predicted vs what was sent vs what the robot did.

Robot-agnostic: everything robot-specific comes from the deploy node's feed (~/action_chunk:
chunk rows, EE frames, cameras, joint-states topic, the state the model saw; ~/action_sent:
each control tick as sent) plus robot_description and TF. EE models are drawn from their ee.*
keys; joint models through URDF forward kinematics. One Rerun recording per episode.
"""

from collections import deque
import json
import os
from typing import Deque, Dict, List, Optional, Tuple

from geometry_msgs.msg import TransformStamped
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
from sobits_vla_visualization import ghost_mesh
from sobits_vla_visualization import rerun_scene as rs
from sobits_vla_visualization.chunk_track import Chunk, ee_pose_from, is_grip_key, quat_to_matrix
from sobits_vla_visualization.kinematics import Kinematics
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import tf2_ros

Pose = np.ndarray  # 4x4


def _tf_matrix(tf: TransformStamped) -> Pose:
    r, t = tf.transform.rotation, tf.transform.translation
    m = np.eye(4)
    m[:3, :3] = quat_to_matrix(r.x, r.y, r.z, r.w)
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def key_kind(key: str) -> str:
    """Classify an action key: ee | grip | base | joint."""
    if key.startswith('ee.'):
        return 'ee'
    if key.endswith('.vel'):
        return 'base'
    return 'grip' if is_grip_key(key) else 'joint'


class InferenceViz(Node):

    def __init__(self) -> None:
        super().__init__('sobits_vla_inference_viz')
        p = self.declare_parameter
        robot = p('robot', 'yubi_floating').value
        deploy = p('deploy_node', 'sobits_vla_deploy').value
        self._fixed = p('fixed_frame', 'base_footprint').value
        self._extra_cams = [c for c in p('extra_cameras', ['']).value if c]
        self._trail_s = float(p('trail_s', 8.0).value)
        self._history = int(p('history_chunks', 4).value)
        self._image_hz = float(p('image_hz', 10.0).value)
        self._ghost = str(p('ghost', 'end').value)  # end | due | off
        self._view_distance = float(p('view_distance', 0.7).value)
        desc_topic = p('robot_description_topic', '/{robot}/robot_description').value
        self._js_topic = p('joint_states_topic', '').value
        save_dir = os.path.expanduser(p('save_dir', '').value)
        bind_ip = p('bind_ip', '127.0.0.1').value
        self._robot = robot

        # The relay lives as long as the recording it was started on: keep that one for good.
        self._server_rec = rr.RecordingStream(rs.APP_ID, recording_id='relay')
        url = rr.serve_relay(grpc_port=int(p('grpc_port', 9876).value), bind_ip=bind_ip,
                             server_memory_limit='4GiB', recording=self._server_rec)
        web_port = int(p('web_port', 9090).value)
        rr.serve_web_viewer(bind_ip=bind_ip, web_port=web_port, open_browser=False, connect_to=url)
        self.get_logger().info(f'Rerun viewer: http://{bind_ip}:{web_port}  (gRPC {url})')
        self._rec = rs.Recorder(url, save_dir)

        self._urdf_path = ''
        self._ghost_meshes: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        self._kin: Optional[Kinematics] = None
        self._limits: Dict[str, Tuple[float, float]] = {}
        self._static_tf: Dict[str, tuple] = {}
        self._tf_last: Dict[str, int] = {}
        self._chunk: Optional[Chunk] = None
        self._chunk_live = False
        self._pred: Dict[str, Tuple[np.ndarray, Optional[np.ndarray]]] = {}
        self._prev: Dict[str, Deque[np.ndarray]] = {}
        self._meas: Dict[str, Deque[Tuple[int, np.ndarray]]] = {}
        self._cmd: Dict[str, Deque[Tuple[int, np.ndarray]]] = {}
        self._sent_tcp: Dict[str, np.ndarray] = {}
        self._joints: Dict[str, float] = {}
        self._styled: set = set()
        self._cams: Dict[str, str] = {}
        self._cam_last: Dict[str, int] = {}
        self._js_sub = None
        self._look_at: Optional[np.ndarray] = None
        self._episode = 0
        self._start_recording('idle', save=False)

        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, desc_topic.format(robot=robot), self._on_urdf, latched)
        self.create_subscription(TFMessage, '/tf', lambda m: self._on_tf(m, False), 100)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self._on_tf(m, True),
                                 static_qos)
        self.create_subscription(String, f'/{robot}/{deploy}/action_chunk', self._on_chunk, 10)
        self.create_subscription(String, f'/{robot}/{deploy}/action_sent', self._on_sent, 50)
        self.create_subscription(VlaStatus, f'/{robot}/{deploy}/status', self._on_status, latched)
        if self._js_topic:
            self._subscribe_joints(self._js_topic.format(robot=robot))
        for topic in self._extra_cams:
            parts = [s for s in topic.split('/') if s]
            self._subscribe_camera(parts[1] if len(parts) > 2 else '_'.join(parts), topic)
        self.create_timer(1.0 / float(p('tick_hz', 20.0).value), self._tick)

    # ---- recordings -------------------------------------------------------------------
    def _blueprint(self):
        c = self._chunk
        sides = c.all_sides() if c else []
        kinds = {key_kind(k) for k in c.keys} if c else set()
        return rs.blueprint(self._fixed, list(self._cams), sides,
                            'joint' in kinds, 'base' in kinds, self._look_at, self._view_distance)

    def _start_recording(self, name: str, save: bool = True) -> None:
        self._rec.start(name, self._blueprint(), save)
        self._styled.clear()
        if self._urdf_path:
            self._log_models()
        for args in self._static_tf.values():
            rs.log_transform(self._rec, *args, static=True)
        self._bind_ee_frames()
        for store in (self._prev, self._meas, self._cmd):
            store.clear()
        self._chunk = None  # else the first period / jump spans the reset

    def _log_models(self) -> None:
        rs.log_urdf(self._rec, self._urdf_path)
        if self._ghost_meshes:
            rs.log_ghost_meshes(self._rec, self._ghost_meshes)

    def _bind_ee_frames(self) -> None:
        if self._chunk is None:
            return
        frames = {}
        for side in self._chunk.all_sides():
            ref = self._frames(side)[1]
            for leaf in ('path', 'rows', 'switch', 'previous', 'axes', 'done', 'due', 'error'):
                frames[f'/ee/{side}/chunk/{leaf}'] = ref
            frames[f'/ee/{side}/belief'] = ref
            for kind in ('meas', 'cmd'):
                for leaf in ('trail', 'now'):
                    frames[f'/ee/{side}/{kind}/{leaf}'] = self._fixed
        rs.bind_frames(self._rec, frames)

    def _style(self, path: str, color, name: str, width: float = 2.0) -> None:
        if path not in self._styled:
            self._styled.add(path)
            rs.style_series(self._rec, path, color, name, width)

    def _on_status(self, msg: VlaStatus) -> None:
        t_ns = Time.from_msg(msg.stamp).nanoseconds
        if msg.event == VlaStatus.EVENT_STARTED:
            self._episode += 1
            name = f'{msg.episode_name or "episode_%d" % self._episode}_{msg.task_name}'.strip('_')
            self._start_recording(name)
            self._chunk_live = True
            self._rec.set_time(t_ns)
            rs.log_text(self._rec, f'start {name} policy={msg.policy}')
            self.get_logger().info(f'recording {name} {self._rec.path}')
        elif msg.event in (VlaStatus.EVENT_STOPPED, VlaStatus.EVENT_EPISODE_DONE):
            self._rec.set_time(t_ns)
            rs.log_text(self._rec, f'stop outcome={msg.outcome} steps={msg.steps}', 'WARN')
            # The reset moves the robot home; a stale chunk there would read as a tracking miss.
            rs.clear(self._rec, '/ee')
            rs.clear(self._rec, '/ghost/tf')
            self._chunk_live = False
            for store in (self._prev, self._meas, self._cmd):
                store.clear()
            self._sent_tcp.clear()
            self._rec.flush()
            # Close the episode file: cameras and TF between episodes would grow it without end.
            self._start_recording('idle', save=False)

    # ---- robot model, TF, joints ------------------------------------------------------
    def _on_urdf(self, msg: String) -> None:
        self._urdf_path = rs.write_urdf(msg.data)
        try:
            self._kin = Kinematics(msg.data)
        except Exception as ex:  # noqa: BLE001 -- a malformed description only costs FK
            self.get_logger().warn(f'URDF not parsed for FK: {ex}')
            self._kin = None
        self._limits = rs.joint_limits(self._urdf_path)
        self._ghost_meshes = self._load_ghost(self._urdf_path)
        self._log_models()

    def _load_ghost(self, urdf_path: str) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
        if self._ghost == 'off':
            return {}
        with open(urdf_path) as f:
            meshes, skipped = ghost_mesh.link_meshes(f.read())
        if skipped:
            self.get_logger().info(f'ghost: {len(skipped)} non-STL meshes left out')
        return {link: ghost_mesh.flat_normals(v, f)
                for link, (v, f) in ghost_mesh.simplify_all(meshes).items()}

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
            args = (f'/{"tf_static" if static else "tf"}/{child}', tf.header.frame_id.lstrip('/'),
                    child, [tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w])
            if static:
                self._static_tf[child] = args
            else:
                self._rec.set_time(t_ns)
            rs.log_transform(self._rec, *args, static=static)

    def _subscribe_joints(self, topic: str) -> None:
        if self._js_sub is None and topic:
            self._js_sub = self.create_subscription(JointState, topic, self._on_joints, 10)

    def _on_joints(self, msg: JointState) -> None:
        self._joints.update(zip(msg.name, msg.position))

    def _lookup(self, target: str, source: str, t_ns: Optional[int] = None) -> Optional[Pose]:
        for stamp in ([Time(nanoseconds=t_ns)] if t_ns else []) + [Time()]:
            try:
                return _tf_matrix(self._tf_buffer.lookup_transform(target, source, stamp))
            except tf2_ros.TransformException:
                continue
        return None

    def _frames(self, side: str) -> List[str]:
        """[tcp, reference] of an EE; the reference defaults to the fixed frame."""
        f = (self._chunk.ee_frames.get(side) if self._chunk else None) or ['', self._fixed]
        return [f[0], f[1] or self._fixed]

    def _floating_measured(self) -> Dict[str, Pose]:
        """Floating joints (free hands) as TF has them now, for FK through them."""
        out = {}
        for j in (self._kin.joints.values() if self._kin else []):
            if j.type == 'floating':
                m = self._lookup(j.parent, j.child)
                if m is not None:
                    out[j.name] = np.linalg.inv(j.origin) @ m
        return out

    def _tcp_from(self, values: Dict[str, float], side: str) -> Optional[Pose]:
        """TCP pose in the EE reference frame: from ee.* keys, else FK of the joint values."""
        m = ee_pose_from(values, side)
        if m is not None:
            return m
        tcp, ref = self._frames(side)
        k = self._kin
        if k is None or not tcp or not (k.has(tcp) and k.has(ref)):
            return None
        if not any(j.name in values for j in k.chain(tcp)):
            return None
        return k.relative(ref, tcp, {**self._joints, **values}, self._floating_measured())

    # ---- chunks -----------------------------------------------------------------------
    def _on_chunk(self, msg: String) -> None:
        chunk = Chunk.from_json(msg.data)
        old, self._chunk = self._chunk, chunk
        if old is None:
            for name, topic in chunk.cameras.items():
                self._subscribe_camera(name, topic)
            self._subscribe_joints(chunk.joint_states_topic or f'/{self._robot}/joint_states')
            self._bind_ee_frames()
            self._rec.blueprint(self._blueprint())
        if self._look_at is None:  # TF may lag the first chunk: retry until the TCPs resolve
            self._look_at = self._tcp_centre(chunk)
            if self._look_at is not None:
                self.get_logger().info(f'3D view aimed at {self._look_at} ({self._fixed})')
                self._rec.blueprint(self._blueprint())
        self._chunk_live = True
        old_pred, self._pred = self._pred, {}
        for side in chunk.all_sides():
            poses = [self._tcp_from(chunk.row(i), side) for i in range(len(chunk.rows))]
            if not poses or any(m is None for m in poses):
                continue
            self._pred[side] = (np.array([m[:3, 3] for m in poses]),
                                np.array([m[:3, :3] for m in poses]))
        self._log_timing(chunk, old)
        self._rec.set_time(chunk.stamp_ns)
        for side, (pos, rots) in self._pred.items():
            prev = self._prev.setdefault(side, deque(maxlen=self._history))
            if side in old_pred:
                prev.append(old_pred[side][0])
                self._log_jump(side, chunk, old, old_pred[side][0], pos)
            key = chunk.grip_key(side)
            rs.log_chunk(self._rec, side, pos, rots, chunk.column(key) if key else None,
                         self._limits.get(key) if key else None, prev)
            self._log_belief(chunk, side)
        if self._ghost == 'end' and len(chunk.rows):
            self._log_ghost(chunk.row(len(chunk.rows) - 1))

    def _tcp_centre(self, chunk: Chunk) -> Optional[np.ndarray]:
        """Mean TCP position in the fixed frame, to aim the 3D view at the hands."""
        pts = [m[:3, 3] for m in (self._lookup(self._fixed, self._frames(s)[0])
                                  for s in chunk.all_sides() if self._frames(s)[0])
               if m is not None]
        return np.mean(pts, axis=0) if pts else None

    def _log_timing(self, chunk: Chunk, old: Optional[Chunk]) -> None:
        self._rec.set_time(chunk.merged_ns)
        self._style('/plots/timing/latency', (230, 110, 0), 'obs -> merged [ms]')
        self._style('/plots/timing/skipped', (120, 120, 120), 'rows already run at merge')
        rs.log_scalar(self._rec, '/plots/timing/latency', (chunk.merged_ns - chunk.stamp_ns) / 1e6)
        rs.log_scalar(self._rec, '/plots/timing/skipped', chunk.skipped)
        if old is not None and chunk.stamp_ns > old.stamp_ns:
            self._style('/plots/timing/period', (20, 90, 220), 'chunk period [ms]')
            rs.log_scalar(self._rec, '/plots/timing/period', (chunk.stamp_ns - old.stamp_ns) / 1e6)

    def _log_jump(self, side: str, chunk: Chunk, old: Chunk, old_pos, new_pos) -> None:
        """Where the new chunk puts the TCP vs where the old one did, at the swap instant."""
        i_new, i_old = chunk.row_index_at(chunk.merged_ns), old.row_index_at(chunk.merged_ns)
        if i_new is None or i_old is None or i_old >= len(old_pos):
            return
        self._rec.set_time(chunk.merged_ns)
        self._style(f'/plots/jump/{side}', rs.shade(side, 'jump'), f'{side}: switch jump')
        rs.log_scalar(self._rec, f'/plots/jump/{side}',
                      float(np.linalg.norm(new_pos[i_new] - old_pos[i_old])))
        self._rec.set_time(chunk.stamp_ns)

    def _log_belief(self, chunk: Chunk, side: str) -> None:
        """TCP as the model saw it (its state input) vs TF at the observation."""
        m = self._tcp_from(chunk.state, side)
        tcp, ref = self._frames(side)
        if m is None:
            return
        rs.log_point(self._rec, f'/ee/{side}/belief', m[:3, 3], rs.COLORS['belief'], rs.UI(6.0))
        real = self._lookup(ref, tcp, chunk.stamp_ns) if tcp else None
        if real is not None:
            self._style(f'/plots/state/{side}', rs.shade(side, 'state'), f'{side}: state - TF')
            rs.log_scalar(self._rec, f'/plots/state/{side}',
                          float(np.linalg.norm(m[:3, 3] - real[:3, 3])))

    def _log_ghost(self, values: Dict[str, float]) -> None:
        """Ghost robot at a predicted row: joints from the row, free hands from its ee.* poses."""
        k, c = self._kin, self._chunk
        if k is None or c is None:
            return
        moving = [key for key in c.joint_keys() if key in k.joints and not is_grip_key(key)]
        floating = self._ghost_floating(values)
        if not moving and not floating:
            return  # e.g. an EE model on servoed arms: no IK here, the ghost would only copy TF
        merged = {**self._joints, **values}
        free = {**self._floating_measured(), **floating}
        links = [k.root] + [j.child for j in k.joints.values()]
        rs.log_ghost_pose(self._rec, k.root, {link: k.pose(link, merged, free) for link in links
                                              if link in self._ghost_meshes})

    def _ghost_floating(self, values: Dict[str, float]) -> Dict[str, Pose]:
        """Floating joint pose that puts a free hand's TCP on its predicted pose."""
        k, out = self._kin, {}
        for side in self._chunk.all_sides():
            tcp_pred = ee_pose_from(values, side)
            tcp, ref = self._frames(side)
            if tcp_pred is None or not tcp or not k.has(tcp):
                continue
            j = next((j for j in k.chain(tcp) if j.type == 'floating'), None)
            if j is None or j.parent != ref:
                continue
            child_tcp = k.relative(j.child, tcp, self._joints)
            out[j.name] = np.linalg.inv(j.origin) @ tcp_pred @ np.linalg.inv(child_tcp)
        return out

    # ---- sent steps -------------------------------------------------------------------
    def _on_sent(self, msg: String) -> None:
        d = json.loads(msg.data)
        t_ns, sent, measured = int(d['stamp_ns']), d.get('sent', {}), d.get('measured', {})
        self._joints.update(measured)
        if self._chunk is None or not self._chunk_live:
            return
        self._rec.set_time(t_ns)
        for side in self._chunk.all_sides():
            m = self._tcp_from(sent, side)
            if m is None:
                continue
            self._sent_tcp[side] = m[:3, 3]
            ref = self._frames(side)[1]
            to_fixed = np.eye(4) if ref == self._fixed else self._lookup(self._fixed, ref)
            if to_fixed is not None:
                self._push(self._cmd, side, t_ns, (to_fixed @ m)[:3, 3])
        for key, v in sent.items():
            kind = key_kind(key)
            if kind != 'ee':
                self._scalar(kind, key, 'sent', v)
                if key in measured:
                    self._scalar(kind, key, 'meas', measured[key])

    def _scalar(self, kind: str, key: str, what: str, v: float) -> None:
        path = f'/plots/{kind}/{key}/{what}'
        width = {'pred': 1.0, 'sent': 2.0, 'meas': 3.0}[what]
        self._style(path, rs.AXIS_COLORS[('pred', 'sent', 'meas').index(what)],
                    f'{key} {what}', width)
        rs.log_scalar(self._rec, path, v)

    # ---- per tick: measured TCP, trails, errors ---------------------------------------
    def _push(self, store, side: str, t_ns: int, p: np.ndarray) -> None:
        trail = store.setdefault(side, deque())
        trail.append((t_ns, p))
        while trail and t_ns - trail[0][0] > self._trail_s * 1e9:
            trail.popleft()

    def _tick(self) -> None:
        chunk = self._chunk
        if chunk is None or not self._chunk_live:
            return
        now_ns = self.get_clock().now().nanoseconds
        i = chunk.row_index_at(now_ns)
        if i is not None:
            self._rec.set_time(now_ns)
            for key, v in chunk.row(i).items():
                if key_kind(key) != 'ee':
                    self._scalar(key_kind(key), key, 'pred', v)
            if self._ghost == 'due':
                self._log_ghost(chunk.row(i))
        for side in chunk.all_sides():
            tcp, ref = self._frames(side)
            m = self._lookup(ref, tcp) if tcp else None
            if m is None:
                continue
            p_ref = m[:3, 3]
            to_fixed = np.eye(4) if ref == self._fixed else self._lookup(self._fixed, ref)
            if to_fixed is None:
                continue
            self._push(self._meas, side, now_ns, (to_fixed @ m)[:3, 3])
            self._rec.set_time(now_ns)
            rs.log_trail(self._rec, f'/ee/{side}/meas', [q for _, q in self._meas[side]],
                         rs.COLORS['meas'])
            rs.log_trail(self._rec, f'/ee/{side}/cmd', [q for _, q in self._cmd.get(side, [])],
                         rs.COLORS['sent'])
            pred = self._pred.get(side)
            if pred is not None and i is not None and i < len(pred[0]):
                rs.log_progress(self._rec, side, pred[0], i, p_ref)
            self._log_tracking(side, i, p_ref)

    def _log_tracking(self, side: str, i: Optional[int], p_ref: np.ndarray) -> None:
        pred = self._pred.get(side)
        due = pred[0][i] if pred is not None and i is not None and i < len(pred[0]) else None
        sent = self._sent_tcp.get(side)
        base = f'/plots/track/{side}'
        if due is not None:
            self._style(f'{base}/due', rs.shade(side, 'due'), f'{side}: chunk row due - measured')
            rs.log_scalar(self._rec, f'{base}/due', float(np.linalg.norm(due - p_ref)))
            for a, col, v_pred, v_meas in zip('xyz', rs.AXIS_COLORS, due, p_ref):
                self._style(f'/plots/pos/{side}/{a}/pred', col, f'{a} predicted', 1.0)
                self._style(f'/plots/pos/{side}/{a}/meas', col, f'{a} measured', 2.5)
                rs.log_scalar(self._rec, f'/plots/pos/{side}/{a}/pred', v_pred)
                rs.log_scalar(self._rec, f'/plots/pos/{side}/{a}/meas', v_meas)
        if sent is not None:
            self._style(f'{base}/sent', rs.shade(side, 'sent'), f'{side}: sent - measured')
            rs.log_scalar(self._rec, f'{base}/sent', float(np.linalg.norm(sent - p_ref)))
            if due is not None:
                self._style(f'{base}/clamp', rs.shade(side, 'clamp'),
                            f'{side}: chunk row due - sent (clamping)', 1.0)
                rs.log_scalar(self._rec, f'{base}/clamp', float(np.linalg.norm(due - sent)))

    # ---- cameras ----------------------------------------------------------------------
    def _subscribe_camera(self, name: str, topic: str) -> None:
        if name in self._cams or not topic:
            return
        self._cams[name] = topic
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        compressed = 'compressed' in topic.rsplit('/', 1)[-1].lower()
        self.create_subscription(CompressedImage if compressed else Image, topic,
                                 lambda m, n=name: self._on_image(m, n), qos)
        self._rec.blueprint(self._blueprint())

    def _on_image(self, msg, name: str) -> None:
        t_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if t_ns - self._cam_last.get(name, -10**18) < 1e9 / self._image_hz:
            return
        self._cam_last[name] = t_ns
        self._rec.set_time(t_ns)
        if isinstance(msg, CompressedImage):
            data = bytes(msg.data)
            if 'compressedDepth' in msg.format:
                depth = _decode_depth_png(data)
                if depth is not None:
                    rs.log_image(self._rec, name, depth=depth)
                return
            rs.log_image(self._rec, name, data, msg.format)
            return
        arr = _raw_image(msg)
        if arr is None:
            return
        if arr.dtype != np.uint8:
            rs.log_image(self._rec, name, depth=arr)
        else:
            rs.log_image(self._rec, name, array=arr)


def _decode_depth_png(data: bytes) -> Optional[np.ndarray]:
    """Decode a compressedDepth payload: 12-byte header + PNG (16UC1)."""
    start = data.find(b'\x89PNG')
    if start < 0:
        return None
    try:
        import cv2
    except ImportError:
        return None
    return cv2.imdecode(np.frombuffer(data[start:], np.uint8), cv2.IMREAD_UNCHANGED)


def _raw_image(msg: Image) -> Optional[np.ndarray]:
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        ch = 4 if 'a' in enc[3:] else 3
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        arr = rows[:, :msg.width * ch].reshape(msg.height, msg.width, ch)[:, :, :3]
        return arr[:, :, ::-1] if enc.startswith('bgr') else arr
    if enc == 'mono8':
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
    if enc in ('16uc1', 'mono16'):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
    if enc == '32fc1':
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    return None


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
