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

import math
import threading
from typing import Dict, List, Optional

from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
from sobits_vla_common.geometry import rpy_to_quat, unwrap_rpy
from sobits_vla_common.robot_descriptor import (
    EE_ROTATION_AXES, EE_ROTATION_DEFAULT, EEControlSpec,
)
from std_msgs.msg import Bool


class ServoTargetPublisher:
    """
    Streams absolute EE targets to sobits_teleop's servo bridge.

    Broadcasts parent_frame -> spec.target_frame and latches Bool on
    spec.enable_topic; owns deploy-side target smoothing (the bridge has
    no rate limiting -- that lives in the quest teleop node we bypass).
    """

    def __init__(
        self,
        arms: List[EEControlSpec],
        parent_frame: str,
        tf_broadcaster,
        enable_publishers: Dict[str, object],
        max_lin_step_m: float,
        max_ang_step_rad: float,
        max_lag_m: float = 0.10,
        max_lag_rad: float = 0.5,
        ramp_steps: int = 0,
        ramp_lin_step_m: float = 0.0,
        ramp_ang_step_rad: float = 0.0,
        rotation: str = EE_ROTATION_DEFAULT,
        logger=None,
    ):
        self.arms = list(arms)
        self.parent_frame = parent_frame
        self.tf_broadcaster = tf_broadcaster
        self.enable_publishers = enable_publishers
        self.max_lin_step_m = max_lin_step_m
        self.max_ang_step_rad = max_ang_step_rad
        # How far a target may run ahead of the measured pose: a stalled arm
        # (collision, IK failure) must not accumulate a chunk's worth of lead.
        self.max_lag_m = max_lag_m
        self.max_lag_rad = max_lag_rad
        # Start ramp: the first ramp_steps published steps after engage() use the (tighter)
        # ramp caps, so the arm eases from its measured pose into the first chunk. 0 = off.
        self.ramp_steps = max(int(ramp_steps), 0)
        self.ramp_lin_step_m = min(ramp_lin_step_m, max_lin_step_m)
        self.ramp_ang_step_rad = min(ramp_ang_step_rad, max_ang_step_rad)
        self._ramp_left = 0
        self.logger = logger
        if rotation not in ('rotvec', 'rpy'):
            raise ValueError(
                f'ServoTargetPublisher: rotation must be rotvec or rpy, got {rotation!r}')
        self.rotation = rotation
        self._axes = EE_ROTATION_AXES[rotation]

        # ee_pose name -> [x, y, z, <3 rotation axes>] last commanded target.
        self._last_target: Dict[str, List[float]] = {}
        self._engaged = False
        # Timer ticks (publish_step) and command callbacks (engage/disable)
        # share a reentrant group.
        self._lock = threading.Lock()

    def _warn(self, msg: str) -> None:
        if self.logger is not None:
            self.logger.warning(msg)

    @property
    def engaged(self) -> bool:
        return self._engaged

    def _keys(self, spec: EEControlSpec) -> List[str]:
        return [f'ee.{spec.ee_pose}.{ax}' for ax in self._axes]

    def engage(self, state_vector: Dict[str, float], now_msg=None) -> bool:
        """
        Seed each arm's last-target from state_vector and latch enable=true.

        With now_msg the seed is also broadcast as the target, so the bridge
        holds the measured pose until the first step (a slow first inference
        otherwise leaves it chasing the previous episode's target frame).

        Seeding from the current measured EE pose prevents a first-step jump
        to whatever stale target a prior episode left behind. Returns whether
        any arm was actually seeded, so callers can tell a no-op engage apart
        from a real one.
        """
        with self._lock:
            self._last_target = {}
            for spec in self.arms:
                values = self._pose_from(spec, state_vector)
                if values is None:
                    self._warn(
                        'ServoTargetPublisher.engage: no usable {!r} in state_vector '
                        '(missing, non-finite or all-zero = EE state never measured) '
                        '-- arm {!r} left disabled.'.format(self._keys(spec), spec.ee_pose)
                    )
                    continue
                self._last_target[spec.ee_pose] = values
                if now_msg is not None:
                    self._broadcast(spec, values, now_msg)

                pub = self.enable_publishers.get(spec.ee_pose)
                if pub is not None:
                    pub.publish(Bool(data=True))
            self._engaged = bool(self._last_target)
            self._ramp_left = self.ramp_steps
            return self._engaged

    def _pose_from(
        self, spec: EEControlSpec, vector: Optional[Dict[str, float]]
    ) -> Optional[List[float]]:
        """Measured pose of one arm from a state vector, or None when it cannot be trusted."""
        if not vector:
            return None
        keys = self._keys(spec)
        if any(k not in vector for k in keys):
            return None
        values = [float(vector[k]) for k in keys]
        if not all(math.isfinite(v) for v in values):
            return None
        # Fail toward "arm does not move": an all-zero pose means the EE state
        # was never measured -- servoing to it would drive the arm to origin.
        if all(v == 0.0 for v in values):
            return None
        return values

    def publish_step(
        self, step: Dict[str, float], now_msg, measured: Optional[Dict[str, float]] = None
    ) -> None:
        """
        Clamp+broadcast one control step's EE targets. No-op if not engaged.

        measured (ee.<arm>.<axis> keys) bounds how far a target may lead the
        real pose; without it only the per-step clamp applies.
        """
        with self._lock:
            if not self._engaged:
                return
            # Counted in published steps, not time: the first chunk may land seconds after PLAY.
            ramping = self._ramp_left > 0
            max_lin = self.ramp_lin_step_m if ramping else self.max_lin_step_m
            max_ang = self.ramp_ang_step_rad if ramping else self.max_ang_step_rad
            published = False
            for spec in self.arms:
                keys = self._keys(spec)
                if any(k not in step for k in keys):
                    continue
                prev = self._last_target.get(spec.ee_pose)
                if prev is None:
                    # Never seeded (engage skipped it) => enable was never latched
                    # true for this arm; broadcasting targets would be dead weight.
                    continue
                target = [float(step[k]) for k in keys]
                if not all(math.isfinite(v) for v in target):
                    self._warn(
                        'ServoTargetPublisher: non-finite target {} for arm {!r} '
                        '-- step dropped.'.format(target, spec.ee_pose)
                    )
                    continue
                clamped = self._limit(prev, target, max_lin, max_ang)
                anchor = self._pose_from(spec, measured)
                if anchor is not None:
                    clamped = self._limit(anchor, clamped, self.max_lag_m, self.max_lag_rad)
                self._last_target[spec.ee_pose] = clamped
                self._broadcast(spec, clamped, now_msg)
                published = True
            if published and ramping:
                self._ramp_left -= 1

    def sent_targets(self) -> Dict[str, float]:
        """Last clamped target per arm as ee.<arm>.<axis> (what the robot was asked for)."""
        with self._lock:
            return {k: v for spec in self.arms if spec.ee_pose in self._last_target
                    for k, v in zip(self._keys(spec), self._last_target[spec.ee_pose])}

    def _limit(
        self, anchor: List[float], target: List[float], max_lin: float, max_ang: float
    ) -> List[float]:
        """Pull target back to within max_lin / max_ang of anchor."""
        px, py, pz = anchor[:3]
        tx, ty, tz = target[:3]
        dx, dy, dz = tx - px, ty - py, tz - pz
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > max_lin and dist > 0.0:
            scale = max_lin / dist
            dx, dy, dz = dx * scale, dy * scale, dz * scale
        pos = [px + dx, py + dy, pz + dz]

        if self.rotation == 'rotvec':
            return pos + self._limit_rotvec(anchor[3:], target[3:], max_ang)

        pr, pp, pyaw = anchor[3:]
        tr, tp, tyaw = unwrap_rpy(tuple(target[3:]), (pr, pp, pyaw))
        dr = max(-max_ang, min(max_ang, tr - pr))
        dp = max(-max_ang, min(max_ang, tp - pp))
        dyaw_ = max(-max_ang, min(max_ang, tyaw - pyaw))

        return pos + [pr + dr, pp + dp, pyaw + dyaw_]

    def _limit_rotvec(
        self, anchor: List[float], target: List[float], max_ang: float
    ) -> List[float]:
        """Limit the geodesic angle of q_anchor^-1 * q_target to max_ang."""
        from scipy.spatial.transform import Rotation

        r_anchor = Rotation.from_rotvec(anchor)
        step = (r_anchor.inv() * Rotation.from_rotvec(target)).as_rotvec()
        angle = float(np.linalg.norm(step))
        if angle <= max_ang:
            return [float(v) for v in target]
        step *= max_ang / angle
        return [float(v) for v in (r_anchor * Rotation.from_rotvec(step)).as_rotvec()]

    def _broadcast(self, spec: EEControlSpec, target: List[float], now_msg) -> None:
        x, y, z = target[:3]
        if self.rotation == 'rotvec':
            from scipy.spatial.transform import Rotation

            qx, qy, qz, qw = Rotation.from_rotvec(target[3:]).as_quat()
        else:
            qx, qy, qz, qw = rpy_to_quat(*target[3:])

        t = TransformStamped()
        t.header.stamp = now_msg
        t.header.frame_id = self.parent_frame
        t.child_frame_id = spec.target_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

    def disable_tracking(self) -> None:
        """Latch enable=false on every arm and drop seeds. Idempotent."""
        with self._lock:
            for spec in self.arms:
                pub = self.enable_publishers.get(spec.ee_pose)
                if pub is not None:
                    pub.publish(Bool(data=False))
            self._last_target = {}
            self._engaged = False


class PoseTargetPublisher(ServoTargetPublisher):
    """
    Same targets for a floating rig (pose_action ee entries): no servo, the simulator's pose drive.

    Each clamped TCP target becomes the hand root's target (root -> TCP from TF, the root
    being the TCP's ancestor right below parent_frame) on that arm's PoseStamped topic in
    parent_frame, as the teleop and sobits_vla_scripted's FloatingRig send it.
    """

    def __init__(self, arms: List[EEControlSpec], parent_frame: str, tf_buffer,
                 pose_publishers: Dict[str, object], tcp_frames: Dict[str, str], **kw):
        super().__init__(arms, parent_frame, tf_broadcaster=None, enable_publishers={}, **kw)
        self.tf_buffer = tf_buffer
        self.pose_publishers = pose_publishers
        self.tcp_frames = tcp_frames
        self._root_from_tcp: Dict[str, np.ndarray] = {}

    def _root_tcp(self, ee_pose: str) -> Optional[np.ndarray]:
        """Root -> TCP of one arm (fixed: the hand's URDF), looked up once."""
        if ee_pose in self._root_from_tcp:
            return self._root_from_tcp[ee_pose]
        import yaml
        from rclpy.time import Time

        tcp = self.tcp_frames[ee_pose]
        frames = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        parents = {k: v.get('parent') for k, v in frames.items()}
        root, seen = tcp, set()
        while parents.get(root) not in (None, self.parent_frame) and root not in seen:
            seen.add(root)
            root = parents[root]
        if parents.get(root) != self.parent_frame:
            self._warn(f'PoseTargetPublisher: no TF chain {self.parent_frame} -> {tcp} yet; '
                       'target dropped.')
            return None
        try:
            tr = self.tf_buffer.lookup_transform(root, tcp, Time()).transform
        except Exception as ex:  # noqa: BLE001 -- tf2 raises several types
            self._warn(f'PoseTargetPublisher: {root} -> {tcp}: {ex}')
            return None
        from scipy.spatial.transform import Rotation

        T = np.eye(4)
        q = tr.rotation
        T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        T[:3, 3] = [tr.translation.x, tr.translation.y, tr.translation.z]
        self._root_from_tcp[ee_pose] = T
        return T

    def _broadcast(self, spec: EEControlSpec, target: List[float], now_msg) -> None:
        from scipy.spatial.transform import Rotation

        T_rt = self._root_tcp(spec.ee_pose)
        pub = self.pose_publishers.get(spec.ee_pose)
        if T_rt is None or pub is None:
            return
        T = np.eye(4)
        if self.rotation == 'rotvec':
            T[:3, :3] = Rotation.from_rotvec(target[3:]).as_matrix()
        else:
            T[:3, :3] = Rotation.from_quat(rpy_to_quat(*target[3:])).as_matrix()
        T[:3, 3] = target[:3]
        T = T @ np.linalg.inv(T_rt)
        qx, qy, qz, qw = Rotation.from_matrix(T[:3, :3]).as_quat()
        msg = PoseStamped()
        msg.header.stamp = now_msg
        msg.header.frame_id = self.parent_frame
        p = msg.pose.position
        p.x, p.y, p.z = (float(v) for v in T[:3, 3])
        msg.pose.orientation.x, msg.pose.orientation.y = float(qx), float(qy)
        msg.pose.orientation.z, msg.pose.orientation.w = float(qz), float(qw)
        pub.publish(msg)
