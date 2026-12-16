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
A floating end-effector rig (<hand>_floating) driven by TCP poses, for any hand and simulator.

Everything comes from the rig's robot descriptor: per side the TCP (ee[].ee_link), the finger
group with its controller and states (open / close / ..., numbers or the URDF limit 'upper' /
'lower'). The hand's free root is the URDF link right below base_frame on the TCP's chain; the
simulator's pose drive (MuJoCo, Isaac, gz alike) takes the root target on
<ns>/hand_<side>/pose_target (PoseStamped in base_frame) and publishes base_frame -> root on TF.
"""

from __future__ import annotations

import threading
import time
from typing import Dict, Optional, Union

from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import tf2_ros
from trajectory_msgs.msg import JointTrajectory

from .moveit_client import UrdfModel
from .robot_io import RobotIO
from .transforms import inv, mat_to_quat, quat_to_mat, T_to_pose, transform_to_T

Grip = Union[str, float]
# 'upper' / 'lower' states resolve this far inside the limit: in Gazebo a finger held at its hard limit
# while the hand moved fell into a +-velocity-limit cycle and ignored later commands
LIMIT_INSET = 0.02
TF_ERRORS = (tf2_ros.LookupException, tf2_ros.ConnectivityException,
             tf2_ros.ExtrapolationException)


def min_jerk(tau: float) -> float:
    """Minimum-jerk profile 0..1 over tau in [0, 1] (zero velocity, acceleration at both ends)."""
    tau = min(max(tau, 0.0), 1.0)
    return tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2)


def slerp(q0: np.ndarray, q1: np.ndarray, s: float) -> np.ndarray:
    """Spherical interpolation of unit quaternions (x, y, z, w), shortest path."""
    d = float(np.dot(q0, q1))
    if d < 0.0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1.0 - s) * th) * q0 + np.sin(s * th) * q1) / np.sin(th)


def interp_T(a: np.ndarray, b: np.ndarray, s: float) -> np.ndarray:
    """Pose between a (s = 0) and b (s = 1): linear position, slerp rotation."""
    out = np.eye(4)
    out[:3, 3] = a[:3, 3] + s * (b[:3, 3] - a[:3, 3])
    qa, qb = np.array(mat_to_quat(a[:3, :3])), np.array(mat_to_quat(b[:3, :3]))
    out[:3, :3] = quat_to_mat(slerp(qa, qb, s))
    return out


def pose_error(a: np.ndarray, b: np.ndarray) -> tuple:
    """(position error [m], rotation error [rad]) between two poses."""
    r = a[:3, :3].T @ b[:3, :3]
    rot = np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), float(rot)


class _JointView:
    """joints() / clamp() for RobotIO from joint_states and the URDF (the MoveIt client's role)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.js: Dict[str, float] = {}
        self.urdf: Optional[UrdfModel] = None

    def on_js(self, msg: JointState) -> None:
        with self._lock:
            self.js.update(zip(msg.name, msg.position))

    def joints(self, names=None) -> Dict[str, float]:
        with self._lock:
            js = dict(self.js)
        return js if names is None else {n: js[n] for n in names}

    def clamp(self, name: str, value: float, margin: float = 1e-4) -> float:
        lim = self.urdf.limits.get(name) if self.urdf else None
        return value if lim is None else min(max(value, lim[0] + margin), lim[1] - margin)


class FloatingRig:
    """TCP motion and grip of each hand of a floating rig."""

    def __init__(self, sn, desc, world_frame: str = 'world', rate_hz: float = 50.0,
                 target_topic: str = 'hand_{side}/pose_target',
                 finger_speed: float = 2.0) -> None:
        """Set up from a loaded rig descriptor; wait_ready() before moving."""
        self.sn, self.desc = sn, desc
        self.ns = '/' + desc.namespace.strip('/') if desc.namespace else ''
        self.base, self.world, self.rate_hz = desc.base_frame, world_frame, rate_hz
        self.view = _JointView()
        self.sides = {e.name: e.ee_link for e in desc.ee}
        self.groups = {s: desc.group(f'hand_{s}') for s in self.sides}
        self.roots: Dict[str, str] = {}
        self._root_tcp: Dict[str, np.ndarray] = {}
        self._target: Dict[str, np.ndarray] = {}
        node, cb = sn.node, sn.cb
        node.create_subscription(JointState, f'{self.ns}/{desc.joint_states_topic}',
                                 self.view.on_js, 50, callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, f'{self.ns}/robot_description', self._on_urdf, latched,
                                 callback_group=cb)
        self.tf = tf2_ros.Buffer()
        self._tfl = tf2_ros.TransformListener(self.tf, node)
        self._pub = {s: node.create_publisher(
            PoseStamped, f'{self.ns}/{target_topic.format(side=s)}', 10) for s in self.sides}
        ctrl = {g.controller: {'action': f'{self.ns}/{g.command_action}', 'joints': list(g.joints),
                               'speed': finger_speed, 'min_duration': 0.3}
                for g in self.groups.values()}
        self.io = RobotIO(sn, {'controllers': ctrl}, self.view)
        # Fingers are commanded on the controller's topic, as teleop does: recordings then carry
        # the finger command the converter takes as the action (the action goal is not recorded).
        self._grip_pub = {s: node.create_publisher(
            JointTrajectory, f'{self.ns}/{g.command_topic}', 10) for s, g in self.groups.items()}
        self._reference: Dict[str, list] = {}
        for s, g in self.groups.items():
            node.create_subscription(
                JointTrajectoryControllerState, f'{self.ns}/{g.state_topic}',
                lambda m, s=s: self._reference.__setitem__(s, list(m.reference.positions)), 10,
                callback_group=cb)

    def _on_urdf(self, msg: String) -> None:
        urdf = UrdfModel(msg.data)
        parent = {c: p for p, cs in urdf.children.items() for c in cs}
        for side, tcp in self.sides.items():
            link = tcp
            while parent.get(link) not in (None, self.base):
                link = parent[link]
            self.roots[side] = link
        self.view.urdf = urdf

    def wait_ready(self, timeout_s: float = 20.0) -> bool:
        """Wait for the URDF, joint states, TF of every TCP and the finger action servers."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.view.urdf and self.view.js and all(
                    self.lookup(self.base, t) is not None for t in self.sides.values()):
                return self.io.wait_ready(max(1.0, deadline - time.monotonic()))
            time.sleep(0.1)
        return False

    # -- frames ------------------------------------------------------------------------------
    def lookup(self, target: str, source: str) -> Optional[np.ndarray]:
        """Return the pose of source in target (latest TF) as a 4x4, None if unknown."""
        try:
            return transform_to_T(self.tf.lookup_transform(target, source, Time()).transform)
        except TF_ERRORS:
            return None

    def to_base(self, T_world: np.ndarray) -> Optional[np.ndarray]:
        """Return a world pose (simulator ground truth) in base_frame."""
        T = self.lookup(self.base, self.world)
        return None if T is None else T @ T_world

    def tcp_pose(self, side: str) -> Optional[np.ndarray]:
        """Return the measured TCP pose in base_frame."""
        return self.lookup(self.base, self.sides[side])

    def root_from_tcp(self, side: str, T_tcp: np.ndarray) -> np.ndarray:
        """Return the root target that puts the TCP at T_tcp (root -> TCP: the hand's URDF)."""
        if side not in self._root_tcp:
            self._root_tcp[side] = self.lookup(self.roots[side], self.sides[side])
        return T_tcp @ inv(self._root_tcp[side])

    # -- motion ------------------------------------------------------------------------------
    def last_target(self, side: str) -> Optional[np.ndarray]:
        """Return the last TCP target sent, else the measured TCP pose."""
        T = self._target.get(side)
        return self.tcp_pose(side) if T is None else T

    def send_tcp(self, side: str, T_tcp: np.ndarray) -> None:
        """Send one root target for a TCP pose (base_frame)."""
        msg = PoseStamped()
        msg.header.frame_id = self.base
        msg.header.stamp = self.sn.node.get_clock().now().to_msg()
        msg.pose = T_to_pose(self.root_from_tcp(side, T_tcp))
        self._pub[side].publish(msg)
        self._target[side] = T_tcp

    def move_tcp(self, side: str, T_tcp: np.ndarray, duration: float, tol_pos: float = 0.01,
                 tol_rot: float = 0.05, settle_s: float = 2.0) -> dict:
        """
        Move the TCP along a minimum-jerk path, then wait for it.

        The path runs over duration (sim time) from the last target (or the measured pose); then
        the measured TCP has up to settle_s to come within tolerance. Returns
        {ok, pos_err, rot_err, s}.
        """
        start = self.last_target(side)
        t0, period = self.sn.now(), 1.0 / self.rate_hz
        wall_end = time.monotonic() + 10.0 * duration + 5.0
        while time.monotonic() < wall_end:
            tau = (self.sn.now() - t0) / duration if duration > 0 else 1.0
            self.send_tcp(side, interp_T(start, T_tcp, min_jerk(tau)))
            if tau >= 1.0:
                break
            time.sleep(period)
        err = (float('inf'), float('inf'))
        t1 = self.sn.now()
        while time.monotonic() < wall_end + settle_s * 5.0:
            meas = self.tcp_pose(side)
            if meas is not None:
                err = pose_error(meas, T_tcp)
                if err[0] <= tol_pos and err[1] <= tol_rot:
                    break
            if self.sn.now() - t1 > settle_s:
                break
            self.send_tcp(side, T_tcp)
            time.sleep(period)
        return {'ok': err[0] <= tol_pos and err[1] <= tol_rot, 'pos_err': round(err[0], 4),
                'rot_err': round(err[1], 4), 's': round(self.sn.now() - t0, 3)}

    # -- fingers -----------------------------------------------------------------------------
    def state(self, side: str, name: str) -> Dict[str, float]:
        """Return a group state with 'upper' / 'lower' resolved from the URDF (LIMIT_INSET inside)."""
        out = {}
        for j, v in self.groups[side].states[name].items():
            if isinstance(v, str):
                lo, hi = self.view.urdf.limits[j]
                v = hi - LIMIT_INSET if v == 'upper' else lo + LIMIT_INSET
            out[j] = float(v)
        return out

    def grip_targets(self, side: str, grip: Grip) -> Dict[str, float]:
        """Return the joint targets of a state name, or of a number: 1 'open' .. 0 'close'."""
        if isinstance(grip, str):
            return self.state(side, grip)
        o, c = self.state(side, 'open'), self.state(side, 'close')
        return {j: c[j] + float(grip) * (o[j] - c[j]) for j in o}

    def grip(self, side: str, grip: Grip, duration: Optional[float] = None,
             wait: bool = True) -> bool:
        """
        Move the fingers of one side to a state or grip fraction.

        A blocked finger never converges, so only the trajectory's end is awaited.
        """
        ctrl = self.groups[side].controller
        tgt, dur = self.io.plan(ctrl, self.grip_targets(side, grip), duration)
        self._reference.pop(side, None)
        self._grip_pub[side].publish(self.io.trajectory(ctrl, tgt, dur))
        if not wait:
            return True
        deadline = time.monotonic() + 3.0 * dur + 5.0
        while time.monotonic() < deadline:
            ref = self._reference.get(side)
            if ref and max(abs(r - t) for r, t in zip(ref, tgt)) <= 1e-5:
                return True
            time.sleep(0.02)
        return False

    def fingers(self, side: str) -> Dict[str, float]:
        """Return the finger joint positions of one side."""
        return self.view.joints(self.groups[side].joints)
