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

"""Direct FollowJointTrajectory moves (hand, body, head, arm resets) with convergence waits."""

from __future__ import annotations

import time
from typing import Dict, Optional, Sequence, Union

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ros_util import wait_future

Positions = Union[Sequence[float], Dict[str, float]]


class RobotIO:
    """
    One action client per configured controller.

    cfg['controllers'][name] = {action, joints, speed (rad/s or m/s), min_duration};
    cfg['hand'] = {controller, open, closed, presets, limit_margin}.
    """

    def __init__(self, sn, cfg: dict, moveit) -> None:
        self._sn = sn
        self.node = sn.node
        self.moveit = moveit
        self.ctrl = cfg['controllers']
        self.hand = cfg.get('hand', {})
        self._clients = {name: ActionClient(self.node, FollowJointTrajectory, c['action'],
                                            callback_group=sn.cb)
                         for name, c in self.ctrl.items()}

    def wait_ready(self, timeout_s: float = 10.0) -> bool:
        return all(c.wait_for_server(timeout_sec=timeout_s) for c in self._clients.values())

    def _targets(self, controller: str, positions: Positions, margin: float) -> list:
        joints = self.ctrl[controller]['joints']
        if isinstance(positions, dict):
            cur = self.moveit.joints(joints)
            vals = [positions.get(j, cur[j]) for j in joints]
        else:
            vals = list(positions)
        return [self.moveit.clamp(j, v, margin) for j, v in zip(joints, vals)]

    def plan(self, controller: str, positions: Positions, duration: Optional[float] = None,
             margin: float = 1e-4):
        """Clamped targets and the move duration (speed-limited unless given)."""
        c = self.ctrl[controller]
        joints = c['joints']
        target = self._targets(controller, positions, margin)
        if duration is None:
            cur = self.moveit.joints(joints)
            dist = max(abs(t - cur[j]) for j, t in zip(joints, target))
            duration = max(float(c.get('min_duration', 0.3)), dist / float(c.get('speed', 1.0)))
        return target, duration

    def trajectory(self, controller: str, target: list, duration: float) -> JointTrajectory:
        """One-point JointTrajectory to *target*, reached at *duration*."""
        joints = self.ctrl[controller]['joints']
        pt = JointTrajectoryPoint(positions=list(target), velocities=[0.0] * len(joints))
        pt.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9))
        return JointTrajectory(joint_names=list(joints), points=[pt])

    def send(self, controller: str, positions: Positions, duration: Optional[float] = None,
             margin: float = 1e-4):
        """Start a one-point move; returns (future-like handle, targets, duration)."""
        target, duration = self.plan(controller, positions, duration, margin)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.trajectory(controller, target, duration)
        client = self._clients[controller]
        if not client.wait_for_server(timeout_sec=2.0):
            return None, target, duration
        return client.send_goal_async(goal), target, duration

    def wait(self, handle, controller: str, target: list, duration: float, tol: float = 0.02,
             converge: bool = True, timeout_s: Optional[float] = None) -> bool:
        """Wait for the action result, then (optionally) for joint_states within tol."""
        if handle is None or not wait_future(handle, 5.0) or not handle.result().accepted:
            return False
        rfut = handle.result().get_result_async()
        if not wait_future(rfut, timeout_s or 3.0 * duration + 5.0):
            return False
        if not converge:
            return True
        return self.wait_converged(controller, target, tol, 2.0)

    def wait_converged(self, controller: str, target: list, tol: float, timeout_s: float) -> bool:
        joints = self.ctrl[controller]['joints']
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            cur = self.moveit.joints(joints)
            if max(abs(cur[j] - t) for j, t in zip(joints, target)) <= tol:
                return True
            time.sleep(0.02)
        return False

    def move(self, controller: str, positions: Positions, duration: Optional[float] = None,
             tol: float = 0.02, converge: bool = True) -> bool:
        """Blocking move of one controller."""
        h, tgt, dur = self.send(controller, positions, duration)
        return self.wait(h, controller, tgt, dur, tol, converge)

    def move_many(self, targets: Dict[str, Positions], tol: float = 0.02,
                  converge: bool = True) -> Dict[str, bool]:
        """Start several controllers together and wait for all of them."""
        started = {c: self.send(c, p) for c, p in targets.items()}
        return {c: self.wait(h, c, tgt, dur, tol, converge)
                for c, (h, tgt, dur) in started.items()}

    def move_points(self, controller: str, points: Sequence[Sequence[float]],
                    times: Sequence[float], margin: float = 1e-4) -> bool:
        """Multi-point trajectory (zero velocity at each point); waits for the result."""
        joints = self.ctrl[controller]['joints']
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        for p, t in zip(points, times):
            pt = JointTrajectoryPoint(positions=self._targets(controller, list(p), margin),
                                      velocities=[0.0] * len(joints))
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(pt)
        h = self._clients[controller].send_goal_async(goal)
        return self.wait(h, controller, list(points[-1]), float(times[-1]), converge=False)

    # -- hand ------------------------------------------------------------------
    def grip_targets(self, g: float) -> Dict[str, float]:
        """Linear blend: g = 1 is the open preset, g = 0 the closed one."""
        o, c = self.hand['open'], self.hand['closed']
        return {j: c[j] + g * (o[j] - c[j]) for j in o}

    def grip(self, g: float, duration: Optional[float] = None, wait: bool = True,
             converge: bool = False):
        """Hand to grip scalar g; a blocked finger never converges, so it is not awaited."""
        ctrl = self.hand['controller']
        h, tgt, dur = self.send(ctrl, self.grip_targets(g), duration,
                                float(self.hand.get('limit_margin', 1e-4)))
        if not wait:
            return h, tgt, dur
        return self.wait(h, ctrl, tgt, dur, 0.03, converge)

    def hand_preset(self, name: str, duration: Optional[float] = None) -> bool:
        return self.move(self.hand['controller'], self.hand['presets'][name], duration,
                         converge=False)
