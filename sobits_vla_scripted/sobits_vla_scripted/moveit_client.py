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
Thin, robot-agnostic client over the standard move_group interfaces.

Every request carries an explicit start state built from joint_states and clamped
into the URDF limits: sim noise can sit a few 1e-7 rad past a limit, which
move_group rejects as "Start state out of bounds".
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import math
import threading
import time
from typing import Dict, List, Optional, Sequence
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped, Transform
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint, RobotState,
                             RobotTrajectory)
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

from .ros_util import call_service, run_action

_ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items()
        if k.isupper() and isinstance(v, int)}


def error_name(code: int) -> str:
    return _ERR.get(code, str(code))


class NonFiniteState(RuntimeError):
    """The measured joints or base are NaN / inf: the simulator's physics blew up."""


@dataclass
class PlanResult:
    """Outcome of one planning call; duration is the trajectory length in seconds."""

    ok: bool
    trajectory: Optional[RobotTrajectory] = None
    error: str = ''
    plan_time: float = 0.0
    duration: float = 0.0
    fraction: float = 1.0
    extra: dict = field(default_factory=dict)


def traj_duration(traj: Optional[RobotTrajectory]) -> float:
    if traj is None or not traj.joint_trajectory.points:
        return 0.0
    t = traj.joint_trajectory.points[-1].time_from_start
    return t.sec + t.nanosec * 1e-9


def retime(traj: RobotTrajectory, factor: float) -> RobotTrajectory:
    """Stretch time by 1/factor (factor < 1 slows down); scales vel and acc to match."""
    out = copy.deepcopy(traj)
    k = 1.0 / max(factor, 1e-3)
    for p in out.joint_trajectory.points:
        t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) * k
        p.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        p.velocities = [v / k for v in p.velocities]
        p.accelerations = [a / (k * k) for a in p.accelerations]
    return out


class UrdfModel:
    """Joint limits and the link tree parsed from a URDF string."""

    def __init__(self, urdf: str) -> None:
        root = ET.fromstring(urdf)
        self.limits: Dict[str, tuple] = {}
        self.children: Dict[str, List[str]] = {}
        for j in root.findall('joint'):
            parent = j.find('parent').get('link')
            child = j.find('child').get('link')
            self.children.setdefault(parent, []).append(child)
            lim = j.find('limit')
            if j.get('type') in ('revolute', 'prismatic') and lim is not None:
                self.limits[j.get('name')] = (float(lim.get('lower', 0.0)),
                                              float(lim.get('upper', 0.0)))

    def descendants(self, link: str) -> List[str]:
        """Return the link and every link below it."""
        out, stack = [], [link]
        while stack:
            cur = stack.pop()
            out.append(cur)
            stack.extend(self.children.get(cur, []))
        return out


class MoveItClient:
    """Clamped start states, IK/FK, joint/pose/Cartesian planning and execution."""

    def __init__(self, sn, cfg: dict) -> None:
        self._sn = sn
        node = sn.node
        self.node = node
        ns = cfg.get('namespace', '').rstrip('/')
        self.ns = ns
        self.frame = cfg['planning_frame']
        self.base_joint = cfg.get('base_joint', '')
        # Optional () -> (x, y, yaw) in the planning frame used when no base is given.
        self.base_fn = None
        self.limit_margin = float(cfg.get('limit_margin', 1e-5))
        # After an execution, wait (sim s, at most) until the moved joints are below settle_vel.
        self.settle_s = float(cfg.get('settle_s', 0.5))
        self.settle_vel = float(cfg.get('settle_vel', 0.02))
        self._js: Dict[str, float] = {}
        self._jv: Dict[str, float] = {}
        self._js_stamp = 0.0
        self._lock = threading.Lock()
        self.urdf: Optional[UrdfModel] = None
        cb = sn.cb
        node.create_subscription(JointState, cfg.get('joint_states', ns + '/joint_states'),
                                 self._on_js, 50, callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, cfg.get('robot_description', ns + '/robot_description'),
                                 self._on_urdf, latched, callback_group=cb)
        self._ik = node.create_client(GetPositionIK, ns + '/compute_ik', callback_group=cb)
        self._fk = node.create_client(GetPositionFK, ns + '/compute_fk', callback_group=cb)
        self._valid = node.create_client(
            GetStateValidity, ns + '/check_state_validity', callback_group=cb)
        self._cart = node.create_client(
            GetCartesianPath, ns + '/compute_cartesian_path', callback_group=cb)
        self._move = ActionClient(node, MoveGroup, ns + '/move_action', callback_group=cb)
        self._exec = ActionClient(
            node, ExecuteTrajectory, ns + '/execute_trajectory', callback_group=cb)

    # -- state ---------------------------------------------------------------
    def _on_js(self, msg: JointState) -> None:
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._js[n] = p
            for n, v in zip(msg.name, msg.velocity):
                self._jv[n] = v
            self._js_stamp = time.monotonic()

    def _on_urdf(self, msg: String) -> None:
        self.urdf = UrdfModel(msg.data)

    def wait_ready(self, timeout_s: float = 30.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.urdf is not None and self._js:
                return (self._move.wait_for_server(timeout_sec=5.0)
                        and self._exec.wait_for_server(timeout_sec=5.0))
            time.sleep(0.1)
        return False

    def joints(self, names: Optional[Sequence[str]] = None) -> Dict[str, float]:
        """Latest joint positions (all, or the given names)."""
        with self._lock:
            js = dict(self._js)
        return js if names is None else {n: js[n] for n in names}

    def clamp(self, name: str, value: float, margin: Optional[float] = None) -> float:
        lim = self.urdf.limits.get(name) if self.urdf else None
        if lim is None:
            return value
        m = self.limit_margin if margin is None else margin
        return min(max(value, lim[0] + m), lim[1] - m)

    def current_state(self, overrides: Optional[Dict[str, float]] = None,
                      base: Optional[Sequence[float]] = None) -> RobotState:
        """
        Diff RobotState of all measured joints, clamped into limits.

        base = (x, y, yaw) in the planning frame overrides the planar virtual joint
        (otherwise move_group keeps it from TF).
        """
        js = self.joints()
        if overrides:
            js.update(overrides)
        if base is None and self.base_fn is not None:
            base = self.base_fn()
        # A NaN state segfaults move_group in FCL (seen after Isaac physics blew up).
        bad = [n for n, v in js.items() if not math.isfinite(v)]
        if base is not None and not all(math.isfinite(float(v)) for v in base):
            bad.append('base')
        if bad:
            raise NonFiniteState('non-finite measured state: {}'.format(', '.join(bad[:4])))
        st = RobotState(is_diff=True)
        st.joint_state.name = list(js)
        st.joint_state.position = [self.clamp(n, v) for n, v in js.items()]
        if base is not None and self.base_joint:
            tf = Transform()
            tf.translation.x, tf.translation.y = float(base[0]), float(base[1])
            tf.rotation.z, tf.rotation.w = math.sin(base[2] / 2.0), math.cos(base[2] / 2.0)
            # The virtual joint's parent frame is the planning frame; '' is not transformable.
            st.multi_dof_joint_state.header.frame_id = self.frame
            st.multi_dof_joint_state.joint_names = [self.base_joint]
            st.multi_dof_joint_state.transforms = [tf]
        return st

    def check_validity(self, group: str = '', state: Optional[RobotState] = None):
        """Return the GetStateValidity response for the (default: measured) state, or None."""
        try:
            state = state or self.current_state()
        except NonFiniteState:
            return None
        req = GetStateValidity.Request(robot_state=state, group_name=group)
        return call_service(self.node, self._valid, req, 5.0)

    # -- kinematics ------------------------------------------------------------
    def compute_ik(self, group: str, link: str, pose: PoseStamped,
                   seed: Optional[Dict[str, float]] = None, avoid_collisions: bool = True,
                   timeout_s: float = 0.1,
                   base: Optional[Sequence[float]] = None) -> Optional[Dict[str, float]]:
        """Joint solution of the group (name -> position), or None."""
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.pose_stamped = group, link, pose
        r.robot_state = self.current_state(seed, base)
        r.avoid_collisions = avoid_collisions
        r.timeout = Duration(sec=int(timeout_s), nanosec=int((timeout_s % 1) * 1e9))
        res = call_service(self.node, self._ik, req, 5.0 + timeout_s)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return sol

    def compute_fk(self, links: Sequence[str],
                   joints: Optional[Dict[str, float]] = None) -> Optional[Dict[str, Pose]]:
        req = GetPositionFK.Request()
        req.header.frame_id = self.frame
        req.fk_link_names = list(links)
        req.robot_state = self.current_state(joints)
        res = call_service(self.node, self._fk, req, 5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        return {n: p.pose for n, p in zip(res.fk_link_names, res.pose_stamped)}

    # -- planning --------------------------------------------------------------
    def _request(self, group, start, pipeline, planner, vel, acc, planning_time, attempts):
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = group
        r.start_state = start or self.current_state()
        r.pipeline_id = pipeline
        r.planner_id = planner
        r.max_velocity_scaling_factor = float(vel)
        r.max_acceleration_scaling_factor = float(acc)
        r.allowed_planning_time = float(planning_time)
        r.num_planning_attempts = int(attempts)
        r.workspace_parameters.header.frame_id = self.frame
        g.planning_options.plan_only = True
        g.planning_options.planning_scene_diff.is_diff = True
        g.planning_options.planning_scene_diff.robot_state.is_diff = True
        return g

    def _plan(self, goal, timeout_s: float) -> PlanResult:
        t0 = time.monotonic()
        res, status = run_action(self.node, self._move, goal, timeout_s)
        wall = time.monotonic() - t0
        if res is None:
            return PlanResult(False, error=str(status), plan_time=wall)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return PlanResult(False, error=error_name(res.error_code.val), plan_time=wall)
        traj = res.planned_trajectory
        return PlanResult(True, traj, plan_time=wall, duration=traj_duration(traj),
                          extra={'planner_time': res.planning_time})

    def plan_joints(self, group: str, goal: Dict[str, float], start: RobotState = None,
                    pipeline: str = 'ompl', planner: str = '', vel: float = 0.5,
                    acc: float = 0.5, planning_time: float = 2.0, attempts: int = 1,
                    tolerance: float = 1e-3) -> PlanResult:
        """Plan to a joint goal (name -> position; values are clamped into limits)."""
        g = self._request(group, start, pipeline, planner, vel, acc, planning_time, attempts)
        c = Constraints()
        for n, v in goal.items():
            c.joint_constraints.append(JointConstraint(
                joint_name=n, position=self.clamp(n, v, 2 * tolerance), tolerance_above=tolerance,
                tolerance_below=tolerance, weight=1.0))
        g.request.goal_constraints = [c]
        return self._plan(g, planning_time + 10.0)

    def plan_pose(self, group: str, link: str, pose: PoseStamped, start: RobotState = None,
                  pipeline: str = 'ompl', planner: str = '', vel: float = 0.5, acc: float = 0.5,
                  planning_time: float = 2.0, attempts: int = 1, pos_tol: float = 0.002,
                  rot_tol: float = 0.01) -> PlanResult:
        """Plan to a link pose (sphere position tolerance, absolute axis-angle tolerance)."""
        g = self._request(group, start, pipeline, planner, vel, acc, planning_time, attempts)
        pc = PositionConstraint(header=pose.header, link_name=link, weight=1.0)
        bv = BoundingVolume()
        bv.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])]
        bv.primitive_poses = [Pose(position=pose.pose.position)]
        bv.primitive_poses[0].orientation.w = 1.0
        pc.constraint_region = bv
        oc = OrientationConstraint(header=pose.header, link_name=link, weight=1.0,
                                   orientation=pose.pose.orientation,
                                   absolute_x_axis_tolerance=rot_tol,
                                   absolute_y_axis_tolerance=rot_tol,
                                   absolute_z_axis_tolerance=rot_tol)
        g.request.goal_constraints = [Constraints(position_constraints=[pc],
                                                  orientation_constraints=[oc])]
        return self._plan(g, planning_time + 10.0)

    def cartesian(self, group: str, link: str, waypoints: Sequence[Pose],
                  start: RobotState = None, max_step: float = 0.005,
                  avoid_collisions: bool = True, vel: float = 0.5, acc: float = 0.5,
                  min_fraction: float = 0.98, retime_mode: str = 'service',
                  revolute_jump: float = 0.0) -> PlanResult:
        """
        Straight-line path through the waypoints (planning frame).

        retime_mode 'service' uses the request's scaling fields, 'manual' asks for
        full speed and stretches the result by min(vel, sqrt(acc)).
        """
        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame
        req.start_state = start or self.current_state()
        req.group_name, req.link_name = group, link
        req.waypoints = list(waypoints)
        req.max_step = float(max_step)
        req.revolute_jump_threshold = float(revolute_jump)
        req.avoid_collisions = avoid_collisions
        manual = retime_mode == 'manual'
        req.max_velocity_scaling_factor = 1.0 if manual else float(vel)
        req.max_acceleration_scaling_factor = 1.0 if manual else float(acc)
        t0 = time.monotonic()
        res = call_service(self.node, self._cart, req, 10.0)
        wall = time.monotonic() - t0
        if res is None:
            return PlanResult(False, error='service failed', plan_time=wall)
        traj = res.solution
        if manual:
            traj = retime(traj, min(vel, acc ** 0.5))
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS and res.fraction >= min_fraction
        err = '' if ok else 'fraction {:.3f} ({})'.format(res.fraction,
                                                          error_name(res.error_code.val))
        return PlanResult(ok, traj, err, wall, traj_duration(traj), res.fraction)

    # -- execution -------------------------------------------------------------
    def execute(self, traj: RobotTrajectory, timeout_s: Optional[float] = None) -> tuple:
        """Run through move_group; returns (ok, error, sim seconds, wall seconds)."""
        goal = ExecuteTrajectory.Goal(trajectory=traj)
        timeout_s = timeout_s or traj_duration(traj) * 3.0 + 10.0
        t_sim, t_wall = self._sn.now(), time.monotonic()
        res, status = run_action(self.node, self._exec, goal, timeout_s)
        dt_sim, dt_wall = self._sn.now() - t_sim, time.monotonic() - t_wall
        if res is None:
            return False, str(status), dt_sim, dt_wall
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS
        if ok:
            # The controller reports success at the trajectory's end; the joints still lag it.
            self.wait_settled(traj.joint_trajectory.joint_names, self.settle_s)
            dt_sim, dt_wall = self._sn.now() - t_sim, time.monotonic() - t_wall
        return ok, '' if ok else error_name(res.error_code.val), dt_sim, dt_wall

    def wait_settled(self, names: Sequence[str], timeout_s: float) -> float:
        """Wait until every named joint's |velocity| < settle_vel (sim time); return the wait."""
        t0, wall = self._sn.now(), time.monotonic() + 5.0 * timeout_s + 2.0
        while self._sn.now() - t0 < timeout_s and time.monotonic() < wall:
            with self._lock:
                v = max((abs(self._jv.get(n, 0.0)) for n in names), default=0.0)
            if v < self.settle_vel:
                break
            self._sn.sleep(0.01)
        return self._sn.now() - t0
