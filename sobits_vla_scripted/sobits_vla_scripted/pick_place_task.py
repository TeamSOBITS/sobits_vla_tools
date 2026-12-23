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

# refactor-exempt: file over 600 lines, phase machine and its checks; split is a follow-up

"""
Scripted pick (and later place) phase machine driven by a YAML task spec.

Poses are computed in the simulator world frame from ground truth and sent to
MoveIt in the planning frame via T_plan_world = T_plan_base(TF) * inv(T_world_base(sim)),
evaluated once per episode.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import itertools
import math
import os
import threading
import time
from typing import Callable, Dict, List, Optional

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
import numpy as np
from shape_msgs.msg import SolidPrimitive

from .planning_scene import PlanningSceneClient
from .transforms import (angle_diff, inv, make_T, pose_to_T, rpy_to_mat, T_to_list, T_to_pose,
                         tilt_of, transform_to_T, xyz_rpy_to_T, yaw_of)
from .validity import ValidityMonitor

PICK_PHASES = ('pregrasp', 'approach', 'grasp', 'lift', 'retreat', 'hold')
DRIVE_PHASES = ('drive',) + PICK_PHASES
UP = np.array([0.0, 0.0, 1.0])


@dataclass
class GraspVariant:
    """One approach candidate: TCP poses (world 4x4) and its IK solutions."""

    azimuth_deg: float
    tilt_deg: float
    roll: str
    approach: np.ndarray
    grasp_T: np.ndarray
    pregrasp_T: np.ndarray
    group: str = ''
    pre_joints: Dict[str, float] = field(default_factory=dict)
    dist: float = 0.0
    cost: float = 0.0
    lift: Optional[float] = None
    grasp_joints: Dict[str, float] = field(default_factory=dict)
    extra: Dict[str, float] = field(default_factory=dict)   # fixed joints (preset lift)

    def describe(self) -> dict:
        out = {'group': self.group, 'azimuth_deg': self.azimuth_deg,
               'tilt_deg': self.tilt_deg, 'roll': self.roll, 'joint_dist': round(self.dist, 3),
               'cost': round(self.cost, 3),
               'lift': None if self.lift is None else round(self.lift, 3)}
        for k in ('approach_s', 'retreat_m', 'retreat_s', 'carry_s', 'carry_mode'):
            if hasattr(self, k):
                out[k] = getattr(self, k)
        return out


class HeadTracker:
    """
    Keeps the head camera aimed at a world point (thread, fixed sim-time rate).

    point_fn returns the point to look at; swap it with look_at() to change the gaze target.
    """

    def __init__(self, task, point_fn: Callable[[], Optional[np.ndarray]]) -> None:
        h = task.tc.get('head_aim', {})
        self.task, self.point_fn = task, point_fn
        self.period = 1.0 / float(h.get('rate_hz', 5.0))
        self.speed = float(h.get('speed', 1.0))             # [rad/s] head joint speed
        self.deadband = float(h.get('deadband', 0.01))      # [rad] resend threshold
        self.sent: Optional[list] = None
        self.n_sent = 0
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def look_at(self, point_fn: Callable[[], Optional[np.ndarray]]) -> None:
        self.point_fn = point_fn

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                point = self.point_fn()
                tgt = None if point is None else self.task.head_angles(point)
            except Exception:       # a missed pose or FK sample: keep the last command
                tgt = None
            if tgt is not None and (self.sent is None or max(
                    abs(a - b) for a, b in zip(tgt, self.sent)) > self.deadband):
                cur = self.task.mc.joints(self.task.rc['controllers']['head']['joints'])
                dist = max(abs(t - c) for t, c in zip(tgt, cur.values()))
                self.task.io.send('head', tgt, duration=max(0.3, dist / self.speed))
                self.sent, self.n_sent = tgt, self.n_sent + 1
            self.task.sn.sleep(self.period)

    def stop(self) -> dict:
        self._stop.set()
        self._t.join(2.0)
        return {'commands': self.n_sent, 'last': [round(v, 3) for v in self.sent or []]}


class SlipMonitor:
    """
    Samples the object pose in the TCP frame at a fixed sim-time rate in a thread.

    Drift and tilt change are measured against ref (default: the first sample).
    """

    def __init__(self, task, period: float = 0.1, ref: Optional[np.ndarray] = None) -> None:
        self.task, self.period, self.ref = task, period, ref
        self.samples: List[tuple] = []
        self.marks: Dict[str, int] = {}
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        t0 = self.task.sn.now()
        while not self._stop.is_set():
            T_obj, tcp = self.task.sim.get_pose(self.task.obj), self.task.tcp_world()
            if T_obj is not None and tcp is not None:
                rel = inv(tcp) @ T_obj
                if self.ref is None:
                    self.ref = rel
                self.samples.append((self.task.sn.now() - t0, rel, tcp[:3, 3].copy()))
            self.task.sn.sleep(self.period)

    def mark(self, name: str) -> None:
        self.marks[name] = len(self.samples)

    def stop(self) -> dict:
        self._stop.set()
        self._t.join(2.0)
        return self.metrics()

    def metrics(self, start: int = 0, end: Optional[int] = None) -> dict:
        """Max and final drift [mm] and object-axis tilt change [deg] in the TCP frame."""
        s = self.samples[start:end]
        if not s or self.ref is None:
            return {'samples': 0}
        drift = [1000.0 * float(np.linalg.norm(r[:3, 3] - self.ref[:3, 3])) for _, r, _ in s]
        tilt = [math.degrees(math.acos(max(-1.0, min(1.0, float(r[:3, 2] @ self.ref[:3, 2])))))
                for _, r, _ in s]
        tcp = np.array([p for _, _, p in s])
        lim = self.task.tc['score']
        return {'samples': len(s), 'duration_s': round(s[-1][0] - s[0][0], 2),
                'max_drift_mm': round(max(drift), 1), 'final_drift_mm': round(drift[-1], 1),
                'max_tilt_deg': round(max(tilt), 2), 'final_tilt_deg': round(tilt[-1], 2),
                'tcp_travel_mm': [round(1000.0 * float(v), 1) for v in np.ptp(tcp, axis=0)],
                'slip': bool(max(drift) > lim['slip_drift_mm']
                             or max(tilt) > lim['slip_tilt_deg'])}


class PhaseFailure(Exception):
    """Aborts the phase machine with a taxonomy label."""

    def __init__(self, failure_type: str, note: str) -> None:
        super().__init__(note)
        self.failure_type, self.note = failure_type, note


def tcp_frame(approach: np.ndarray, roll: str) -> np.ndarray:
    """TCP rotation: x along approach, y (closing line) level, z up ('up') or down."""
    x = approach / np.linalg.norm(approach)
    y = np.cross(UP, x)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    if roll == 'down':
        y, z = -y, -z
    return np.column_stack([x, y, z])


class PickPlaceTask:
    """Builds the planning scene and runs the pick phases for one episode."""

    def __init__(self, sn, moveit, io, sim, tf_buffer, robot_cfg: dict, task_cfg: dict,
                 driver=None) -> None:
        self.sn, self.mc, self.io, self.sim, self.tf = sn, moveit, io, sim, tf_buffer
        self.driver = driver
        self.robot_pose = driver.pose_fn if driver is not None else (
            lambda: sim.get_pose(robot_cfg['sim']['robot_entity']))
        if driver is not None and task_cfg.get('plan_with_ground_truth_base', True):
            # Plan, check and monitor with one base pose; move_group's own comes from odom.
            moveit.base_fn = lambda: self.plan_base(self.robot_pose())
        self.rc, self.tc = robot_cfg, task_cfg
        m = robot_cfg['moveit']
        self.frame, self.base_frame = m['planning_frame'], m['base_frame']
        self.ps = PlanningSceneClient(sn, m['namespace'], self.frame)
        self.tcp = robot_cfg['arm']['tcp_link']
        self.obj = task_cfg['object']['name']
        self.T_pw = np.eye(4)
        # Held while T_pw changes and obstacles are re-placed, and by each validity sample:
        # a sample never mixes obstacles and a base placed with different odom transforms.
        self.scene_lock = threading.Lock()
        self.on_grasp: Optional[Callable[[], None]] = None
        self.on_release: Optional[Callable[[], None]] = None
        self.on_landed: Optional[Callable[[], None]] = None
        self.on_withdrawn: Optional[Callable[[], None]] = None
        self._preplan: Optional[dict] = None
        self.slip_ref: Optional[np.ndarray] = None
        self.head_tracker: Optional[HeadTracker] = None
        self._head_free: Dict[tuple, bool] = {}
        self.target_local: Optional[tuple] = None
        self.reach_cache: Dict[tuple, dict] = {}
        self.variant: Optional[GraspVariant] = None
        self._centers: Dict[str, np.ndarray] = {}
        self._self_free: Dict[tuple, bool] = {}
        self._bounds: Dict[str, tuple] = {}
        self.rejects: Dict[str, int] = {}
        self.last_base: Optional[dict] = None
        self.log = sn.logger

    # -- frames ----------------------------------------------------------------
    def update_frames(self) -> np.ndarray:
        """T_plan_world from TF (plan -> base) and the simulator (world -> base)."""
        tf = self.tf.lookup_transform(self.frame, self.base_frame, rclpy_time_zero(),
                                      timeout=_duration(2.0))
        T_wb = self.robot_pose()
        self.T_pw = transform_to_T(tf.transform) @ inv(T_wb)
        return self.T_pw

    def _world_base(self) -> tuple:
        T = self.robot_pose()
        return float(T[0, 3]), float(T[1, 3]), yaw_of(T)

    def plan_base(self, T_world_base: np.ndarray) -> tuple:
        """(x, y, yaw) of a world base pose in the planning frame."""
        T = self.T_pw @ T_world_base
        return float(T[0, 3]), float(T[1, 3]), yaw_of(T)

    def base_goal(self, T_obj: np.ndarray, offset=None, spec: Optional[dict] = None,
                  yaw: Optional[float] = None) -> np.ndarray:
        """World base pose that puts a point at a base-frame offset (default: the spec's)."""
        b = spec or self.tc['base_approach']
        R = rpy_to_mat(0.0, 0.0, float(b['yaw_world']) if yaw is None else yaw)
        off = np.asarray(offset if offset is not None else b['object_in_base'], dtype=float)
        xy = T_obj[:2, 3] - R[:2, :2] @ off
        return make_T((xy[0], xy[1], 0.0), R)

    def base_free(self, goal: np.ndarray) -> bool:
        """Whole robot (current joints) collision-free with its base at the world goal."""
        res = self.mc.check_validity('', self.mc.current_state(base=self.plan_base(goal)))
        return bool(res is not None and res.valid)

    def search_base(self, T_point: np.ndarray, spec: dict, key: str, feasible,
                    cache: Optional[dict] = None) -> tuple:
        """
        First working (goal, result, index, rejects) over the spec offsets and headings.

        Candidates are spec[key] + spec['alternatives'] crossed with yaw_world +
        yaw_alternatives_deg. Every offset is tried at a heading before the next heading
        (smallest deviation from yaw_world first, ties by the rotation from the current
        heading); offsets are ordered by lateral_order(); spec search_budget_s bounds the
        wall time. feasible(goal, ik_timeout) returns a result or None. cache (one dict per
        reachability cell) puts the cell's last working candidate first and skips its failures.
        """
        self.last_base = None
        offsets = [spec[key]] + list(spec.get('alternatives', []))
        alt_deg = [float(d) for d in spec.get('yaw_alternatives_deg', [0.0])]
        yaws = [float(spec['yaw_world']) + math.radians(d) for d in alt_deg]
        cur = yaw_of(self.robot_pose())
        rank = self.lateral_order(T_point, offsets, spec)
        cands = [(i, j) for i in range(len(offsets)) for j in range(len(yaws))]
        cands.sort(key=lambda c: (round(abs(alt_deg[c[1]]), 3),
                                  round(abs(angle_diff(yaws[c[1]], cur)), 3), rank[c[0]]))
        if cache is not None:
            # With per-episode clutter a failed candidate is not a property of the cell.
            good, bad = cache.get('good'), [] if self.tc.get('clutter') else cache.get('bad', [])
            rest = [c for c in cands if c != good and c not in bad]
            cands = ([good] if good in cands else []) + rest
        timeout = float(self.rc['moveit'].get('search_ik_timeout',
                                              self.rc['moveit'].get('ik_timeout', 0.05)))
        tried = []
        deadline = time.monotonic() + float(spec.get('search_budget_s', 1e9))
        for i, j in cands:
            if time.monotonic() > deadline:
                tried.append(['budget', spec.get('search_budget_s')])
                break
            goal = self.base_goal(T_point, offsets[i], spec, yaws[j])
            tc0 = time.monotonic()
            if not self.base_free(goal):
                tried.append([*offsets[i], round(math.degrees(yaws[j]), 1), 'collision'])
                res = None
            else:
                res = feasible(goal, timeout)
                if res is None:
                    # Wall seconds spent on this candidate (search cost diagnosis).
                    tried.append([*offsets[i], round(math.degrees(yaws[j]), 1), 'no ik',
                                  round(time.monotonic() - tc0, 2)])
            if res is not None:
                if cache is not None:
                    cache['good'] = (i, j)
                self.last_base = {'offset': list(offsets[i]), 'yaw_alt_deg': alt_deg[j],
                                  'tried': len(tried) + 1}
                return goal, res, i, tried
            if cache is not None:
                cache.setdefault('bad', []).append((i, j))
        return None, None, None, tried

    def lateral_order(self, T_point: np.ndarray, offsets: list, spec: dict) -> List[int]:
        """
        Rank of each offset: closest to the preferred lateral offset first, then depth change.

        spec['lateral'] = {gain, center_from: <obstacle> | center_world: [x, y]}: the preferred
        base-frame y moves the base toward the centre by gain * (point's lateral distance).
        """
        lat = spec.get('lateral')
        if not lat:
            return list(range(len(offsets)))          # list order
        c = self.lateral_center(lat)
        yaw = float(spec['yaw_world'])
        side = np.array([-math.sin(yaw), math.cos(yaw)])      # base +y in world
        y_pref = float(offsets[0][1]) - float(lat.get('gain', 0.5)) * float(
            (c - T_point[:2, 3]) @ side)
        key = [(round(abs(float(o[1]) - y_pref), 3), round(abs(float(o[0]) - offsets[0][0]), 3),
                i) for i, o in enumerate(offsets)]
        order = sorted(range(len(offsets)), key=lambda i: key[i])
        return [order.index(i) for i in range(len(offsets))]

    def lateral_center(self, lat: dict) -> np.ndarray:
        """World xy the base is pulled toward (an obstacle's bounds centre, cached)."""
        if 'center_world' in lat:
            return np.asarray(lat['center_world'][:2], dtype=float)
        name = lat['center_from']
        if name not in self._centers:
            lo, hi = self.sim.get_bounds(name)
            self._centers[name] = (np.asarray(lo[:2]) + np.asarray(hi[:2])) / 2.0
        return self._centers[name]

    def off_limits(self, sol: Dict[str, float], group: str) -> bool:
        """
        No full-turn group joint (range >= 2 pi) within arm.ik_limit_margin of its limit.

        KDL also returns flipped wrists (SOBIT LIGHT: forearm roll at +-pi) that reach the same
        pose but leave no room for the Cartesian lift after it. Joints with a shorter range sit
        near their limits in normal reaches (SOBIT LIGHT shoulder pitch). No margin: True.
        arm.ik_joint_max bounds single joints outright (SOBIT LIGHT forearm roll |q| <= 2).
        """
        jmax = self.rc['arm'].get('ik_joint_max') or {}
        if any(abs(sol[j]) > float(v) for j, v in jmax.items() if j in sol):
            return False            # arm.ik_joint_max {joint: |q| bound}: the flipped branch
        m = float(self.rc['arm'].get('ik_limit_margin', 0.0))
        if m <= 0.0:
            return True
        for j in self._group_joints(group):
            lim = self.mc.urdf.limits.get(j)
            if lim and j in sol and lim[1] - lim[0] >= 2 * math.pi - 1e-3 and \
                    not lim[0] + m <= sol[j] <= lim[1] - m:
                return False
        return True

    @staticmethod
    def base_back(T_base: np.ndarray, dist: float) -> np.ndarray:
        """Return the base pose dist behind T_base along its own x (heading kept)."""
        return T_base @ make_T((-float(dist), 0.0, 0.0))

    def retreat_base(self, dist: float) -> dict:
        """Back the base straight out by dist (arm and grip held); re-place the obstacles."""
        if self.driver is None:
            raise PhaseFailure('other', 'grasp.retreat_by_base without a base driver')
        res = self.driver.drive_to(self.base_back(self.robot_pose(), dist),
                                   self.tc['grasp'].get('retreat_drive_tol'))
        info = {k: res[k] for k in ('ok', 'err_xy', 'err_yaw_deg', 'drive_s')}
        info.update(self.refresh_obstacles())
        if not res['ok']:
            raise PhaseFailure('timeout', 'base retreat did not converge: {}'.format(res))
        return info

    def retreat_dist(self, v: 'GraspVariant', T_lifted: np.ndarray) -> float:
        """
        Return the retreat distance: grasp.retreat, or longer.

        Longer: until the TCP is outside the support's bounds box along the horizontal approach
        by grasp.retreat_clearance (grasp.retreat_clear_of names the box).
        """
        g = self.tc['grasp']
        name = g.get('retreat_clear_of')
        if not name:
            return float(g['retreat'])
        if name not in self._bounds:
            self._bounds[name] = self.sim.get_bounds(name)
        lo, hi = self._bounds[name]
        d, p = -_horizontal(v.approach), T_lifted[:3, 3]
        exit_t = min(((hi[k] if d[k] > 0 else lo[k]) - p[k]) / d[k]
                     for k in (0, 1) if abs(d[k]) > 1e-9)
        return max(float(g['retreat']), exit_t + float(g.get('retreat_clearance', 0.0)))

    def lift_seed(self, group: str, z_tcp: float) -> Dict[str, float]:
        """Lift joint seed from the TCP height (arm.lift: joint, z_offset), for groups with it."""
        lift = self.rc['arm'].get('lift')
        if not lift or lift['joint'] not in self._group_joints(group):
            return {}
        return {lift['joint']: self.mc.clamp(lift['joint'], z_tcp - float(lift['z_offset']),
                                             0.0)}

    def preset_lift(self) -> bool:
        return self.rc['arm'].get('lift', {}).get('mode', 'seeded') == 'preset'

    def lift_candidates(self, z_tcp: float, current: Optional[float]) -> List[float]:
        """
        Return the preset lifts in order: current, clamp(z_tcp - z_offset) + each preset delta.

        Clipped, de-duplicated, without lifts where the robot (current joints) self-collides.
        """
        lift = self.rc['arm']['lift']
        j = lift['joint']
        lo, hi = self.mc.urdf.limits[j]
        lo, hi = lo + 1e-4, hi - 1e-4
        ref = min(max(z_tcp - float(lift['z_offset']), lo), hi)
        vals = ([current] if current is not None else []) + [
            ref + float(d) for d in lift.get('preset_deltas', [0.0, -0.1, 0.1, -0.2, 0.2])]
        out = []
        for val in vals:
            val = round(min(max(val, lo), hi), 3)
            # Lifts closer than dedupe_tol are the same body position (it stops ~5 mm off).
            if any(abs(val - o) < float(lift.get('dedupe_tol', 1e-3)) for o in out) or \
                    not self.lift_self_free(val):
                continue
            out.append(val)
        return out

    def lift_self_free(self, lift: float) -> bool:
        """No robot-robot contact with the lift at this value and the other joints as measured."""
        j = self.rc['arm']['lift']['joint']
        js = self.mc.joints()
        key = (lift, tuple(round(v, 1) for n, v in sorted(js.items()) if n != j))
        if key not in self._self_free:
            res = self.mc.check_validity('', self.mc.current_state({j: lift}))
            robot = 0       # moveit_msgs/ContactInformation.ROBOT_LINK
            self._self_free[key] = res is not None and not any(
                c.body_type_1 == robot and c.body_type_2 == robot for c in res.contacts)
        return self._self_free[key]

    def posture_ik(self, group: str, T: np.ndarray, seed: Dict[str, float], timeout: float,
                   base=None) -> Optional[Dict[str, float]]:
        """
        IK outside the flipped branch (off_limits): the given seed, then the start posture.

        From a low grasp KDL seeded with the measured joints finds only the flipped wrist for
        the carry pose (SOBIT LIGHT bottom board); the folded start posture seeds the normal one.
        """
        lj = self.rc['arm'].get('lift', {}).get('joint')
        posture = {}
        for ctrl, vals in self.rc.get('start_posture', {}).items():
            names = self.rc.get('controllers', {}).get(ctrl, {}).get('joints', [])
            posture.update({n: q for n, q in zip(names, vals)
                            if n in self._group_joints(group) and n != lj})
        for s in (seed, dict(seed or {}, **posture)):
            sol = self.mc.compute_ik(group, self.tcp, self.stamped(T), seed=s or None,
                                     avoid_collisions=True, timeout_s=timeout, base=base)
            if sol is not None and self.off_limits(sol, group):
                return sol
        return None

    def ik_configs(self, z_tcp: float, seed: Optional[Dict[str, float]] = None) -> List[tuple]:
        """
        Return the (group, IK seed, fixed joints) to try in order.

        seeded: each group, lift seeded from z_tcp; preset: the first group at each lift
        candidate (lift fixed in the state), then the groups with the lift joint only when
        arm.lift.body_fallback is set.
        """
        lift = self.rc['arm'].get('lift', {})
        groups = [g['name'] for g in self.rc['arm']['groups']]
        if not self.preset_lift():
            # An explicit seed (measured joints after the drive) keeps its lift value.
            return [(gr, dict(self.lift_seed(gr, z_tcp), **(seed or {})), {}) for gr in groups]
        j = lift['joint']
        cur = (seed or {}).get(j, self.mc.joints().get(j))
        out = [(groups[0], dict(seed or {}, **{j: val}), {j: val})
               for val in self.lift_candidates(z_tcp, cur)]
        if lift.get('body_fallback', False):
            out += [(gr, dict(self.lift_seed(gr, z_tcp), **(seed or {})), {})
                    for gr in groups[1:] if j in self._group_joints(gr)]
        return out

    def set_lift(self, v: 'GraspVariant', rec: dict) -> None:
        """Move the body to a preset-lift variant's lift when the measured one is off."""
        lift = self.rc['arm'].get('lift', {})
        j = lift.get('joint')
        if not v.extra or j not in v.extra:
            return
        tol = float(lift.get('arrive_tol', 0.01))
        if abs(self.mc.joints([j])[j] - v.extra[j]) > tol:
            rec['lift_moved_to'] = v.extra[j]
            if not self.io.move('body', [v.extra[j]], tol=tol):
                raise PhaseFailure('other', 'lift did not reach {:.3f}'.format(v.extra[j]))

    def lift_off(self, v: 'GraspVariant') -> float:
        """|measured - planned| lift of a preset-lift variant when above arm.lift.recheck_tol."""
        lift = self.rc['arm'].get('lift', {})
        j = lift.get('joint')
        if not v.extra or j not in v.extra:
            return 0.0
        d = abs(self.mc.joints([j])[j] - v.extra[j])
        return d if d > float(lift.get('recheck_tol', 1e9)) else 0.0

    def cell_cache(self, T_point: np.ndarray, kind: str) -> dict:
        """Per-run reachability cache entry for (kind, support level, x cell, y cell)."""
        cell = float(self.tc.get('search_cache_cell', 0.05))
        key = (kind, round(float(T_point[2, 3]), 2), int(math.floor(T_point[0, 3] / cell)),
               int(math.floor(T_point[1, 3] / cell)))
        return self.reach_cache.setdefault(key, {})

    def to_plan(self, T_world: np.ndarray) -> np.ndarray:
        return self.T_pw @ T_world

    def stamped(self, T_world: np.ndarray) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        ps.pose = T_to_pose(self.to_plan(T_world))
        return ps

    def tcp_world(self) -> Optional[np.ndarray]:
        """TCP in world from FK relative to the base and the ground-truth base pose (not odom)."""
        fk = self.mc.compute_fk([self.tcp, self.base_frame])
        if fk is None:
            return None
        return self.robot_pose() @ inv(pose_to_T(fk[self.base_frame])) @ pose_to_T(fk[self.tcp])

    # -- scene -----------------------------------------------------------------
    def hand_links(self) -> List[str]:
        return self.mc.urdf.descendants(self.rc['arm']['hand_root_link'])

    def object_center(self, T_obj: np.ndarray) -> np.ndarray:
        """Shape centre in world; the object origin may sit at the base."""
        s = self.tc['object']['shape']
        off = s['height'] / 2.0 if s.get('origin', 'base') == 'base' else 0.0
        return (T_obj @ np.array([0.0, 0.0, off, 1.0]))[:3]

    def build_scene(self) -> dict:
        """Recreate obstacles and the object from simulator poses; returns their poses."""
        with self.scene_lock:
            return self._build_scene()

    def _build_scene(self) -> dict:
        self.ps.clear(self.object_ids())
        self.apply_padding()
        self.update_frames()
        poses = {}
        for ob in self.tc.get('obstacles', []):
            name, geo = ob['name'], ob['geometry']
            if geo['type'] == 'world_boxes':
                self.add_world_boxes(name, geo)
                continue
            T = self.sim.get_pose(name)
            poses[name] = T
            if geo['type'] == 'mesh':
                ok = self.ps.add_mesh(name, geo['file'], self.to_plan(T), geo.get('scale', 1.0),
                                      xyz_rpy_to_T(geo.get('local_pose', [0] * 6)))
            elif geo['type'] == 'bounds_box':
                lo, hi = self.sim.get_bounds(name)
                pad = float(geo.get('padding', 0.0))
                ok = self.ps.add_box(name, hi - lo + 2 * pad,
                                     self.to_plan(make_T((lo + hi) / 2.0)))
            elif geo['type'] == 'boxes':
                boxes = [(b['size'], xyz_rpy_to_T(b['pose'])) for b in geo['boxes']]
                ok = self.ps.add_boxes(name, boxes, self.to_plan(T))
            else:
                raise ValueError('obstacle geometry {!r}'.format(geo['type']))
            if not ok:
                raise PhaseFailure('other', 'planning scene: adding {} failed'.format(name))
        T_obj = self.sim.get_pose(self.obj)
        poses[self.obj] = T_obj
        s = self.tc['object']['shape']
        T_c = T_obj.copy()
        T_c[:3, 3] = self.object_center(T_obj)
        if not self.ps.add_cylinder(self.obj, s['height'], s['radius'], self.to_plan(T_c)):
            raise PhaseFailure('other', 'planning scene: adding object failed')
        return poses

    def add_world_boxes(self, name: str, geo: dict) -> None:
        """Add axis-aligned world boxes [min, max] (structure without a queryable entity)."""
        boxes = []
        for lo, hi in geo['boxes']:
            lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
            boxes.append((hi - lo, make_T((lo + hi) / 2.0)))
        if not self.ps.add_boxes(name, boxes, self.to_plan(np.eye(4))):
            raise PhaseFailure('other', 'planning scene: adding {} failed'.format(name))

    def apply_padding(self, enabled: bool = True) -> None:
        """Pad the arm links below padding_root_link (hand excluded); every other link 0."""
        pad = float(self.rc['arm'].get('link_padding', 0.0)) if enabled else 0.0
        root = self.rc['arm'].get('padding_root_link', self.rc['arm']['hand_root_link'])
        hand = set(self.hand_links())
        padded = {n for n in self.mc.urdf.descendants(root) if n not in hand}
        links = self.mc.urdf.descendants(self.base_frame)
        self.ps.set_link_padding({n: (pad if n in padded else 0.0) for n in links})

    def object_ids(self) -> List[str]:
        """Planning-scene ids this task owns (also left over from earlier processes)."""
        return [self.obj] + [o['name'] for o in self.tc.get('obstacles', [])]

    def supports(self) -> List[str]:
        return [o['name'] for o in self.tc.get('obstacles', []) if o.get('support')]

    # -- grasp geometry --------------------------------------------------------
    def variants(self, T_obj: np.ndarray, T_robot: np.ndarray,
                 spec: Optional[dict] = None) -> List[GraspVariant]:
        """Grasp (or release) candidates in search order (nominal first)."""
        g = spec or self.tc['grasp']
        a0 = g['approach']
        base_yaw = math.atan2(T_robot[1, 0], T_robot[0, 0]) if a0.get('frame') == 'base' else 0.0
        if a0.get('frame') == 'object':
            # Heading along the object's long axis (axis_yaw_deg in its frame), the end nearer
            # to the base heading: the fingers then close across the narrow side.
            by = math.atan2(T_robot[1, 0], T_robot[0, 0])
            h = math.atan2(T_obj[1, 0], T_obj[0, 0]) + math.radians(a0.get('axis_yaw_deg', 0.0))
            base_yaw = by + (h - by + math.pi / 2.0) % math.pi - math.pi / 2.0
        srch = g.get('search', {})
        azs = [a0.get('azimuth_deg', 0.0) + d for d in srch.get('azimuth_deg', [0.0])]
        tilts = [a0.get('tilt_deg', 0.0) + d for d in srch.get('tilt_deg', [0.0])]
        rolls = srch.get('roll', ['up'])
        axis = T_obj @ np.array([0.0, 0.0, g['grasp_height'], 1.0])
        out = []
        for az, tilt, roll in itertools.product(azs, tilts, rolls):
            yaw, t = base_yaw + math.radians(az), math.radians(tilt)
            a = np.array([math.cos(yaw) * math.cos(t), math.sin(yaw) * math.cos(t), -math.sin(t)])
            R = tcp_frame(a, roll)
            grasp = make_T(axis[:3] + a * g['tcp_offset'], R)
            pre = make_T(grasp[:3, 3] - a * g.get('standoff', 0.0), R)
            out.append(GraspVariant(az, tilt, roll, a, grasp, pre))
        return out

    def variant_cost(self, v: GraspVariant, spec: Optional[dict] = None) -> float:
        """Joint distance plus penalties for leaving the nominal approach (config weights)."""
        g = spec or self.tc['grasp']
        w = g.get('variant_cost', {})
        a0 = g['approach']
        rolls = g.get('search', {}).get('roll', ['up'])
        return (float(w.get('joint', 1.0)) * v.dist
                + float(w.get('tilt_per_10deg', 0.0))
                * abs(v.tilt_deg - a0.get('tilt_deg', 0)) / 10
                + float(w.get('azimuth_per_10deg', 0.0))
                * abs(v.azimuth_deg - a0.get('azimuth_deg', 0)) / 10
                + float(w.get('roll_change', 0.0)) * (v.roll != rolls[0]))

    # refactor-exempt: one IK search over groups and candidates, rejects counted inline
    def select_variant(self, T_obj: np.ndarray, T_robot: np.ndarray,
                       base: Optional[np.ndarray] = None,
                       seed: Optional[Dict[str, float]] = None,
                       timeout: Optional[float] = None) -> Optional[GraspVariant]:
        """
        Lowest-cost variant with collision-free pregrasp and grasp IK, first group first.

        base (world 4x4) evaluates IK with the base at that pose instead of the current one.
        Groups and lifts come from ik_configs() (seeded or preset lift); motion_checks() must
        pass (approach, lift, retreat, carry). Rejections count in self.rejects.
        """
        g = self.tc['grasp']
        timeout = timeout or float(self.rc['moveit'].get('ik_timeout', 0.05))
        max_c = int(g.get('search', {}).get('max_candidates', 3))
        hand = self.hand_links()
        pb = None if base is None else self.plan_base(base)
        cur = self.mc.joints()
        z_tcp = float(self.variants(T_obj, T_robot if base is None else base)[0].grasp_T[2, 3])
        rj = self.rejects
        pre_az = g.get('search_prefilter_azimuth_deg') if base is not None else None
        collect = int(g.get('search', {}).get('collect', 0))      # 0: every variant
        roll0 = g.get('search', {}).get('roll', ['up'])[0]
        for group, gseed, extra in self.ik_configs(z_tcp, seed):
            found = []
            vs = self.variants(T_obj, T_robot if base is None else base)
            # Lowest approach penalty first (search: prefilter variants before all others).
            key = [(0 if (pre_az and v.azimuth_deg in pre_az and v.tilt_deg == 0.0
                          and v.roll == roll0) else 1, self.variant_cost(v)) for v in vs]
            vs = [v for _, v in sorted(zip(key, vs), key=lambda kv: kv[0])]
            n_pre = sum(1 for k in key if k[0] == 0)
            # search_prefilter_fallback: past the prefilter, try the rest (e.g. tilted grasps).
            fallback = bool(g.get('search_prefilter_fallback', False))
            for k, v in enumerate(vs):
                if pre_az and k == n_pre and not found:
                    rj['prefilter'] = rj.get('prefilter', 0) + 1
                    if not fallback:
                        break
                if collect and len(found) >= collect:
                    break                   # enough solutions to choose from
                sol = self.mc.compute_ik(group, self.tcp, self.stamped(v.pregrasp_T),
                                         seed=gseed or None, avoid_collisions=True,
                                         timeout_s=timeout, base=pb)
                if sol is None:
                    rj['pregrasp_ik'] = rj.get('pregrasp_ik', 0) + 1
                    continue
                if not self.off_limits(sol, group):
                    rj['ik_at_limit'] = rj.get('ik_at_limit', 0) + 1
                    # grasp.search.posture_retry: once more from the start posture (normal branch).
                    sol = (self.posture_ik(group, v.pregrasp_T, {}, timeout, base=pb)
                           if g.get('search', {}).get('posture_retry') else None)
                    if sol is None:
                        continue
                names = [n for n in sol if n in self._group_joints(group)]
                v.group, v.extra = group, dict(extra)
                v.pre_joints = {n: sol[n] for n in names}
                v.dist = float(np.linalg.norm([sol[n] - cur[n] for n in names]))
                v.cost = self.variant_cost(v)
                v.lift = sol.get(self.rc['arm'].get('lift', {}).get('joint', ''))
                found.append(v)
            if not found:
                continue
            self.last_feasible = len(found)
            # Grasp-pose IK with the object touchable, seeded from the pregrasp solution.
            self.ps.set_allowed([self.obj], hand, True)
            try:
                for v in sorted(found, key=lambda c: c.cost)[:max_c]:
                    if g.get('grasp_ik_check', True):
                        sol = self.mc.compute_ik(group, self.tcp, self.stamped(v.grasp_T),
                                                 seed=dict(v.pre_joints, **v.extra),
                                                 avoid_collisions=True, timeout_s=timeout,
                                                 base=pb)
                        if sol is None:
                            rj['grasp_ik'] = rj.get('grasp_ik', 0) + 1
                            continue
                        jump = max(abs(sol[n] - v.pre_joints[n]) for n in v.pre_joints)
                        if jump >= float(g.get('max_joint_jump', 1.0)):
                            rj['jump'] = rj.get('jump', 0) + 1
                            continue
                    else:
                        # The approach path below reaches the grasp pose continuously.
                        sol = dict(v.pre_joints)
                    v.grasp_joints = {n: sol[n] for n in v.pre_joints}
                    if self.motion_checks(v, pb, T_obj, base):
                        return v
            finally:
                self.ps.set_allowed([self.obj], hand, False)
        return None

    def motion_checks(self, v: GraspVariant, pb: Optional[tuple], T_obj: np.ndarray,
                      base: Optional[np.ndarray]) -> bool:
        """
        Check the motions of a variant, cheapest first.

        Approach (and its duration), then post_grasp_ok (lift, retreat, carry), each as the
        phase executes it; the first failing kind is counted in self.rejects.
        """
        g, rj = self.tc['grasp'], self.rejects
        why = None
        # Base search: a little stricter, the re-check from the measured state varies.
        slack = float(g.get('search_slack_s', 0.0)) if base is not None else 0.0
        if not self.approach_ok(v, pb):
            why = 'approach'
        elif v.approach_s > float(self.tc.get('budgets', {}).get('approach', 1e9)) - float(
                g.get('approach_margin_s', 0.0)) - slack:
            why = 'approach_slow'          # e.g. a joint flip inside the straight approach
        else:
            v.grasp_joints = {n: v.approach_joints[n] for n in v.pre_joints}
            if any(g.get(k, False) for k in ('check_lift', 'check_retreat', 'check_carry')):
                why = self.post_grasp_ok(v, pb, T_obj, base)
        if why:
            rj[why] = rj.get(why, 0) + 1
        return why is None

    def virtual_object(self, v: GraspVariant, T_obj: np.ndarray, vid: str):
        """Return the object as an attached cylinder in the TCP frame (checks before the grasp)."""
        Tc = make_T(self.object_center(T_obj))
        aco = AttachedCollisionObject(link_name=self.tcp, touch_links=self.hand_links())
        s = self.tc['object']['shape']
        aco.object = CollisionObject(id=vid, operation=CollisionObject.ADD,
                                     pose=T_to_pose(inv(v.grasp_T) @ Tc))
        aco.object.header.frame_id = self.tcp
        aco.object.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                                dimensions=[float(s['height']),
                                                            float(s['radius'])])]
        aco.object.primitive_poses = [T_to_pose(np.eye(4))]
        return aco

    def _cart(self, group: str, targets_world: List[np.ndarray], start=None, avoid: bool = True,
              min_fraction: Optional[float] = None, good_s: float = 1e9,
              tries: Optional[int] = None, early_stop: bool = True):
        """
        Plan Cartesian with the execution parameters, up to cartesian.tries times.

        The first valid result not slower than good_s wins, else the fastest valid, else the
        longest.
        """
        c = self.rc['moveit']['cartesian']
        best = None
        self.last_cart_tries = []
        for _ in range(max(1, int(c.get('tries', 1) if tries is None else tries))):
            res = self.mc.cartesian(group, self.tcp, [T_to_pose(self.to_plan(t))
                                                      for t in targets_world],
                                    start=start, max_step=c['max_step'], avoid_collisions=avoid,
                                    vel=c['velocity_scaling'], acc=c['acceleration_scaling'],
                                    min_fraction=c['min_fraction'] if min_fraction is None
                                    else min_fraction, retime_mode=c['retime_mode'])
            pts = res.trajectory.joint_trajectory.points if res.trajectory else []
            if res.ok and len(pts) > 1 and res.duration <= 0.0:
                res.ok, res.error = False, 'zero-duration trajectory (time parameterization)'
            self.last_cart_tries.append([round(res.fraction, 3), round(res.duration, 3)])
            if best is None or (res.ok and (not best.ok or res.duration < best.duration)) or (
                    not best.ok and not res.ok and res.fraction > best.fraction):
                best = res
            if res.ok and res.duration <= good_s:
                break
            if early_stop and not res.ok and res.fraction < 0.5 and best is res:
                break                       # blocked early: more tries will not help
        return best

    def path_in_bounds(self, res) -> bool:
        """Check that every planned point is within arm.ik_joint_max (RRT can swing past it)."""
        jmax = self.rc['arm'].get('ik_joint_max') or {}
        if not jmax or res is None or not res.ok or res.trajectory is None:
            return True
        jt = res.trajectory.joint_trajectory
        idx = [(jt.joint_names.index(j), float(v)) for j, v in jmax.items() if j in jt.joint_names]
        return all(abs(p.positions[i]) <= v for p in jt.points for i, v in idx)

    def _bounded(self, res):
        """Mark a plan whose path leaves arm.ik_joint_max as failed (a retry re-plans)."""
        if not self.path_in_bounds(res):
            res.ok = False
            res.error = 'path leaves arm.ik_joint_max'
            self.rejects['path_bounds'] = self.rejects.get('path_bounds', 0) + 1
        return res

    def _joint_plan(self, group: str, goal: Dict[str, float], start=None, good_s: float = 1e9):
        """
        plan_joints up to moveit.joint_tries times (RRT paths vary): as _cart, fastest wins.

        Task joint_move {max_s, tries}: more tries until a path of at most max_s is found; a
        longer one (RRT detour, long arm rotation) is rejected.
        """
        m = self.rc['moveit']
        jm = self.tc.get('joint_move', {})
        max_s = float(jm.get('max_s', 1e9))
        tries = max(int(m.get('planning_retries', 1)), int(m.get('joint_tries', 1)),
                    int(jm.get('tries', 1)))
        good_s = min(good_s, max_s)
        best = None
        for _ in range(tries):
            res = self._bounded(self.mc.plan_joints(
                group, goal, start=start, pipeline=m['pipeline'], planner=m['planner'],
                vel=m['velocity_scaling'], acc=m['acceleration_scaling'],
                planning_time=m['planning_time'], attempts=m['planning_attempts']))
            if best is None or (res.ok and (not best.ok or res.duration < best.duration)):
                best = res
            if res.ok and (res.duration <= good_s or tries <= 1):
                break
        if best is not None and best.ok and best.duration > max_s:
            best.ok = False
            best.error = 'path {:.2f} s > joint_move.max_s {}'.format(best.duration, max_s)
        return best

    def _exec_cartesian(self, group: str, target: np.ndarray, start,
                        good_s: float = 1e9, search: bool = False) -> object:
        """Cartesian check as the phases execute it; base search: cartesian.search_tries."""
        c = self.rc['moveit']['cartesian']
        return self._cart(group, [target], start, good_s=good_s,
                          tries=c.get('search_tries') if search else None)

    # refactor-exempt: ordered lift/retreat/carry checks in one collision-allow scope
    def post_grasp_ok(self, v: GraspVariant, pb: Optional[tuple], T_obj: np.ndarray,
                      base: Optional[np.ndarray]) -> Optional[str]:
        """
        Check lift, retreat and the carry move; return the failing kind or None.

        Lift with open and closed hand (hand-support as configured), object attached, padding
        off as at execution.
        """
        g = self.tc['grasp']
        hand = self.hand_links()
        grip = self.io.grip_targets(g['grip'])
        start = dict(getattr(v, 'approach_joints', None) or v.grasp_joints, **v.extra)
        vid = self.obj + '_lift_check'
        aco = self.virtual_object(v, T_obj, vid)
        lifted_T = v.grasp_T @ _up(g['lift'], v.grasp_T)

        def state(joints):
            st = self.mc.current_state(joints, pb)
            st.attached_collision_objects = [aco]
            return st
        self.ps.set_allowed([self.obj, vid], hand + self.supports() + [self.obj], True)
        self.allow_hand_support(True)
        self.apply_padding(False)
        try:
            fr, res = [], None
            for gr in (1.0, g['grip']):
                # Fingers stop on the object short of the grip target: open and target hands.
                res = self._exec_cartesian(v.group, lifted_T,
                                           state(dict(start, **self.io.grip_targets(gr))),
                                           search=base is not None)
                fr.append(round(res.fraction, 3))
                if not res.ok:
                    break
            v.lift_fraction = min(fr)
            if not res.ok:
                return 'lift' if g.get('check_lift', False) else None
            self.allow_hand_support(False)
            jt = res.trajectory.joint_trajectory
            lifted = dict(start, **grip, **dict(zip(jt.joint_names, jt.points[-1].positions)))
            if not (g.get('check_retreat', False) or g.get('check_carry', False)):
                return None
            v.retreat_m = round(self.retreat_dist(v, lifted_T), 3)
            back = make_T(lifted_T[:3, 3] - _horizontal(v.approach) * v.retreat_m,
                          lifted_T[:3, :3])
            limit = float(self.tc.get('budgets', {}).get('retreat', 1e9)) - float(
                g.get('retreat_margin_s', 0.0)) - (
                float(g.get('search_slack_s', 0.0)) if base is not None else 0.0)
            base_T = base if base is not None else self.robot_pose()
            if g.get('retreat_by_base', False):
                # The base backs out (arm still): the carry move is checked from there.
                base_T = self.base_back(base_T, v.retreat_m)
                pb = self.plan_base(base_T)
                back = make_T(lifted_T[:3, 3] + base_T[:3, 3] - (
                    base if base is not None else self.robot_pose())[:3, 3], lifted_T[:3, :3])
                v.retreat_s = round(v.retreat_m / (0.5 * float(self.rc['base']['max_lin'])), 3)
                v.retreat_fraction, res = 1.0, None
            else:
                res = self._exec_cartesian(v.group, back, state(lifted), limit,
                                           search=base is not None)
                v.retreat_fraction, v.retreat_s = round(res.fraction, 3), round(res.duration, 3)
            if res is not None and not res.ok:
                self.last_retreat_fail = {'fraction': v.retreat_fraction, 'error': res.error,
                                          'retreat_m': v.retreat_m,
                                          'back_xyz': [round(float(x), 3) for x in back[:3, 3]]}
                if getattr(self, 'debug_checks', False):
                    # Diagnosis only: first colliding state of the unchecked retreat.
                    free = self._cart(v.group, [back], state(lifted), avoid=False,
                                      min_fraction=0.0, tries=1)
                    jt = free.trajectory.joint_trajectory if free.trajectory else None
                    for k, pt in enumerate(jt.points if jt else []):
                        r = self.mc.check_validity('', state(dict(lifted, **dict(
                            zip(jt.joint_names, pt.positions)))))
                        if r is not None and not r.valid:
                            self.last_retreat_fail['first_contact'] = [k, len(jt.points), sorted(
                                {'{}|{}:{:.4f}'.format(c.contact_body_1, c.contact_body_2,
                                                       c.depth) for c in r.contacts})[:6]]
                            break
                return 'retreat'
            back_j = dict(lifted) if res is None else dict(lifted, **dict(zip(
                res.trajectory.joint_trajectory.joint_names,
                res.trajectory.joint_trajectory.points[-1].positions)))
            if not g.get('check_carry', False) or 'carry' not in self.tc:
                return None
            carry_T = make_T((base_T @ np.array([*self.tc['carry']['tcp_in_base'], 1.0]))[:3],
                             back[:3, :3])
            res = self._exec_cartesian(v.group, carry_T, state(back_j), limit - v.retreat_s,
                                       search=base is not None)
            carry_s, v.carry_mode = res.duration, 'cartesian'
            if not res.ok:
                # As move_to_carry: joint space over the lift candidates (body moved first).
                res, carry_s = None, None
                for gr, gseed, extra in self.ik_configs(float(carry_T[2, 3]), back_j):
                    sol = self.posture_ik(gr, carry_T, gseed, 0.1, base=pb)
                    if sol is None:
                        continue
                    goal = {n: sol[n] for n in sol if n in self._group_joints(gr)}
                    travel = sum(abs(extra[j] - back_j.get(j, extra[j])) for j in extra) / float(
                        self.rc['controllers']['body'].get('speed', 0.3)) if extra else 0.0
                    res = self._joint_plan(gr, goal, state(dict(back_j, **extra)),
                                           limit - v.retreat_s - travel)
                    if res.ok:
                        carry_s, v.carry_mode = res.duration + travel, 'joint_space'
                        v.carry_goal = (gr, goal, dict(extra))
                        break
                if carry_s is None:
                    return 'carry'
            v.carry_s = round(carry_s, 3)
            if v.retreat_s + v.carry_s > limit:
                return 'retreat_carry_slow'
            return None
        finally:
            self.apply_padding(True)
            self.allow_hand_support(False)
            self.ps.set_allowed([self.obj], self.supports(), False)

    def variant_still_ok(self, v: GraspVariant, T_obj: np.ndarray) -> bool:
        """Re-check a variant's pregrasp IK and motion_checks at the current base and lift."""
        hand = self.hand_links()
        if v.extra:
            # Plan with the measured lift (the body is where it is now).
            v.extra = {j: self.mc.joints([j])[j] for j in v.extra}
        sol = self.mc.compute_ik(v.group, self.tcp, self.stamped(v.pregrasp_T),
                                 seed=dict(v.pre_joints, **v.extra), avoid_collisions=True,
                                 timeout_s=float(self.rc['moveit'].get('retry_ik_timeout', 0.2)))
        if sol is None:
            return False
        v.pre_joints = {n: sol[n] for n in v.pre_joints}
        self.ps.set_allowed([self.obj], hand, True)
        try:
            return self.motion_checks(v, None, T_obj, None)
        finally:
            self.ps.set_allowed([self.obj], hand, False)

    def allow_hand_support(self, allowed: bool) -> None:
        """Hand-support contact during the lift (grasp.lift_allow_hand_support): fingers graze."""
        if self.tc['grasp'].get('lift_allow_hand_support', False):
            self.ps.set_allowed(self.hand_links(), self.supports(), allowed)

    def approach_ok(self, v: GraspVariant, pb: Optional[tuple]) -> bool:
        """Check the straight approach pregrasp -> grasp from the variant's pregrasp joints."""
        g = self.tc['grasp']
        limit = float(self.tc.get('budgets', {}).get('approach', 1e9)) - float(
            g.get('approach_margin_s', 0.0))
        res = self._exec_cartesian(v.group, v.grasp_T,
                                   self.mc.current_state(dict(v.pre_joints, **v.extra), pb), limit,
                                   search=pb is not None)
        v.approach_fraction, v.approach_s = round(res.fraction, 3), round(res.duration, 3)
        pts = res.trajectory.joint_trajectory.points if res.trajectory else []
        if res.ok and pts:
            # The lift starts where the approach ends (redundant chains drift off the grasp IK).
            v.approach_joints = dict(zip(res.trajectory.joint_trajectory.joint_names,
                                         pts[-1].positions))
        return res.ok

    def _group_joints(self, group: str) -> set:
        """Joints of a planning group, from the controllers listed for it in the config."""
        ctrls = next(g['controllers'] for g in self.rc['arm']['groups'] if g['name'] == group)
        return {j for c in ctrls for j in self.rc['controllers'][c]['joints']}

    # -- motion helpers ----------------------------------------------------------
    def _execute(self, rec: dict, res, what: str, ftype: str) -> None:
        rec['plan_s'] = round(rec.get('plan_s', 0.0) + res.plan_time, 3)
        rec['traj_s'] = round(res.duration, 3)
        if not res.ok:
            raise PhaseFailure(ftype, '{} planning failed: {}'.format(what, res.error))
        ok, err, t_sim, t_wall = self.mc.execute(res.trajectory)
        rec['exec_s'] = round(t_sim, 3)
        rec['exec_wall_s'] = round(t_wall, 3)
        if not ok:
            raise PhaseFailure('other', '{} execution failed: {}'.format(what, err))

    def approach_problem(self, res) -> Optional[str]:
        """Why an approach plan cannot be executed (short, or over the approach budget)."""
        if not res.ok:
            return 'fraction {:.3f} ({})'.format(res.fraction, res.error)
        limit = float(self.tc.get('budgets', {}).get('approach', 1e9)) - float(
            self.tc['grasp'].get('approach_exec_margin_s', 0.0))
        if res.duration > limit:
            return 'slow: traj {:.2f} s > {:.2f} s'.format(res.duration, limit)
        return None

    def approach_diag(self, v: 'GraspVariant', res) -> dict:
        """Measured state vs the state the approach was checked from, plus the blocking cause."""
        js = self.mc.joints()
        lj = self.rc['arm'].get('lift', {}).get('joint', '')
        out = {'tries': list(getattr(self, 'last_cart_tries', [])),
               'arm_max_err_rad': round(max(abs(js[n] - q) for n, q in v.pre_joints.items()), 4),
               'lift_measured': round(js.get(lj, float('nan')), 4),
               'lift_checked': v.extra.get(lj),
               'approach_s_checked': getattr(v, 'approach_s', None),
               'variant': v.describe()}
        out['blocked_by'] = self.first_contact(v.group, v.grasp_T)
        return out

    def reselect_from_here(self, T_obj: np.ndarray, T_robot: np.ndarray, out: dict,
                           diag: dict) -> 'GraspVariant':
        """
        Select a new variant from the measured state at this base.

        Lift set, arm moved to its pregrasp; the time counts against the pregrasp budget.
        """
        t0, sub = self.sn.now(), {}
        v = self.select_variant(T_obj, T_robot, seed=self.mc.joints())
        if v is None:
            raise PhaseFailure('other', 'approach failed ({}), no variant to re-select'.format(
                diag['reason']))
        self.set_lift(v, sub)
        res = self._joint_plan(v.group, v.pre_joints)
        self._execute(sub, res, 'pregrasp (re-selected)', 'other')
        diag.update(new_variant=v.describe(), reselect_s=round(self.sn.now() - t0, 3), move=sub)
        out['variant'] = v.describe()
        spent = out['phases'].get('pregrasp', {}).get('phase_s', 0.0) + diag['reselect_s']
        if spent > float(self.tc.get('budgets', {}).get('pregrasp', 1e9)):
            raise PhaseFailure('timeout', 'pregrasp + re-selection took {:.2f} s > budget {}'
                               .format(spent, self.tc['budgets']['pregrasp']))
        return v

    def first_contact(self, group: str, target_world: np.ndarray) -> Optional[dict]:
        """Diagnosis: first colliding state on the unchecked straight path, with its contacts."""
        c = self.rc['moveit']['cartesian']
        res = self.mc.cartesian(group, self.tcp, [T_to_pose(self.to_plan(target_world))],
                                max_step=c['max_step'], avoid_collisions=False, min_fraction=0.0)
        if res.trajectory is None:
            return None
        jt = res.trajectory.joint_trajectory
        for k, p in enumerate(jt.points):
            st = self.mc.current_state(dict(zip(jt.joint_names, p.positions)))
            r = self.mc.check_validity('', st)
            if r is not None and not r.valid:
                return {'point': k, 'of': len(jt.points), 'contacts': sorted(
                    {'{}|{}:{:.4f}'.format(x.contact_body_1, x.contact_body_2, x.depth)
                     for x in r.contacts})[:8]}
        return {'point': None, 'of': len(jt.points)}

    def move_to_carry(self, rec: dict, group: str, carry_T: np.ndarray,
                      first: Optional[str] = None, good_s: float = 1e9,
                      hint: Optional[tuple] = None) -> None:
        """
        Move Cartesian to the carry pose; in free space, a joint-space plan when it falls short.

        hint: (group, joint goal, fixed joints) found at variant selection, planned to first.

        first: a group tried first (Cartesian only), e.g. the arm without the slow lift joint.
        """
        m = self.rc['moveit']
        if first and first != group:
            res = self._cart(first, [carry_T], good_s=good_s)
            if res.ok:
                rec.update(fraction=round(res.fraction, 3), group=first)
                self._execute(rec, res, 'retreat to carry', 'lift_error')
                return
        res = self._cart(group, [carry_T], good_s=good_s)
        rec['fraction'] = round(res.fraction, 3)
        if not res.ok:
            rec['blocked_by'] = self.first_contact(group, carry_T)
            sol, extra = None, {}
            lj = self.rc['arm'].get('lift', {}).get('joint')
            cur = self.mc.joints().get(lj, 0.0)
            if hint is not None and abs(hint[2].get(lj, cur) - cur) <= 0.01:
                res = self._joint_plan(hint[0], hint[1], good_s=good_s)
                if res.ok:
                    rec.update(joint_space=True, carry_hint=True)
                    self._execute(rec, res, 'retreat to carry', 'lift_error')
                    return
            # A lower lift would push the held object into the support:
            # try a raised carry pose instead.
            for dz in [0.0] + list(self.tc.get('carry', {}).get('raise_alternatives', [])):
                T = carry_T.copy()
                T[2, 3] += float(dz)
                for gr, gseed, extra in self.ik_configs(float(T[2, 3]), self.mc.joints()):
                    if extra.get(lj, cur) < cur - 0.01:
                        continue
                    sol = self.posture_ik(gr, T, gseed, float(m.get('retry_ik_timeout', 0.2)))
                    if sol is not None:
                        group = gr
                        break
                if sol is not None:
                    if dz:
                        rec['carry_raised'] = float(dz)
                    break
            if sol is None:
                raise PhaseFailure('lift_error', 'carry pose: Cartesian {:.2f} and no IK'.format(
                    res.fraction))
            if extra:
                self.set_lift(GraspVariant(0.0, 0.0, '', np.zeros(3), carry_T, carry_T,
                                           extra=extra), rec)
            goal = {n: sol[n] for n in sol if n in self._group_joints(group)}
            # Retries (validation failures) and the fastest of moveit.joint_tries RRT paths.
            res = self._joint_plan(group, goal, good_s=good_s)
            rec['joint_space'] = True
        self._execute(rec, res, 'retreat to carry', 'lift_error')

    def _cartesian(self, rec: dict, group: str, targets_world: List[np.ndarray], what: str,
                   ftype: str, avoid: bool = True, min_fraction: Optional[float] = None,
                   good_s: float = 1e9) -> None:
        res = self._cart(group, targets_world, avoid=avoid, min_fraction=min_fraction,
                         good_s=good_s)
        rec['fraction'] = round(res.fraction, 3)
        self._execute(rec, res, what, ftype)

    # -- the pick ----------------------------------------------------------------
    # refactor-exempt: phase machine on shared episode state; per-phase methods: a follow-up
    def run_pick(self, poses: dict) -> dict:
        """Run pregrasp..hold; returns a record, raising nothing (failures are recorded)."""
        out = {'phases': {}, 'variant': None, 'failure_type': None, 'note': ''}
        g, m = self.tc['grasp'], self.rc['moveit']
        self.rejects.clear()
        budgets = self.tc.get('budgets', {})
        T_obj0 = poses[self.obj]
        T_robot = self.robot_pose()
        hand = self.hand_links()
        sup = self.supports()
        t_start = self.sn.now()
        phase = None
        v = None
        mon = None
        vm = None
        self.head_tracker = None
        if self.tc.get('head_aim', {}).get('track', False):
            # Gaze: the object until it is lifted, then the target (switch_after phase).
            self.head_tracker = HeadTracker(self, self.object_point)
        if self.tc.get('validity_check', False):
            # validity_group '' checks the whole robot (the idle arm included).
            vm = ValidityMonitor(self.sn, self.mc,
                                 self.tc.get('validity_group',
                                             self.rc['arm']['groups'][0]['name']),
                                 [o['name'] for o in self.tc.get('obstacles', [])],
                                 base_fn=lambda: self.plan_base(self.robot_pose()),
                                 padding=float(self.rc['arm'].get('link_padding', 0.0)),
                                 lock=self.scene_lock,
                                 trace_fn=self._world_base if os.environ.get(
                                     'SCRIPTED_VALIDITY_TRACE') else None)
        try:
            for phase in self.tc.get('phases', PICK_PHASES):
                rec = out['phases'].setdefault(phase, {})
                t0 = self.sn.now()
                if vm is not None:
                    vm.phase = phase
                if phase == 'drive':
                    self.drive_info = None
                    out['base'] = self.drive(T_obj0, rec)
                    out['rejects_drive'] = dict(self.rejects)
                    T_robot = self.robot_pose()
                elif phase == 'pregrasp':
                    h = self.io.grip(1.0, wait=False)
                    v = self.select_variant(T_obj0, T_robot, seed=self.mc.joints())
                    gv = getattr(self, 'goal_variant', None)
                    if v is None and gv is not None:
                        # KDL can miss from the pre-reach seed; reseed from the goal solution.
                        v = self.select_variant(T_obj0, T_robot, seed=gv.pre_joints,
                                                timeout=float(self.rc['moveit'].get(
                                                    'retry_ik_timeout', 0.2)))
                        rec['ik_reseeded'] = v is not None
                    if v is None and gv is not None and self.variant_still_ok(gv, T_obj0):
                        # KDL can miss twice; the goal variant re-checked at the reached base.
                        v = gv
                        rec['goal_variant_reused'] = True
                    rec['ik_feasible'] = getattr(self, 'last_feasible', 0)
                    rec['plan_s'] = round(self.sn.now() - t0, 3)
                    self.io.wait(h[0], self.rc['hand']['controller'], h[1], h[2], converge=False)
                    if v is None:
                        raise PhaseFailure('other', 'no collision-free IK for any grasp variant')
                    self.set_lift(v, rec)
                    if self.lift_off(v) and 'lift_moved_to' not in rec:
                        rec['lift_mismatch'] = round(self.lift_off(v), 4)
                    if ('lift_moved_to' in rec or 'lift_mismatch' in rec) and \
                            not self.variant_still_ok(v, T_obj0):
                        # Checked at the candidate lift; the body stops a few mm off: re-select.
                        rec['recheck_after_lift_move'] = 'failed'
                        v = self.select_variant(T_obj0, T_robot, seed=self.mc.joints())
                        if v is None:
                            raise PhaseFailure('other', 'no variant at the measured lift')
                        self.set_lift(v, rec)
                    elif 'lift_moved_to' in rec or 'lift_mismatch' in rec:
                        rec['recheck_after_lift_move'] = 'ok'
                    out['variant'] = v.describe()
                    for k in range(int(m.get('planning_retries', 1))):
                        res = self._bounded(self.mc.plan_joints(
                            v.group, v.pre_joints, pipeline=m['pipeline'], planner=m['planner'],
                            vel=m['velocity_scaling'], acc=m['acceleration_scaling'],
                            planning_time=m['planning_time'], attempts=m['planning_attempts']))
                        rec['plan_tries'] = k + 1
                        if res.ok:
                            break
                        rec['plan_s'] = round(rec.get('plan_s', 0.0) + res.plan_time, 3)
                    self._execute(rec, res, 'pregrasp', 'other')
                elif phase == 'approach':
                    n_re = int(g.get('approach_reselect', 0))
                    for k in range(n_re + 1):
                        # Selection clears these allowances: set them for every attempt.
                        self.ps.set_allowed([self.obj], hand + sup, True)
                        res = self._cart(v.group, [v.grasp_T], early_stop=False,
                                         good_s=getattr(v, 'approach_s', 1e9) + 0.3)
                        why = self.approach_problem(res)
                        if k == 0 and g.get('test_force_approach_fail', False):
                            why = 'forced by grasp.test_force_approach_fail (test only)'
                        if why is None:
                            break
                        diag = {'reason': why, 'attempt': k,
                                'diag': self.approach_diag(v, res)}
                        rec.setdefault('approach_reselect', []).append(diag)
                        if k == n_re:
                            break
                        v = self.reselect_from_here(T_obj0, T_robot, out, diag)
                        t0 = self.sn.now()      # the re-selection counts against pregrasp
                    rec['fraction'] = round(res.fraction, 3)
                    if why is not None:
                        raise PhaseFailure('other', 'approach planning failed: ' + why)
                    self._execute(rec, res, 'approach', 'other')
                    T = self.sim.get_pose(self.obj)
                    rec['object_tilt_deg'] = round(math.degrees(tilt_of(T)), 2)
                    rec['object_shift'] = round(float(np.linalg.norm(T[:2, 3] - T_obj0[:2, 3])), 4)
                    lim = self.tc['score']
                    if rec['object_tilt_deg'] > lim['max_tilt_before_grasp_deg']:
                        raise PhaseFailure('collision', 'object knocked over during approach')
                    if rec['object_shift'] > lim.get('max_shift_before_grasp', 0.05):
                        raise PhaseFailure('collision', 'object pushed during approach')
                elif phase == 'grasp':
                    self.io.grip(g['grip'], duration=g.get('grip_duration', 0.5))
                    self.sn.sleep(g.get('grip_settle', 0.3))
                    target = self.io.grip_targets(g['grip'])
                    cur = self.mc.joints(list(target))
                    rec['finger_err'] = {k.split('finger_')[-1][:-6]: round(cur[k] - target[k], 3)
                                         for k in target}
                    self.ps.attach(self.obj, self.tcp, hand)
                    mon = SlipMonitor(self)
                    T = self.sim.get_pose(self.obj)
                    rec['object_tilt_deg'] = round(math.degrees(tilt_of(T)), 2)
                    if self.on_grasp:
                        self.on_grasp()
                    rec['exec_s'] = round(self.sn.now() - t0, 3)
                elif phase == 'lift':
                    mon.mark('lift')
                    # Leaving the shelf: the planning margin would make the grasp state invalid.
                    self.apply_padding(False)
                    up = v.grasp_T @ _up(g['lift'], v.grasp_T)
                    self.allow_hand_support(True)
                    try:
                        self._cartesian(rec, v.group, [up], 'lift', 'lift_error')
                    except PhaseFailure:
                        rec['blocked_by'] = self.first_contact(v.group, up)
                        raise
                    finally:
                        self.allow_hand_support(False)
                    rec['object_rise'] = round(float(self.sim.get_pose(self.obj)[2, 3]
                                                     - T_obj0[2, 3]), 4)
                elif phase == 'retreat':
                    T = v.grasp_T @ _up(g['lift'], v.grasp_T)
                    rec['retreat_m'] = round(self.retreat_dist(v, T), 3)
                    if g.get('retreat_by_base', False):
                        rec['retreat_by_base'] = self.retreat_base(rec['retreat_m'])
                    else:
                        back = make_T(T[:3, 3] - _horizontal(v.approach) * rec['retreat_m'],
                                      T[:3, :3])
                        # Straight out of the shelf, then to the carry pose: two checked paths.
                        self._cartesian(rec, v.group, [back], 'retreat', 'lift_error',
                                        good_s=getattr(v, 'retreat_s', 1e9) + 0.3)
                    if 'carry' in self.tc:
                        sub_rec = rec.setdefault('to_carry', {})
                        # Carry pose, then carry.alternatives (offsets in the base frame).
                        offs = [[0.0, 0.0, 0.0]] + list(self.tc['carry'].get('alternatives', []))
                        for k, off in enumerate(offs):
                            xyz = np.array(self.tc['carry']['tcp_in_base']) + np.array(off)
                            carry_T = make_T((self.robot_pose() @ np.array([*xyz, 1.0]))[:3],
                                             T[:3, :3])
                            try:
                                self.move_to_carry(sub_rec, v.group, carry_T,
                                                   first=self.rc['arm']['groups'][0]['name'],
                                                   good_s=getattr(v, 'carry_s', 1e9) + 0.3,
                                                   hint=getattr(v, 'carry_goal', None) if k == 0
                                                   else None)
                                if k:
                                    sub_rec['carry_alt'] = k
                                break
                            except PhaseFailure as e:
                                if k == len(offs) - 1 or 'planning failed' not in e.note:
                                    raise
                elif phase == 'hold':
                    mon.mark('hold')
                    rec.update(self.watch_hold(T_obj0))
                elif phase == 'carry':
                    mon.mark('carry')
                    self.apply_padding(True)
                    out['carry'] = self.carry(rec)
                    self.check_held('carry')
                elif phase == 'release_move':
                    mon.mark('release_move')
                    rv = self.release_move(rec)
                    out['release_variant'] = rv.describe()
                    out['can_held_at_release'] = self.check_held('release_move')
                elif phase == 'release':
                    out['slip'] = mon.stop()
                    out['slip']['from_mark'] = mon.marks
                    self.slip_ref, mon = mon.ref, None
                    if self.on_release:
                        self.on_release()
                    rel = self.tc['release']
                    self.io.grip(1.0, duration=float(rel.get('open_duration', 0.3)))
                    self.ps.remove([self.obj])
                    rec['exec_s'] = round(self.sn.now() - t0, 3)
                elif phase == 'withdraw':
                    tcp = self.tcp_world()
                    arm = self.rc['arm']['groups'][0]['name']
                    limit = float(budgets.get('withdraw', 1e9))
                    # Best effort (object released): fastest of the tries, else half the distance.
                    for k, dz in enumerate((1.0, 0.5)):
                        up = make_T(tcp[:3, 3] + np.array(
                            [0.0, 0.0, dz * self.tc['release']['withdraw']]), tcp[:3, :3])
                        res = self._cart(arm, [up], min_fraction=0.1, good_s=limit - 0.5,
                                         early_stop=False)
                        if res.ok and res.duration <= limit - 0.3:
                            break
                    rec.update(fraction=round(res.fraction, 3), withdraw_m=round(
                        dz * self.tc['release']['withdraw'], 3), tries=self.last_cart_tries)
                    self._execute(rec, res, 'withdraw', 'other')
                elif phase == 'settle':
                    rec.update(self.watch_settle())
                    if self.on_landed:
                        self.on_landed()
                    if not rec['in_target']:
                        detail = {k: rec[k] for k in ('final_xyz', 'at_rest')}
                        raise PhaseFailure('other', 'object not at rest inside the target: '
                                           + str(detail))
                out['stage_reached'] = phase
                if self.head_tracker is not None and phase == self.tc['head_aim'].get(
                        'switch_after', 'lift') and 'release_base' in self.tc:
                    self.head_tracker.look_at(self.target_top_center)
                if phase == 'withdraw' and self.on_withdrawn:
                    self.on_withdrawn()
                rec['phase_s'] = round(self.sn.now() - t0, 3)
                if phase == 'retreat' and mon is not None:
                    self.check_held('lift/retreat')
                if rec['phase_s'] > float(budgets.get(phase, 1e9)):
                    raise PhaseFailure('timeout', '{} took {:.2f} s > budget {}'.format(
                        phase, rec['phase_s'], budgets[phase]))
        except PhaseFailure as e:
            out['failure_type'], out['note'] = e.failure_type, '{}: {}'.format(phase, e.note)
            out['failed_phase'] = phase
            if phase == 'drive' and getattr(self, 'drive_info', None) is not None:
                out['base'] = self.drive_info
            out['phases'].setdefault(phase, {})['phase_s'] = round(self.sn.now() - t0, 3)
        out['pick_s'] = round(self.sn.now() - t_start, 3)
        out['rejects'] = dict(self.rejects)
        if self.head_tracker is not None:
            out['head_track'] = self.head_tracker.stop()
            self.head_tracker = None
        if vm is not None:
            out['validity'] = vm.stop()
            if out['validity']['obstacle_contacts'] and not out['failure_type']:
                out['failure_type'] = 'collision'
                out['note'] = 'robot-obstacle contact in measured states: {}'.format(
                    out['validity']['pairs'])
        if mon is not None:
            out['slip'] = mon.stop()
            out['slip']['from_mark'] = mon.marks
            self.slip_ref = mon.ref
        self.variant = v
        return out

    def plan_drive(self, T_obj: np.ndarray) -> dict:
        """Plan the base goal, variant at the goal and the pre-reach targets (no motion)."""
        t0 = self.sn.now()
        goal, v0, idx, tried = self.search_base(
            T_obj, self.tc['base_approach'], 'object_in_base',
            lambda g, to: self.select_variant(T_obj, g, base=g, timeout=to),
            self.cell_cache(T_obj, 'pick'))
        info = {'goal_index': idx, 'goal_rejects': tried, 'goal_offset': self.last_base}
        plan = {'goal': goal, 'v0': v0, 'tried': tried, 'info': info, 'moves': [],
                'late_moves': []}
        if goal is None:
            plan['plan_s'] = round(self.sn.now() - t0, 3)
            return plan
        info['goal'] = T_to_list(goal)
        if v0 is not None:
            info['variant_at_goal'] = v0.describe()
            extra = float(self.tc['grasp'].get('prereach_extra', 0.1))
            pre = make_T(v0.pregrasp_T[:3, 3] - _horizontal(v0.approach) * extra,
                         v0.pregrasp_T[:3, :3])
            sol = self.mc.compute_ik(v0.group, self.tcp, self.stamped(pre),
                                     seed=dict(v0.pre_joints, **v0.extra),
                                     avoid_collisions=True, timeout_s=0.1,
                                     base=self.plan_base(goal))
            info['prereach'] = 'ik' if sol is not None else 'pregrasp_fallback'
            target = dict(sol or v0.pre_joints, **v0.extra)
            info['prereach_clear'] = self.swing_clear(target)
            ctrls = list(next(g['controllers'] for g in self.rc['arm']['groups']
                              if g['name'] == v0.group))
            lj = self.rc['arm'].get('lift', {}).get('joint')
            if lj in v0.extra and 'body' not in ctrls:
                ctrls.append('body')        # preset lift: the body moves during the drive
            # A low pre-reach sweeps into the shelf while the base turns: arm after the drive.
            late = float(v0.pregrasp_T[2, 3]) < float(
                self.tc['grasp'].get('prereach_after_drive_below_z', -1e9))
            info['prereach_after_drive'] = late
            for c in ctrls:
                if not info['prereach_clear'] and c != 'body':
                    continue                # colliding swing: the planned pregrasp move does it
                tgt = {j: target[j] for j in self.rc['controllers'][c]['joints']}
                (plan['late_moves'] if late and c != 'body' else plan['moves']).append((c, tgt))
        else:
            info['prereach'] = 'none (no IK at goal)'
        plan['plan_s'] = round(self.sn.now() - t0, 3)
        return plan

    def swing_clear(self, target: Dict[str, float], steps: int = 12) -> bool:
        """Return True when the straight joint path from the measured state to target is valid."""
        cur = self.mc.joints()
        for k in range(1, steps + 1):
            a = k / float(steps)
            st = self.mc.current_state({j: cur[j] + a * (target[j] - cur[j])
                                        for j in target if j in cur})
            r = self.mc.check_validity('', st)
            if r is not None and not r.valid:
                return False
        return True

    def preplan_drive(self, T_obj: np.ndarray) -> dict:
        """Plan the drive now (before a recording starts); drive() then only executes it."""
        self._preplan = self.plan_drive(T_obj)
        return self._preplan

    def drive(self, T_obj: np.ndarray, rec: dict) -> dict:
        """Drive to the base goal while the arm moves to a pre-reach pose chosen at the goal."""
        t0 = self.sn.now()
        plan, self._preplan = self._preplan or self.plan_drive(T_obj), None
        goal, v0, tried, info = plan['goal'], plan['v0'], plan['tried'], plan['info']
        info['preplanned_s'] = plan['plan_s']
        self.goal_variant = v0
        if goal is None:
            raise PhaseFailure('other', 'no free base goal with grasp IK: {}'.format(tried))
        handles = [(c, self.io.send(c, tgt)) for c, tgt in plan['moves']]
        late_moves = plan['late_moves']
        rec['plan_s'] = round(self.sn.now() - t0, 3)
        res = self.driver.drive_to(goal)
        info.update(res)
        for c, tgt in late_moves:
            handles.append((c, self.io.send(c, tgt)))
        for c, (h, tgt, dur) in handles:
            self.io.wait(h, c, tgt, dur, converge=False)
        if v0 is not None and v0.extra:
            lift = self.rc['arm']['lift']
            lj = lift['joint']
            info['lift_arrived'] = self.io.wait_converged(
                'body', [v0.extra[lj]], float(lift.get('arrive_tol', 0.01)), 2.0)
            info['lift_target'] = v0.extra[lj]
            info['lift_measured'] = round(self.mc.joints([lj])[lj], 4)
        rec['exec_s'] = round(self.sn.now() - t0 - rec['plan_s'], 3)
        old = self.T_pw.copy()
        self.build_scene()
        d = self.T_pw @ inv(old)
        info['odom_drift_xy'] = round(float(np.linalg.norm(d[:2, 3])), 4)
        info['odom_drift_yaw_deg'] = round(math.degrees(yaw_of(d)), 3)
        info['drive_and_settle_s'] = round(self.sn.now() - t0, 3)
        rec.update({k: info[k] for k in ('err_xy', 'err_yaw_deg', 'drive_s')})
        self.drive_info = info
        if not res['ok']:
            raise PhaseFailure('timeout', 'base did not converge: {}'.format(res))
        return info

    # -- carry and release -------------------------------------------------------
    def target_name(self) -> str:
        return self.tc['release_base']['target']

    def target_box(self) -> tuple:
        """World AABB (lo, hi) of the release target."""
        return self.sim.get_bounds(self.target_name())

    def set_target_local(self) -> None:
        """Record the target's box in its own frame (call while the target is unrotated)."""
        T = self.sim.get_pose(self.target_name())
        lo, hi = self.target_box()
        self.target_local = (lo - T[:3, 3], hi - T[:3, 3])

    def target_frame(self) -> tuple:
        """(world pose, local lo, local hi) of the target; AABB fallback without local box."""
        if self.target_local is None:
            lo, hi = self.target_box()
            return make_T((0.0, 0.0, 0.0)), lo, hi
        return self.sim.get_pose(self.target_name()), *self.target_local

    def target_top_center(self) -> np.ndarray:
        """World point at the centre of the target's opening (top face)."""
        T, lo, hi = self.target_frame()
        return (T @ np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2], 1.0]))[:3]

    def head_angles(self, point_world: np.ndarray,
                    base_world: Optional[np.ndarray] = None) -> Optional[list]:
        """[pan, tilt] that put a world point on the head camera axis (limits clamp later)."""
        h = self.tc.get('head_aim', {})
        lj = self.rc['arm'].get('lift', {}).get('joint')
        lift = round(self.mc.joints([lj])[lj], 3) if lj else 0.0
        if getattr(self, '_head_pan_origin', (None,))[0] != lift:
            # The pan joint origin in the base frame depends on the lift only: one FK per lift.
            fk = self.mc.compute_fk([h.get('pan_link', 'head_pan_link'), self.base_frame])
            if fk is None:
                return None
            T = inv(pose_to_T(fk[self.base_frame])) @ pose_to_T(
                fk[h.get('pan_link', 'head_pan_link')])
            self._head_pan_origin = (lift, T[:3, 3].copy())
        base = self.robot_pose() if base_world is None else base_world
        d = (inv(base) @ np.array([*point_world[:3], 1.0]))[:3] - self._head_pan_origin[1]
        pan = math.atan2(d[1], d[0])
        # In the pan plane: tilt joint at tilt_origin, camera axis cam_height above it.
        tx, tz = h.get('tilt_origin', [0.05, 0.131])
        a, b = math.hypot(d[0], d[1]) - tx, d[2] - tz
        ratio = float(h.get('cam_height', 0.0742)) / max(math.hypot(a, b), 1e-6)
        tilt = (math.atan2(b, a) - math.asin(min(1.0, ratio))) * float(h.get('tilt_sign', 1.0))
        joints = self.rc['controllers']['head']['joints']
        return self.head_free_near([self.mc.clamp(j, v) for j, v in zip(joints, (pan, tilt))])

    def head_free(self, pan: float, tilt: float) -> bool:
        """No contact of a head link with the robot at this head pose (cached on a grid)."""
        # The head rides on the lift, the body below it does not:
        # the result depends on the lift too.
        lj = self.rc['arm'].get('lift', {}).get('joint')
        key = (round(pan, 2), round(tilt, 2), round(self.mc.joints([lj])[lj], 2) if lj else 0.0)
        if key not in self._head_free:
            joints = self.rc['controllers']['head']['joints']
            res = self.mc.check_validity('', self.mc.current_state(dict(zip(joints, key[:2]))))
            self._head_free[key] = res is not None and not any(
                'head' in c.contact_body_1 or 'head' in c.contact_body_2 for c in res.contacts)
        return self._head_free[key]

    def head_free_near(self, tgt: list) -> list:
        """
        Return the nearest contact-free head pose.

        Less tilt or less pan, plus head_aim.margin_steps of margin.
        """
        step = float(self.tc.get('head_aim', {}).get('free_step', 0.05))
        if self.head_free(*tgt) or not self.tc.get('head_aim', {}).get('avoid_contact', True):
            return tgt
        sgn = 1.0 if tgt[0] >= 0 else -1.0
        for k in range(1, 20):
            for c in ([tgt[0], tgt[1] + k * step], [tgt[0] - sgn * k * step, tgt[1]]):
                if self.head_free(*c):
                    # Margin steps on top: the measured head overshoots the command.
                    n = int(self.tc.get('head_aim', {}).get('margin_steps', 2))
                    m = [c[0] - sgn * n * step * (c[0] != tgt[0]),
                         c[1] + n * step * (c[1] != tgt[1])]
                    return m if self.head_free(*m) else c
        return tgt

    def aim_head(self, point_world: np.ndarray, base_world: np.ndarray) -> None:
        """Pan/tilt the head toward a world point as seen from a base pose (no wait)."""
        tgt = self.head_angles(point_world, base_world)
        if tgt is not None:
            self.io.send('head', tgt)

    def object_point(self) -> Optional[np.ndarray]:
        """Return the current object centre in world (gaze target while picking)."""
        T = self.sim.get_pose(self.obj)
        return None if T is None else self.object_center(T)

    def release_base_goal(self) -> tuple:
        """First free base pose (spec offset, then alternatives) with release IK at the target."""
        top = make_T(self.target_top_center())
        return self.search_base(top, self.tc['release_base'], 'target_in_base',
                                lambda g, to: self.release_variant(base=g, timeout=to),
                                self.cell_cache(top, 'release'))

    def refresh_obstacles(self) -> dict:
        """Re-read the plan<->world transform and re-place obstacles (attached object kept)."""
        with self.scene_lock:
            return self._refresh_obstacles()

    def _refresh_obstacles(self) -> dict:
        old = self.T_pw.copy()
        self.update_frames()
        for ob in self.tc.get('obstacles', []):
            name, geo = ob['name'], ob['geometry']
            if geo['type'] == 'world_boxes':
                self.add_world_boxes(name, geo)
            elif geo['type'] == 'mesh':
                local = xyz_rpy_to_T(geo.get('local_pose', [0] * 6))
                self.ps.add_mesh(name, geo['file'], self.to_plan(self.sim.get_pose(name)),
                                 geo.get('scale', 1.0), local)
            elif geo['type'] == 'bounds_box':
                lo, hi = self.sim.get_bounds(name)
                pad = float(geo.get('padding', 0.0))
                self.ps.add_box(name, hi - lo + 2 * pad, self.to_plan(make_T((lo + hi) / 2.0)))
        d = self.T_pw @ inv(old)
        return {'odom_drift_xy': round(float(np.linalg.norm(d[:2, 3])), 4),
                'odom_drift_yaw_deg': round(math.degrees(yaw_of(d)), 3)}

    def carry(self, rec: dict) -> dict:
        """Drive to the release base pose with the object held; head turns to the target."""
        t0 = self.sn.now()
        goal, _, idx, tried = self.release_base_goal()
        if goal is None:
            raise PhaseFailure('other', 'no free release base pose with IK: {}'.format(tried))
        if self.head_tracker is None:
            self.aim_head(self.target_top_center(), goal)
        via, back = None, float(self.tc['release_base'].get('arc_back', 0.0))
        if back > 0.0:
            # Arc away from the shelf: the path peaks arc_back behind the straight line.
            T = self.robot_pose()
            via = (T[:2, 3] + goal[:2, 3]) / 2.0 - 2.0 * back * T[:2, 0]
        res = self.driver.drive_to(goal, self.tc['release_base'].get('drive_tol'), via=via)
        if via is not None:
            res['arc_via'] = [round(float(x), 3) for x in via]
        info = dict(res, goal=T_to_list(goal), goal_index=idx, goal_rejects=tried)
        info.update(self.refresh_obstacles())
        rec.update({k: res[k] for k in ('err_xy', 'err_yaw_deg', 'drive_s')})
        rec['exec_s'] = round(self.sn.now() - t0, 3)
        if not res['ok']:
            raise PhaseFailure('timeout', 'carry drive did not converge: {}'.format(res))
        return info

    def check_held(self, where: str) -> bool:
        """Object still in the hand (centre near the TCP and above the target rim)."""
        T, tcp = self.sim.get_pose(self.obj), self.tcp_world()
        dist = float(np.linalg.norm(self.object_center(T) - tcp[:3, 3]))
        if dist > float(self.tc['score']['max_tcp_dist']):
            raise PhaseFailure('drop', 'object left the hand during {} (tcp dist {:.3f})'.format(
                where, dist))
        return True

    def release_variant(self, base: Optional[np.ndarray] = None,
                        timeout: Optional[float] = None) -> Optional[GraspVariant]:
        """Lowest-cost release variant with collision-free IK (base: hypothetical pose)."""
        rel, m = self.tc['release'], self.rc['moveit']
        T_tgt = make_T(self.target_top_center() + np.array([0.0, 0.0, float(rel['clearance'])]))
        timeout = timeout or float(m.get('ik_timeout', 0.05))
        cur = self.mc.joints()
        pb = None if base is None else self.plan_base(base)
        best = None
        # Preset lift: the current lift first, the candidate list only when it fails.
        cands = self.variants(T_tgt, self.robot_pose() if base is None else base, rel)
        for group, gseed, extra in self.ik_configs(float(cands[0].grasp_T[2, 3]), cur):
            for v in self.variants(T_tgt, self.robot_pose() if base is None else base, rel):
                sol = self.mc.compute_ik(group, self.tcp, self.stamped(v.grasp_T), seed=gseed,
                                         avoid_collisions=True, timeout_s=timeout, base=pb)
                if sol is None or not self.off_limits(sol, group):
                    continue
                names = [n for n in sol if n in self._group_joints(group)]
                v.group, v.pre_joints, v.extra = group, {n: sol[n] for n in names}, dict(extra)
                v.dist = float(np.linalg.norm([sol[n] - cur[n] for n in names]))
                v.cost = self.variant_cost(v, rel)
                if best is None or v.cost < best.cost:
                    best = v
            if best is not None:
                break
        return best

    def release_move(self, rec: dict) -> GraspVariant:
        """Plan the TCP (object attached) to the lowest-cost reachable release pose."""
        t0 = self.sn.now()
        best = self.release_variant()
        rec['ik_s'] = round(self.sn.now() - t0, 3)
        if best is None:
            raise PhaseFailure('other', 'no collision-free IK for any release variant')
        self.set_lift(best, rec)
        # Fastest of the joint_tries RRT paths that fit the budget (as the carry move).
        res = self._joint_plan(best.group, best.pre_joints, good_s=float(
            self.tc.get('budgets', {}).get('release_move', 1e9)) - 1.0)
        self._execute(rec, res, 'release_move', 'other')
        return best

    def watch_settle(self) -> dict:
        """Wait until the object rests (speed below still_speed for still_time) and score it."""
        st = self.tc['settle']
        T_tg, lo, hi = self.target_frame()
        r = float(self.tc['object']['shape']['radius'])
        t0, still_since, T = self.sn.now(), None, None
        while self.sn.now() - t0 < float(st['timeout']):
            T, tw = self.sim.get_pose(self.obj), self.sim.get_twist(self.obj)
            if tw is not None and float(np.linalg.norm(tw[0])) < float(st['still_speed']):
                still_since = still_since if still_since is not None else self.sn.now()
                if self.sn.now() - still_since >= float(st['still_time']):
                    break
            else:
                still_since = None
            self.sn.sleep(0.1)
        c = self.object_center(T)
        cl = (inv(T_tg) @ np.array([*c, 1.0]))[:3]
        inside = bool(np.all(cl[:2] >= lo[:2] + r) and np.all(cl[:2] <= hi[:2] - r)
                      and cl[2] < hi[2])
        held = 0.0 if still_since is None else self.sn.now() - still_since
        at_rest = held >= float(st['still_time'])
        return {'final_xyz': [round(float(v), 4) for v in c], 'at_rest': bool(at_rest),
                'in_target': bool(inside and at_rest), 'settle_s': round(self.sn.now() - t0, 3)}

    def shake(self) -> dict:
        """Oscillate the TCP along a world axis via the arm controller; reports slip."""
        sh = self.rc['arm']['shake']
        tcp = self.tcp_world()
        if tcp is None:
            return {'ok': False, 'note': 'no FK'}
        axis = np.asarray(sh.get('axis', [0.0, 0.0, 1.0]), dtype=float)
        joints = self.rc['controllers'][sh['controller']]['joints']
        cur = self.mc.joints(joints)
        ends = []
        for sign in (1.0, -1.0):
            T = tcp.copy()
            T[:3, 3] += sign * sh['amplitude'] * axis
            sol = self.mc.compute_ik(sh['group'], self.tcp, self.stamped(T), seed=cur,
                                     avoid_collisions=False, timeout_s=0.1)
            if sol is None:
                return {'ok': False, 'note': 'no IK for shake extreme'}
            ends.append([sol[j] for j in joints])
        half = 0.5 / float(sh['frequency'])
        n = int(round(float(sh['duration']) / half))
        pts = [ends[k % 2] for k in range(n)] + [[cur[j] for j in joints]]
        times = [half / 2 + k * half for k in range(n)] + [half / 2 + (n - 1) * half + half / 2]
        mon = SlipMonitor(self, ref=self.slip_ref)
        mon_local = SlipMonitor(self)
        t0 = self.sn.now()
        ok = self.io.move_points(sh['controller'], pts, times)
        self.sn.sleep(0.3)
        out = {'ok': ok, 'exec_s': round(self.sn.now() - t0, 2), 'amplitude': sh['amplitude'],
               'frequency': sh['frequency'], 'axis': axis.tolist(),
               'vs_shake_start': mon_local.stop(), 'vs_grasp': mon.stop()}
        T_obj = self.sim.get_pose(self.obj)
        out['object_z_after'] = round(float(T_obj[2, 3]), 4) if T_obj is not None else None
        return out

    def watch_hold(self, T_obj0: np.ndarray) -> dict:
        """Sample object and TCP for hold_time; reports worst rise and distance."""
        sc = self.tc['score']
        t0 = self.sn.now()
        rises, dists, tilts = [], [], []
        while self.sn.now() - t0 < float(sc['hold_time']):
            T = self.sim.get_pose(self.obj)
            tcp = self.tcp_world()
            if T is not None and tcp is not None:
                rises.append(float(T[2, 3] - T_obj0[2, 3]))
                dists.append(float(np.linalg.norm(self.object_center(T) - tcp[:3, 3])))
                tilts.append(math.degrees(tilt_of(T)))
            self.sn.sleep(0.1)
        return {'samples': len(rises),
                'min_rise': round(min(rises), 4) if rises else None,
                'max_tcp_dist': round(max(dists), 4) if dists else None,
                'max_tilt_deg': round(max(tilts), 2) if tilts else None}

    def recover(self) -> None:
        """After a failure: open, detach, back the TCP out along -approach without checks."""
        self.io.grip(1.0, duration=0.4)
        self.ps.detach(self.obj, self.tcp)
        self.ps.remove([self.obj])
        tcp = self.tcp_world()
        if tcp is None:
            return
        back = make_T(tcp[:3, 3] + np.array([0, 0, 0.02])
                      - _horizontal(tcp[:3, 0]) * self.tc['grasp']['standoff'], tcp[:3, :3])
        for group in (g['name'] for g in self.rc['arm']['groups']):
            c = self.rc['moveit']['cartesian']
            res = self.mc.cartesian(group, self.tcp, [T_to_pose(self.to_plan(back))],
                                    avoid_collisions=False, vel=c['velocity_scaling'],
                                    acc=c['acceleration_scaling'], min_fraction=0.5)
            if res.ok:
                self.mc.execute(res.trajectory)
                return

    def summary_poses(self, poses: dict) -> dict:
        return {k: T_to_list(v) for k, v in poses.items() if v is not None}


def _up(dz: float, T: np.ndarray) -> np.ndarray:
    """Local transform that moves a pose by dz along world z."""
    return make_T(T[:3, :3].T @ np.array([0.0, 0.0, dz]))


def _horizontal(a: np.ndarray) -> np.ndarray:
    h = np.array([a[0], a[1], 0.0])
    return h / (np.linalg.norm(h) or 1.0)


def rclpy_time_zero():
    from rclpy.time import Time
    return Time()


def _duration(s: float):
    from rclpy.duration import Duration
    return Duration(seconds=s)
