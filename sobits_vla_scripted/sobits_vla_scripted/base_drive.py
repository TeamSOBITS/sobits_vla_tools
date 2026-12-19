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

"""Base moves through cmd_vel (holonomic or diff drive), closed loop on ground truth."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Callable, Dict, Optional, Sequence

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from .transforms import angle_diff, inv, pose_to_T, transform_to_T, yaw_of


class ChassisPose:
    """
    World pose of the base frame from simulator ground truth (source chosen by config).

    tf_pair: the simulator publishes link_frame -> chassis_frame on /tf (the chassis
    displacement since spawn or the last teleport); world = ref * static(base->link) * live *
    inv(static(base->chassis)), ref being the world base pose at zero displacement.
    odometry_topic: a nav_msgs/Odometry topic gives world -> child_frame directly; the child
    is mapped to the base frame through /tf_static when it differs.
    entity_state: the simulator's state of the robot entity (entity_fn), polled at rate_hz;
    for simulators without a ground-truth topic (Gazebo). Same frame rules as odometry_topic.
    ref (needed for teleports in both modes) can persist in ref_file across processes.
    teleport_keeps_offset (odometry_topic, entity_state; default true): the simulator's teleport
    moves a frame the driven chassis stays offset from (Isaac: the robot's USD xform); false
    when it sets the base pose itself (MuJoCo's free body), a reset then targets the pose as is.
    """

    def __init__(self, sn, cfg: dict,
                 entity_fn: Optional[Callable[[], Optional[np.ndarray]]] = None) -> None:
        self.sn = sn
        self.source = cfg.get('source', 'tf_pair')
        self.base, self.link = cfg['base_frame'], cfg.get('link_frame', '')
        self.chassis = cfg.get('chassis_frame', '')
        self.child = cfg.get('child_frame', self.base)
        self.ref_file = cfg.get('ref_file', '')
        self.keeps_offset = bool(cfg.get('teleport_keeps_offset', True))
        self._live: Optional[np.ndarray] = None
        self._stamp = 0.0
        self._static: Dict[tuple, np.ndarray] = {}
        self._lock = threading.Lock()
        self.ref: Optional[np.ndarray] = None
        if self.source == 'tf_pair':
            sn.node.create_subscription(TFMessage, '/tf', self._on_tf, 100, callback_group=sn.cb)
        elif self.source == 'odometry_topic':
            sn.node.create_subscription(Odometry, cfg['topic'], self._on_odom, 50,
                                        callback_group=sn.cb)
        elif self.source == 'entity_state':
            if entity_fn is None:
                raise ValueError('chassis_pose.source entity_state needs the scene')
            period = 1.0 / float(cfg.get('rate_hz', 30.0))
            threading.Thread(target=self._poll, args=(entity_fn, period), daemon=True).start()
        else:
            raise ValueError('chassis_pose.source {!r}'.format(self.source))
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sn.node.create_subscription(TFMessage, '/tf_static', self._on_static, latched,
                                    callback_group=sn.cb)

    def _on_tf(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            if t.header.frame_id == self.link and t.child_frame_id == self.chassis:
                with self._lock:
                    self._live = transform_to_T(t.transform)
                    self._stamp = time.monotonic()

    def _poll(self, entity_fn, period: float) -> None:
        while True:
            T = entity_fn()
            if T is not None:
                with self._lock:
                    self._live = T
                    self._stamp = time.monotonic()
            time.sleep(period)

    def _on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self._live = pose_to_T(msg.pose.pose)
            self._stamp = time.monotonic()

    def _on_static(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            self._static[(t.header.frame_id, t.child_frame_id)] = transform_to_T(t.transform)

    def _static_chain(self, a: str, b: str) -> Optional[np.ndarray]:
        """Return static a -> b through at most one intermediate frame (identity when equal)."""
        if a == b:
            return np.eye(4)
        if (a, b) in self._static:
            return self._static[(a, b)]
        for (p, c), T in self._static.items():
            if p == a and (c, b) in self._static:
                return T @ self._static[(c, b)]
        return None

    def ready(self) -> bool:
        if self._live is None or self.ref is None:
            return False
        if self.source == 'tf_pair':
            return ((self.base, self.link) in self._static
                    and (self.link, self.chassis) in self._static)
        return self._static_chain(self.base, self.child) is not None

    def wait_fresh(self, timeout_s: float = 1.0) -> bool:
        """Wait for a ground-truth sample newer than now."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self._stamp > t0:
                return True
            time.sleep(0.005)
        return False

    def _live_copy(self) -> np.ndarray:
        with self._lock:
            return self._live.copy()

    def pose(self) -> np.ndarray:
        """World 4x4 of the base frame."""
        if self.source in ('odometry_topic', 'entity_state'):
            return self._live_copy() @ inv(self._static_chain(self.base, self.child))
        return self.ref @ self.rel()

    def rel(self) -> np.ndarray:
        """Return the base displacement a teleport keeps (since ref, in the ref base frame)."""
        if self.source in ('odometry_topic', 'entity_state'):
            if not self.keeps_offset:  # identity, NaN while the pose is (physics invalid)
                return np.eye(4) if np.all(np.isfinite(self.pose())) else np.full((4, 4), np.nan)
            return inv(self.ref) @ self.pose()
        s_bl = self._static[(self.base, self.link)]
        s_bc = s_bl @ self._static[(self.link, self.chassis)]
        return s_bl @ self._live_copy() @ inv(s_bc)

    def chassis_z(self) -> float:
        """World height of the chassis frame (sag check; base height without a chassis frame)."""
        if self.source in ('odometry_topic', 'entity_state'):
            s = self._static_chain(self.base, self.chassis) if self.chassis else None
            return float((self.pose() @ (s if s is not None else np.eye(4)))[2, 3])
        return float((self.ref @ self._static[(self.base, self.link)] @ self._live_copy())[2, 3])

    def set_ref(self, T: np.ndarray) -> None:
        """Set (and persist, with the sim time) the zero-displacement base pose."""
        self.ref = T
        if self.ref_file:
            with open(self.ref_file, 'w') as f:
                json.dump({'sim_time': self.sn.now(), 'ref': np.asarray(T).tolist()}, f)

    def load_ref(self, default: np.ndarray) -> str:
        """Use the persisted ref when written in this simulator session, else default."""
        try:
            with open(self.ref_file) as f:
                d = json.load(f)
            if float(d['sim_time']) <= self.sn.now():
                self.ref = np.array(d['ref'])
                return 'file'
        except (OSError, ValueError, KeyError, TypeError):
            pass
        self.ref = default
        return 'default'


def wrap_half_pi(a: float) -> float:
    """Wrap an angle to [-pi/2, pi/2): a wheel steered by a and a + pi drives the same line."""
    return (a + math.pi / 2) % math.pi - math.pi / 2


def wheels_straight(angles: Sequence[float], tol: float) -> bool:
    """Return True when every steer angle is within tol of 0 or +-pi."""
    return all(abs((a + math.pi / 2) % math.pi - math.pi / 2) < tol for a in angles)


class BaseDriver:
    """
    Drive to a world pose with (vx, vy, wz) commands in the base frame.

    The profile is trapezoid-like: speed min(vmax, kp * d, sqrt(2 * acc * d)), and the
    command changes by at most acc * dt per cycle. Never teleports.
    """

    def __init__(self, sn, pose_fn: Callable[[], np.ndarray], cfg: dict, moveit) -> None:
        self.sn, self.pose_fn, self.cfg, self.mc = sn, pose_fn, cfg, moveit
        self.pub = sn.node.create_publisher(Twist, cfg['cmd_vel'], 10)
        self._driving = False
        self._heartbeat = None

    def start_idle_heartbeat(self, rate_hz: float = 10.0) -> None:
        """
        Publish zero twist at rate_hz while no move runs.

        Recording: a continuous command stream as teleop gives it; the converter interpolates
        cmd_vel between messages.
        """
        if self._heartbeat is None:
            self._heartbeat = self.sn.node.create_timer(
                1.0 / rate_hz, lambda: None if self._driving else self.publish(0.0, 0.0, 0.0),
                callback_group=self.sn.cb)

    def publish(self, vx: float, vy: float, wz: float) -> None:
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(t)

    def stop(self) -> None:
        for _ in range(3):
            self.publish(0.0, 0.0, 0.0)
            time.sleep(0.03)

    def steer_angles(self) -> list:
        return list(self.mc.joints(self.cfg['steer_joints']).values())

    def straighten(self) -> dict:
        """Creep forward at 1e-4 m/s until the steering settles straight (or timeout)."""
        c = self.cfg['straighten']
        t0 = time.monotonic()
        ok = False
        self._driving = True
        try:
            while time.monotonic() - t0 < float(c['wait_s']):
                self.publish(1e-4, 0.0, 0.0)
                time.sleep(0.05)
                if wheels_straight(self.steer_angles(), float(c['tol_rad'])):
                    ok = True
                    break
            self.stop()
        finally:
            self._driving = False
        return {'ok': ok, 'wall_s': round(time.monotonic() - t0, 2),
                'angles': [round(a, 3) for a in self.steer_angles()]}

    def drive_to(self, goal: np.ndarray, tol: Optional[Sequence[float]] = None,
                 via: Optional[np.ndarray] = None) -> Dict[str, float]:
        """
        Closed-loop move to the world 4x4 goal; tol = (m, deg) overrides the config.

        via = world (x, y): the base follows an arc (quadratic Bezier start -> via -> goal,
        via is the control point) instead of the straight line.

        Far from the goal translation and rotation are combined. Within approach_radius
        the motion is staged: translate (wz = 0), rotate in place, translate again; mixed
        small commands put a swerve base into swivel mode, where it stalls near the goal.
        """
        c = dict(self.cfg)
        if tol is not None:
            c['tol_xy'], c['tol_yaw_deg'] = tol
        dt = 1.0 / float(c['rate'])
        vmax, wmax = float(c['max_lin']), float(c['max_ang'])
        acc, wacc = float(c['lin_acc']), float(c['ang_acc'])
        tol_xy, tol_yaw = float(c['tol_xy']), math.radians(float(c['tol_yaw_deg']))
        radius = float(c.get('approach_radius', 0.0))
        cmd = np.zeros(3)
        t0, held, peak = self.sn.now(), 0, 0.0
        trace, cycle, stage, stages = [], 0, 'coarse', []
        gyaw = yaw_of(goal)
        ok = False
        self._path = None
        if via is not None:
            p0, p2 = self.pose_fn()[:2, 3], goal[:2, 3]
            u = np.linspace(0.0, 1.0, 60)[:, None]
            self._path = (1 - u) ** 2 * p0 + 2 * u * (1 - u) * np.asarray(via[:2]) + u ** 2 * p2
            self._path_i = 0
        self._driving = True
        try:
            return self._drive_loop(goal, c, t0, gyaw, ok, dt, vmax, wmax, acc, wacc, tol_xy,
                                    tol_yaw, radius, cmd, held, peak, trace, cycle, stage,
                                    stages)
        finally:
            self._driving = False

    def _drive_loop(self, goal, c, t0, gyaw, ok, dt, vmax, wmax, acc, wacc, tol_xy, tol_yaw,
                    radius, cmd, held, peak, trace, cycle, stage, stages) -> Dict[str, float]:
        """Run the closed loop of drive_to (split out: the idle heartbeat pauses around it)."""
        while self.sn.now() - t0 < float(c['timeout']):
            T = self.pose_fn()
            yaw = yaw_of(T)
            dw = goal[:2, 3] - T[:2, 3]
            ex = math.cos(yaw) * dw[0] + math.sin(yaw) * dw[1]
            ey = -math.sin(yaw) * dw[0] + math.cos(yaw) * dw[1]
            eyaw = angle_diff(gyaw, yaw)
            d = math.hypot(ex, ey)
            ux, uy, d_path = (ex / d, ey / d, d) if d > 1e-9 else (0.0, 0.0, d)
            if self._path is not None and d > max(radius, 0.05):
                # Arc: steer at a point 0.15 m ahead on the path; speed from the length left.
                pts = self._path
                i = self._path_i + int(np.argmin(np.linalg.norm(
                    pts[self._path_i:] - T[:2, 3], axis=1)))
                self._path_i = i
                seg = np.linalg.norm(np.diff(pts[i:], axis=0), axis=1)
                ahead = np.concatenate([[0.0], np.cumsum(seg)])
                j = i + int(np.searchsorted(ahead, 0.15))
                if j < len(pts) - 1:
                    cw = pts[j] - T[:2, 3]
                    n = float(np.linalg.norm(cw))
                    if n > 1e-6:
                        ux = (math.cos(yaw) * cw[0] + math.sin(yaw) * cw[1]) / n
                        uy = (-math.sin(yaw) * cw[0] + math.cos(yaw) * cw[1]) / n
                        d_path = max(d, float(ahead[-1]))
            new = self._stage(stage, d, abs(eyaw), radius, tol_xy, tol_yaw)
            if new != stage:
                stage, cmd = new, np.zeros(3)
                stages.append([round(self.sn.now() - t0, 2), stage])
            if d < tol_xy and abs(eyaw) < tol_yaw:
                held += 1
                want = np.zeros(3)
                if held >= int(c['hold_cycles']):
                    ok = True
                    break
            else:
                held = 0
                # Staged moves need speeds above the wheel drives' low-speed deadband.
                staged = stage != 'coarse'
                min_lin = float(c['final_min_lin' if staged else 'min_lin'])
                min_ang = float(c['final_min_ang' if staged else 'min_ang'])
                sp = min(vmax, float(c['kp_lin']) * d_path, math.sqrt(2.0 * acc * d_path))
                sp = max(sp, min_lin) if d >= tol_xy else 0.0
                w = min(wmax, float(c['kp_ang']) * abs(eyaw), math.sqrt(2.0 * wacc * abs(eyaw)))
                w = math.copysign(max(w, min_ang) if abs(eyaw) >= tol_yaw else 0.0, eyaw)
                if stage == 'rotate':
                    sp = 0.0
                elif stage in ('translate', 'final'):
                    w = 0.0
                want = np.array([ux * sp, uy * sp, w])
                if float(c.get('steer_lead', 0.0)) > 0.0 and sp > 0.0:
                    want[:2] = self.steer_limited(want[:2], sp)
            dv = want[:2] - cmd[:2]
            n = np.linalg.norm(dv)
            if n > acc * dt:
                dv *= acc * dt / n
            cmd[:2] += dv
            cmd[2] += float(np.clip(want[2] - cmd[2], -wacc * dt, wacc * dt))
            peak = max(peak, float(np.linalg.norm(cmd[:2])))
            self.publish(*cmd)
            cycle += 1
            if cycle % 5 == 0:
                trace.append([round(self.sn.now() - t0, 2), stage[0], round(ex, 4), round(ey, 4),
                              round(math.degrees(eyaw), 2), *[round(float(v), 3) for v in cmd],
                              *[round(a, 2) for a in self.steer_angles()],
                              *[round(a, 2) for a in self.drive_positions()]])
                trace = trace[-30:]
            self.sn.sleep(dt)
        self.stop()
        t_drive = self.sn.now() - t0
        self.sn.sleep(float(c.get('settle_s', 0.2)))
        out = {'ok': ok, 'drive_s': round(t_drive, 3), 'peak_lin': round(peak, 3),
               'stages': stages}
        if not ok:
            out['trace_t_stage_ex_ey_eyaw_cmd_steer_drivepos'] = trace
        return self.error(goal, out)

    @staticmethod
    def _stage(stage: str, d: float, eyaw: float, radius: float, tol_xy: float,
               tol_yaw: float) -> str:
        """Next approach stage (coarse -> translate -> rotate -> final; back to coarse if far)."""
        if radius <= 0.0:
            return 'coarse'
        if d > 2.0 * radius:
            return 'coarse'
        if stage == 'coarse':
            return 'translate' if d < radius else stage
        if stage == 'translate' and d < tol_xy:
            return 'rotate' if eyaw >= tol_yaw else stage
        if stage == 'rotate' and eyaw < tol_yaw:
            return 'final'
        # In final with the position held nothing is commanded: any yaw error must rotate.
        if stage == 'final' and eyaw >= tol_yaw and d < tol_xy:
            return 'rotate'
        return stage

    def drive_positions(self) -> list:
        return list(self.mc.joints(self.cfg.get('drive_joints', [])).values())

    def steer_limited(self, v: np.ndarray, sp: float) -> np.ndarray:
        """
        Keep the commanded direction within steer_lead of the measured wheel angle.

        For floors where wheels only steer while rolling (the swerve gate cuts the drives
        while steering error is large); keeps a minimum rolling speed while turning.
        """
        lead = float(self.cfg['steer_lead'])
        phi = math.atan2(v[1], v[0])
        angles = [wrap_half_pi(a) for a in self.steer_angles()]
        wm = sum(angles) / len(angles)
        dw = wrap_half_pi(wrap_half_pi(phi) - wm)
        wc = wm + max(-lead, min(lead, dw))
        phc = min((wc, wc + math.pi, wc - math.pi), key=lambda a: abs(angle_diff(a, phi)))
        spc = max(sp * math.cos(angle_diff(phc, phi)), float(self.cfg.get('min_roll', 0.0)))
        return np.array([spc * math.cos(phc), spc * math.sin(phc)])

    def error(self, goal: np.ndarray, out: Optional[dict] = None) -> dict:
        out = dict(out or {})
        T = self.pose_fn()
        out['err_xy'] = round(float(np.linalg.norm(T[:2, 3] - goal[:2, 3])), 4)
        out['err_yaw_deg'] = round(math.degrees(angle_diff(yaw_of(goal), yaw_of(T))), 2)
        return out


def diff_heading(dx: float, dy: float, yaw: float, reverse_max: float,
                 reverse_angle: float = math.pi / 2) -> tuple:
    """
    (heading to hold, direction +1/-1) to drive a diff-drive base along (dx, dy) in world.

    Backing up is chosen when the point is closer than reverse_max and more than reverse_angle
    off the heading: no U-turn in front of the shelf, but no reversing to a point at the side.
    """
    bearing = math.atan2(dy, dx)
    if math.hypot(dx, dy) <= reverse_max and abs(angle_diff(bearing, yaw)) > reverse_angle:
        return bearing + math.pi, -1.0
    return bearing, 1.0


class DiffDriveDriver(BaseDriver):
    """
    Drive a differential base (vx, wz only): face the point, drive straight, turn to the yaw.

    A via point (the holonomic arc's control point) becomes one intermediate waypoint at the
    arc's midpoint. A goal farther than approach_line + 0.1 m is entered along its heading: the
    base turns approach_line behind it, not next to the obstacle it stops at. A base that does not
    move for stall_s while commanded ends the move (pushing on stalled made PhysX blow up).
    base: kind diff_drive, reverse_max, reverse_angle_deg, face_tol_deg, via_tol, approach_line,
    stall_s.
    """

    def straighten(self) -> dict:
        return {'ok': True, 'wall_s': 0.0, 'angles': []}

    def steer_angles(self) -> list:
        return []

    def drive_to(self, goal: np.ndarray, tol: Optional[Sequence[float]] = None,
                 via: Optional[np.ndarray] = None) -> Dict[str, float]:
        c = dict(self.cfg)
        if tol is not None:
            c['tol_xy'], c['tol_yaw_deg'] = tol
        t0 = self.sn.now()
        legs, out = [], {'ok': True, 'stages': [], 'peak_lin': 0.0}
        if via is not None:
            p0, p2 = self.pose_fn()[:2, 3], goal[:2, 3]
            mid = 0.25 * p0 + 0.5 * np.asarray(via[:2]) + 0.25 * p2
            legs.append((mid, None, float(c.get('via_tol', 0.05))))
        line = float(c.get('approach_line', 0.0))
        start = legs[-1][0] if legs else self.pose_fn()[:2, 3]
        if line > 0.0 and np.linalg.norm(goal[:2, 3] - start) > line + 0.1:
            pre = (goal @ np.array([-line, 0.0, 0.0, 1.0]))[:2]
            legs.append((pre, yaw_of(goal), float(c.get('via_tol', 0.05))))
        legs.append((goal[:2, 3], yaw_of(goal), float(c['tol_xy'])))
        self._driving = True
        try:
            for xy, gyaw, tol_xy in legs:
                res = self._leg(c, np.asarray(xy, dtype=float), gyaw, tol_xy, t0)
                out['stages'] += res['stages']
                out['peak_lin'] = max(out['peak_lin'], res['peak'])
                if not res['ok']:
                    out['ok'] = False
                    out['trace_t_stage_ex_ey_eyaw_cmd'] = res['trace']
                    if res.get('stalled'):
                        out['stalled'] = res['stalled']
                    break
        finally:
            self._driving = False
        self.stop()
        out['drive_s'] = round(self.sn.now() - t0, 3)
        self.sn.sleep(float(c.get('settle_s', 0.2)))
        return self.error(goal, out)

    def _leg(self, c: dict, xy: np.ndarray, gyaw: Optional[float], tol_xy: float,
             t0: float) -> dict:
        """One closed-loop leg; gyaw None: position only (waypoint)."""
        dt = 1.0 / float(c['rate'])
        vmax, wmax = float(c['max_lin']), float(c['max_ang'])
        acc, wacc = float(c['lin_acc']), float(c['ang_acc'])
        tol_yaw = math.radians(float(c['tol_yaw_deg']))
        face_tol = math.radians(float(c.get('face_tol_deg', 3.0)))
        rev = float(c.get('reverse_max', 0.8))
        rev_ang = math.radians(float(c.get('reverse_angle_deg', 90.0)))
        stage, held, cycle, peak = 'face', 0, 0, 0.0
        heading, sgn = 0.0, 1.0
        v = w = 0.0
        stages, trace = [], []
        stall_s, hist = float(c.get('stall_s', 2.0)), []
        while self.sn.now() - t0 < float(c['timeout']):
            T = self.pose_fn()
            yaw = yaw_of(T)
            now = self.sn.now()
            hist = [h for h in hist if now - h[0] <= stall_s] + [(now, T[0, 3], T[1, 3], yaw,
                                                                 abs(v) > 0.05 or abs(w) > 0.2)]
            if now - hist[0][0] >= 0.9 * stall_s and all(h[4] for h in hist) and math.hypot(
                    T[0, 3] - hist[0][1], T[1, 3] - hist[0][2]) < 0.005 and abs(
                    angle_diff(yaw, hist[0][3])) < math.radians(1.0):
                self.stop()
                return {'ok': False, 'stages': stages, 'peak': peak, 'trace': trace,
                        'stalled': [round(now - t0, 2), stage]}
            dw = xy - T[:2, 3]
            d = float(np.hypot(*dw))
            eyaw = angle_diff(gyaw, yaw) if gyaw is not None else 0.0
            # Turning in place shifts the base a little: once at the point, 2x tol_xy holds.
            band = 2.0 * tol_xy if stage == 'rotate' else tol_xy
            if d < band and abs(eyaw) < tol_yaw:
                held += 1
                v_want = w_want = 0.0
                if held >= int(c['hold_cycles']):
                    return {'ok': True, 'stages': stages, 'peak': peak, 'trace': trace}
            else:
                held = 0
                if d < band:
                    stage = 'rotate'
                elif stage == 'rotate':
                    stage = 'face'
                if stage == 'face':
                    heading, sgn = diff_heading(dw[0], dw[1], yaw, rev, rev_ang)
                    if abs(angle_diff(heading, yaw)) < face_tol:
                        stage = 'drive'
                if stages == [] or stages[-1][1] != stage:
                    stages.append([round(self.sn.now() - t0, 2), stage])
                if stage == 'face':
                    e = angle_diff(heading, yaw)
                    v_want, w_want = 0.0, self._turn(c, e, wmax, wacc)
                elif stage == 'drive':
                    along = sgn * (math.cos(yaw) * dw[0] + math.sin(yaw) * dw[1])
                    if along <= 0.5 * tol_xy:      # passed or reached the point on this line
                        stage, v_want, w_want = 'face', 0.0, 0.0
                    else:
                        sp = min(vmax, float(c['kp_lin']) * along, math.sqrt(2.0 * acc * along))
                        v_want = sgn * max(sp, float(c['final_min_lin']))
                        # Steer onto the bearing while far; hold the heading near the point.
                        if d > float(c.get('approach_radius', 0.10)):
                            heading, _ = diff_heading(dw[0], dw[1], yaw, rev if sgn < 0 else 0.0)
                            w_want = float(np.clip(float(c['kp_ang']) * angle_diff(heading, yaw),
                                                   -wmax, wmax))
                        else:
                            w_want = 0.0
                else:   # rotate to the goal yaw in place
                    v_want, w_want = 0.0, self._turn(c, eyaw, wmax, wacc)
            v += float(np.clip(v_want - v, -acc * dt, acc * dt))
            w += float(np.clip(w_want - w, -wacc * dt, wacc * dt))
            peak = max(peak, abs(v))
            self.publish(v, 0.0, w)
            cycle += 1
            if cycle % 5 == 0:
                trace = (trace + [[round(self.sn.now() - t0, 2), stage[0], round(float(dw[0]), 4),
                                   round(float(dw[1]), 4), round(math.degrees(eyaw), 2),
                                   round(v, 3), round(w, 3)]])[-30:]
            self.sn.sleep(dt)
        return {'ok': False, 'stages': stages, 'peak': peak, 'trace': trace}

    @staticmethod
    def _turn(c: dict, e: float, wmax: float, wacc: float) -> float:
        """Turn rate for a heading error: trapezoid-like, at least final_min_ang."""
        if abs(e) < 1e-4:
            return 0.0
        w = min(wmax, float(c['kp_ang']) * abs(e), math.sqrt(2.0 * wacc * abs(e)))
        return math.copysign(max(w, float(c['final_min_ang'])), e)


def make_driver(sn, pose_fn: Callable[[], np.ndarray], cfg: dict, moveit) -> BaseDriver:
    """Return the BaseDriver for base.kind: holonomic (default, swerve) or diff_drive."""
    kind = cfg.get('kind', 'holonomic')
    if kind == 'diff_drive':
        return DiffDriveDriver(sn, pose_fn, cfg, moveit)
    if kind != 'holonomic':
        raise ValueError('unknown base.kind {!r}'.format(kind))
    return BaseDriver(sn, pose_fn, cfg, moveit)
