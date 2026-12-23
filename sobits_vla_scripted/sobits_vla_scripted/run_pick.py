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

# refactor-exempt: file over 600 lines, runner setup, reset and episode loop; split is a follow-up

"""
run_pick: N scripted pick episodes (stage S1: fixed poses, no base motion, no place).

Each episode: reset (hand, posture, robot and object poses), rebuild the planning
scene from ground truth, run the pick phases, score, append one JSON line.
"""

from __future__ import annotations

import argparse
import datetime
import glob
import json
import math
import os
import shutil
import signal
import sys
import threading
import time
import traceback
from typing import Optional
import zlib

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
import yaml

from .base_drive import ChassisPose, make_driver
from .moveit_client import MoveItClient, NonFiniteState
from .pick_place_task import PickPlaceTask
from .robot_io import RobotIO
from .ros_util import SpinningNode
from .scene import make_scene
from .transforms import (angle_diff, inv, make_T, rpy_to_mat, T_to_list, tilt_of, xyz_rpy_to_T,
                         yaw_of)


class Logger:
    """Timestamped lines to stdout and a file."""

    def __init__(self, path: str) -> None:
        self._f = open(path, 'a')

    def __call__(self, msg: str) -> None:
        line = '[{}] {}'.format(datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3], msg)
        print(line, flush=True)
        self._f.write(line + '\n')
        self._f.flush()


class Tracer:
    """Samples the object pose at a fixed sim-time rate in a thread (debug aid)."""

    def __init__(self, sn, sim, name: str, period: float = 0.1) -> None:
        self.sn, self.sim, self.name, self.period = sn, sim, name, period
        self.samples, self._stop = [], threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        t0 = self.sn.now()
        while not self._stop.is_set():
            T = self.sim.get_pose(self.name)
            if T is not None:
                self.samples.append([round(self.sn.now() - t0, 2)]
                                    + [round(float(v), 3) for v in T[:3, 3]])
            self.sn.sleep(self.period)

    def stop(self) -> list:
        self._stop.set()
        self._t.join(2.0)
        return self.samples


class CameraGrabber:
    """Keeps the latest frame per camera; snapshot() freezes copies."""

    def __init__(self, sn, topics: dict) -> None:
        self._latest, self._lock = {}, threading.Lock()
        self.frozen = {}
        for key, topic in topics.items():
            sn.node.create_subscription(Image, topic, lambda m, k=key: self._on(k, m),
                                        qos_profile_sensor_data, callback_group=sn.cb)

    def _on(self, key, msg) -> None:
        with self._lock:
            self._latest[key] = msg

    def snapshot(self, tag: str = 'grasp') -> None:
        with self._lock:
            self.frozen.update({'{}_{}'.format(tag, k): m for k, m in self._latest.items()})

    @staticmethod
    def to_bgr(msg) -> np.ndarray:
        ch = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)
        img = img[:, :msg.width, :3]
        return img[:, :, ::-1] if msg.encoding.startswith('rgb') else img

    def save(self, prefix: str) -> list:
        import cv2
        out = []
        for key, msg in self.frozen.items():
            path = '{}_{}.png'.format(prefix, key)
            cv2.imwrite(path, self.to_bgr(msg))
            out.append(path)
        return out

    def latest(self) -> dict:
        with self._lock:
            return dict(self._latest)


class FrameRecorder:
    """Writes the latest camera frames at a fixed sim-time rate (video preview)."""

    def __init__(self, sn, cams: CameraGrabber, out_dir: str, fps: float = 10.0) -> None:
        self.sn, self.cams, self.out_dir, self.period = sn, cams, out_dir, 1.0 / fps
        os.makedirs(out_dir, exist_ok=True)
        self.count, self._stop = 0, threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        import cv2
        while not self._stop.is_set():
            for key, msg in self.cams.latest().items():
                cv2.imwrite(os.path.join(self.out_dir, '{}_{:05d}.jpg'.format(key, self.count)),
                            CameraGrabber.to_bgr(msg))
            self.count += 1
            self.sn.sleep(self.period)

    def stop(self) -> int:
        self._stop.set()
        self._t.join(3.0)
        return self.count


def _overlay(base: dict, over: dict) -> dict:
    """Merge `over` into `base` key by key; a map with `_replace: true` replaces the base map."""
    for k, v in over.items():
        if isinstance(v, dict) and v.get('_replace'):
            base[k] = {x: y for x, y in v.items() if x != '_replace'}
        elif isinstance(v, dict) and isinstance(base.get(k), dict):
            _overlay(base[k], v)
        else:
            base[k] = v
    return base


def load_yaml(path: str) -> dict:
    """One YAML file, or a comma-separated list: later files overlay the first one."""
    out: dict = {}
    for p in path.split(','):
        with open(p) as f:
            _overlay(out, yaml.safe_load(f) or {})
    return out


def start_posture(robot_cfg: dict, task_cfg: dict) -> dict:
    """Per-controller start posture: the robot-config block the task names, then task overrides."""
    block = robot_cfg[task_cfg.get('start_posture_block', 'start_posture')]
    return dict(block, **(task_cfg.get('start_posture') or {}))


def posture_errors(mc, robot_cfg: dict, targets: dict) -> dict:
    """Max |measured - target| per controller."""
    out = {}
    for c, vals in targets.items():
        js = robot_cfg['controllers'][c]['joints']
        cur = mc.joints(js)
        out[c] = round(max(abs(cur[j] - float(v)) for j, v in zip(js, vals)), 4)
    return out


def recording_config(robot_cfg: dict, task_cfg: dict) -> dict:
    """
    Return the recording block: the robot config's recording, then the task's.

    Defaults: collection node <ns>/vla_rosbag_collection; mirrored controllers = the
    controllers of the head, the arm groups and the hand (names from their action paths).
    """
    rec = _overlay(_overlay({}, robot_cfg.get('recording') or {}), task_cfg.get('recording') or {})
    ns = robot_cfg['moveit']['namespace'].rstrip('/')
    rec.setdefault('collection_node', ns + '/vla_rosbag_collection')
    if 'mirror_controllers' not in rec:
        ctrls = robot_cfg['controllers']
        used = (['head'] if 'head' in ctrls else []) + [
            c for g in robot_cfg['arm']['groups'] for c in g['controllers']] + [
            robot_cfg['hand']['controller']]
        rec['mirror_controllers'] = list(dict.fromkeys(
            ctrls[c]['action'].rstrip('/').split('/')[-2] for c in used))
    return rec


def entities(robot_cfg: dict, task_cfg: dict) -> dict:
    """Return the task entities, each overlaid by the robot config's simulator paths."""
    ents = {task_cfg['object']['name']: dict(task_cfg['object']['entity'])}
    for ob in task_cfg.get('obstacles', []):
        if 'entity' in ob:
            ents[ob['name']] = dict(ob['entity'])
    for name, ent in task_cfg.get('clutter', {}).get('pool', {}).items():
        ents.setdefault(name, dict(ent))
    for name, ent in robot_cfg['sim']['entities'].items():
        ents[name] = {**ents.get(name, {}), **ent}
    return ents


class Runner:
    def __init__(self, args) -> None:
        self.args = args
        self.rc, self.tc = load_yaml(args.robot_config), load_yaml(args.task_config)
        # extra_obstacles: appended by an overlay (a list in an overlay replaces the base list).
        self.tc['obstacles'] = list(self.tc.get('obstacles', [])) + list(
            self.tc.pop('extra_obstacles', []))
        self.base_obstacles = list(self.tc.get('obstacles', []))
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        os.makedirs(os.path.join(args.out_dir, 'logs'), exist_ok=True)
        os.makedirs(os.path.join(args.out_dir, 'plots'), exist_ok=True)
        base = os.path.join(args.out_dir, 'logs', '{}_{}'.format(args.tag, stamp))
        self.log = Logger(base + '.log')
        self.jsonl = base + '_episodes.jsonl'
        self.plot_prefix = os.path.join(args.out_dir, 'plots', '{}_{}'.format(args.tag, stamp))
        self.sn = SpinningNode('scripted_pick')
        self.mc = MoveItClient(self.sn, self.rc['moveit'])
        self.io = RobotIO(self.sn, self.rc, self.mc)
        sim_cfg = dict(self.rc['sim'], entities=entities(self.rc, self.tc))
        self.sim = make_scene(self.sn, sim_cfg)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self.sn.node, spin_thread=False)
        self.driver, self.chassis = None, None
        if 'base' in self.rc:
            cp = self.rc['base']['chassis_pose']
            self.chassis = ChassisPose(self.sn, cp, lambda: self.sim.get_pose(
                cp.get('entity', self.rc['sim']['robot_entity'])))
            self.driver = make_driver(self.sn, self.chassis.pose, self.rc['base'], self.mc)
        self.task = PickPlaceTask(self.sn, self.mc, self.io, self.sim, self.tf, self.rc, self.tc,
                                  self.driver)
        self.cams = CameraGrabber(self.sn, self.rc.get('cameras', {}))
        self.task.on_grasp = self.cams.snapshot
        self.task.on_release = lambda: self.cams.snapshot('release')
        self.task.on_landed = lambda: self.cams.snapshot('landed')
        self.saved_frames = []
        self.shakes_done = 0
        self.recorder = self.mirror = None
        if args.record:
            from .recorder import CommandMirror, RecorderClient
            rec_cfg = recording_config(self.rc, self.tc)
            self.recorder = RecorderClient(self.sn, rec_cfg['collection_node'])
            self.mirror = CommandMirror(
                self.sn, self.rc['moveit']['namespace'], rec_cfg['mirror_controllers'],
                rec_cfg.get('mirror_prefix', 'scripted_cmd'),
                float(rec_cfg.get('mirror_rate_hz', 30.0)))
            self.bag_root = args.bag_dir or args.out_dir
            self.sidecar = os.path.join(self.bag_root, 'scripted_episodes.jsonl')
            self.progress = os.path.join(self.bag_root, 'progress.log')
            self._recording_active = False
            if self.driver is not None:
                self.driver.start_idle_heartbeat(float(rec_cfg.get('cmd_vel_heartbeat_hz', 10.0)))

    # -- randomization ---------------------------------------------------------
    def sample(self, ep: int) -> dict:
        """
        Episode sample from the spec's randomize block (rng seeded by run seed and episode).

        object: xy_offset ranges around the nominal pose or an xy region, levels (support
        top z), yaw range. target: xy_offset and yaw_deg ranges around its start pose,
        rejected while its footprint (+margin) overlaps a keep-out box.
        """
        rz = self.tc.get('randomize', {})
        key = [self.args.seed, ep]
        if rz.get('seed_by_object'):
            # Own layouts per object: same seed and episode no longer repeat across objects.
            key.append(zlib.crc32(self.tc['object']['name'].encode()))
        rng = np.random.default_rng(key)
        out = {'episode_seed': [self.args.seed, ep]}
        nom = list(self.tc['object']['pose'])
        o = rz.get('object', {})
        x, y, z = nom[0], nom[1], nom[2]
        if 'cells_file' in o:
            # Reachable cells (support level and xy box) from a reachability probe.
            cells = self.reach_cells(o['cells_file'])
            for _ in range(200):
                c = cells[int(rng.integers(len(cells)))]
                x, y = rng.uniform(*c['x']), rng.uniform(*c['y'])
                if self.object_clear((x, y)):
                    break
            z = float(c['level']) + float(o.get('drop', 0.003))
            out['cell'] = c
        elif 'region_xy' in o:
            (x0, x1), (y0, y1) = o['region_xy']
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        elif 'xy_offset' in o:
            (x0, x1), (y0, y1) = o['xy_offset']
            x, y = x + rng.uniform(x0, x1), y + rng.uniform(y0, y1)
        if o.get('levels') and 'cells_file' not in o:
            z = float(rng.choice(o['levels'])) + float(o.get('drop', 0.003))
        yaw = rng.uniform(*o['yaw']) if 'yaw' in o else nom[5]
        out['object'] = [round(float(v), 4) for v in (x, y, z, yaw)]
        if self.args.object_pose:
            # Replay a pose; the other draws (target, robot start) stay as sampled.
            out['object'] = [round(float(v), 4) for v in self.args.object_pose]
            out['object_pose_override'] = True
        t = rz.get('target')
        if t:
            T0 = self.target_start
            for k in range(int(t.get('max_tries', 100))):
                dx, dy = rng.uniform(*t['xy_offset'][0]), rng.uniform(*t['xy_offset'][1])
                dyaw = math.radians(rng.uniform(*t.get('yaw_deg', [0.0, 0.0])))
                T = make_T((T0[0, 3] + dx, T0[1, 3] + dy, T0[2, 3]),
                           rpy_to_mat(0.0, 0.0, yaw_of(T0) + dyaw))
                if self.target_clear(T, float(t.get('margin', 0.03))):
                    out['target'] = [round(float(v), 4) for v in (*T[:3, 3], yaw_of(T))]
                    out['target_tries'] = k + 1
                    break
            else:
                out['target'] = None
        r = rz.get('robot_start')
        if r:
            x0, y0, yaw0 = self.tc['robot_start']['xy_yaw']
            out['robot_candidates'] = [
                [round(float(x0 + rng.uniform(*r['xy_offset'][0])), 4),
                 round(float(y0 + rng.uniform(*r['xy_offset'][1])), 4),
                 round(float(yaw0 + math.radians(rng.uniform(*r['yaw_deg']))), 4)]
                for _ in range(int(r.get('candidates', 20)))]
        cl = self.tc.get('clutter')
        if cl:
            out['clutter'] = self.sample_clutter(rng, cl, out['object'])
        return out

    def sample_clutter(self, rng, cl: dict, obj: list) -> dict:
        """Distractors {name: [x, y, z, yaw]} in the object's cells, centres min_dist apart."""
        pool = [n for n in cl['pool'] if n != self.tc['object']['name']]
        lo, hi = cl.get('count', [2, 3])
        names = [pool[i] for i in rng.permutation(len(pool))[:int(rng.integers(lo, hi + 1))]]
        cells = self.reach_cells(self.tc['randomize']['object']['cells_file'])
        taken, out = [np.array(obj[:2])], {}
        for n in names:
            for _ in range(200):
                c = cells[int(rng.integers(len(cells)))]
                xy = np.array([rng.uniform(*c['x']), rng.uniform(*c['y'])])
                gap = float(cl.get('min_dist', 0.15))
                if self.object_clear(xy) and all(np.linalg.norm(xy - t) >= gap for t in taken):
                    taken.append(xy)
                    out[n] = [round(float(v), 4) for v in (
                        xy[0], xy[1], float(c['level']) + float(cl.get('drop', 0.003)),
                        rng.uniform(-math.pi, math.pi))]
                    break
        return out

    def place_clutter(self, chosen: dict) -> dict:
        """Park the unused pool, place the distractors and list them as obstacles."""
        cl = self.tc['clutter']
        ok = True
        for n in cl['pool']:
            if n != self.tc['object']['name'] and n not in chosen:
                ok = self.sim.park(n) and ok
        for n, (x, y, z, yaw) in chosen.items():
            ok = self.sim.set_pose(n, make_T((x, y, z), rpy_to_mat(0.0, 0.0, yaw))) and ok
        self.sn.sleep(float(cl.get('settle_time', 1.0)))
        self.tc['obstacles'] = self.base_obstacles + [
            {'name': n, 'shift_tol': float(cl.get('shift_tol', 0.01)),
             'geometry': {'type': 'bounds_box', 'padding': float(cl.get('padding', 0.005))}}
            for n in chosen]
        return {'clutter_set': bool(ok), 'clutter': sorted(chosen)}

    def reach_cells(self, name: str) -> list:
        """Reachable cells from a YAML file (absolute, or relative to the task config's dir)."""
        path = name if os.path.isabs(name) else os.path.join(
            os.path.dirname(self.args.task_config.split(',')[0]), name)
        return load_yaml(path)['cells']

    def object_clear(self, xy) -> bool:
        """Object centre outside every keep-out box (randomize.object.keep_out, with margin)."""
        return not any(lo[0] < xy[0] < hi[0] and lo[1] < xy[1] < hi[1]
                       for lo, hi in getattr(self, 'object_keep_out', []))

    def target_clear(self, T: np.ndarray, margin: float) -> bool:
        """Target footprint (its local box at pose T) clear of every keep-out box."""
        lo, hi = self.task.target_local
        corners = [(T @ np.array([cx, cy, 0.0, 1.0]))[:2] for cx in (lo[0], hi[0])
                   for cy in (lo[1], hi[1])]
        c = np.array(corners)
        flo, fhi = c.min(axis=0) - margin, c.max(axis=0) + margin
        for blo, bhi in self.keep_out:
            if np.all(flo < bhi[:2]) and np.all(fhi > blo[:2]):
                return False
        return True

    # -- reset -----------------------------------------------------------------
    def object_T(self) -> np.ndarray:
        s = getattr(self, 'cur_sample', None)
        if s and s.get('object'):
            x, y, z, yaw = s['object']
            return make_T((x, y, z), rpy_to_mat(0.0, 0.0, yaw))
        return xyz_rpy_to_T(self.tc['object']['pose'])

    def robot_T(self, z: float) -> np.ndarray:
        s = getattr(self, 'cur_sample', None)
        x, y, yaw = (s['robot_start'] if s and s.get('robot_start')
                     else self.tc['robot_start']['xy_yaw'])
        return make_T((x, y, z), rpy_to_mat(0.0, 0.0, yaw))

    def reset(self) -> dict:
        t0 = self.sn.now()
        info = {}
        self.task.ps.clear(self.task.object_ids())
        if self.driver:
            self.driver.stop()
        self.io.grip(1.0, duration=0.4)
        targets = start_posture(self.rc, self.tc)
        back = float(self.tc['robot_start'].get('back_off', 0.0))
        if back > 0.0 and self.driver and max(posture_errors(
                self.mc, self.rc, targets).values()) > 0.3:
            # A failed pick leaves the hand in the shelf; the posture move is not planned and
            # swung the arm through the board (physics blew up): back the base out first.
            info['back_off'] = self.driver.drive_to(
                self.task.base_back(self.task.robot_pose(), back)).get('ok')
        ok = self.io.move_many(targets, tol=0.03)
        info['posture_ok'] = all(ok.values())
        hand = self.tc.get('start_hand', 'start')
        if self.rc['hand']['controller'] in targets:
            pass                        # the posture block holds the hand values
        elif hand == 'open':
            self.io.grip(1.0, duration=0.4)
        else:
            self.io.hand_preset(hand)
        s = getattr(self, 'cur_sample', None)
        robot_last = bool(s and s.get('robot_candidates'))
        if not robot_last:
            info.update(self.reset_robot())
        elif s.get('target'):
            # The target is teleported next: the robot leaves its old release pose first (nominal
            # start, clear of everything); a target landing in the robot blew up the physics.
            s.pop('robot_start', None)
            info['robot_cleared'] = self.reset_robot().get('robot_reset')
        obj = self.task.obj
        if self.tc.get('clutter'):
            # Old distractors leave the table before the object lands.
            for n in self.tc['clutter']['pool']:
                if n != obj:
                    self.sim.park(n)
        for attempt in range(3):
            self.sim.set_pose(obj, self.object_T())
            self.sn.sleep(float(self.tc['object'].get('settle_time', 1.0)))
            T = self.sim.get_pose(obj)
            tw = self.sim.get_twist(obj)
            upright = T is not None and math.degrees(tilt_of(T)) < 2.0
            still = tw is not None and np.linalg.norm(tw[0]) < 0.01
            if upright and still:
                break
        info['object_settled'] = bool(upright and still)
        s = getattr(self, 'cur_sample', None)
        if s and s.get('target'):
            x, y, z, yaw = s['target']
            # After the object (which may lie in the target) has been moved out.
            info['target_set'] = self.sim.set_pose(self.task.target_name(),
                                                   make_T((x, y, z), rpy_to_mat(0.0, 0.0, yaw)))
            self.sn.sleep(0.2)
        info['object_settle_attempts'] = attempt + 1
        if s and s.get('clutter') is not None:
            info.update(self.place_clutter(s['clutter']))
        if robot_last:
            info.update(self.choose_robot_start(s))
            info.update(self.reset_robot())
        info['reset_s'] = round(self.sn.now() - t0, 3)
        return info

    def choose_robot_start(self, s: dict) -> dict:
        """First sampled start where the robot (start posture) is free in the planning scene."""
        self.task.build_scene()
        for k, (x, y, yaw) in enumerate(s['robot_candidates']):
            if self.task.base_free(make_T((x, y, 0.0), rpy_to_mat(0.0, 0.0, yaw))):
                s['robot_start'] = [x, y, yaw]
                return {'robot_start': s['robot_start'], 'robot_start_tries': k + 1}
        s['robot_start'] = list(self.tc['robot_start']['xy_yaw'])
        return {'robot_start': s['robot_start'], 'robot_start_tries': None}

    def reset_robot(self) -> dict:
        """
        Put the base at the start pose, verified on the chassis pose.

        A teleport of the base body keeps the chassis displacement relative to it, so the
        target is want * inv(displacement) (from /tf, no reference needed); else drive back.
        """
        rs, info = self.tc['robot_start'], {}
        want = self.robot_T(0.0)
        pose = self.task.robot_pose

        def err():
            T = pose()
            return (float(np.linalg.norm(T[:2, 3] - want[:2, 3])),
                    abs(math.degrees(angle_diff(yaw_of(T), yaw_of(want)))))
        dxy, dyaw = err()
        info['robot_drift_before'] = [round(dxy, 4), round(dyaw, 2)]
        info['robot_reset'] = 'none'
        tol_xy, tol_yaw = rs['max_drift_xy'], rs['max_drift_yaw_deg']
        if rs.get('always_teleport', False) or dxy > tol_xy or dyaw > tol_yaw:
            if self.chassis and rs.get('reset', 'teleport') == 'teleport':
                target = want @ inv(self.chassis.rel())
                for k in range(2):
                    self.sim.teleport_paused(rs['teleport_entity'], target)
                    self.chassis.set_ref(target)
                    self.sn.sleep(float(rs.get('teleport_settle_s', 0.5)))
                    self.chassis.wait_fresh()
                    dxy, dyaw = err()
                    info['robot_reset'] = 'teleport x{}'.format(k + 1)
                    if dxy <= tol_xy and dyaw <= tol_yaw:
                        break
                    target = want @ inv(inv(target) @ pose())
            if self.driver and (dxy > tol_xy or dyaw > tol_yaw):
                info['drive_back'] = self.driver.drive_to(want)
                info['robot_reset'] += '+drive'
                dxy, dyaw = err()
        info['robot_after_reset_err'] = [round(dxy, 4), round(dyaw, 2)]
        if self.driver and 'straighten' in self.rc['base']:   # swerve wheels only
            info['wheels'] = self.driver.straighten()
        return info

    def control_alive(self) -> bool:
        """Nudge head pan and check the joint state follows (dead physics views do not)."""
        head = self.rc['controllers']['head']['joints']
        cur = self.mc.joints(head)
        tgt = dict(cur, **{head[0]: cur[head[0]] + 0.1})
        ok = self.io.move('head', tgt, 0.4, tol=0.02)
        self.io.move('head', cur, 0.4, tol=0.05)
        return bool(ok)

    # -- scoring -----------------------------------------------------------------
    def score(self, r: dict, poses0: dict, poses1: dict) -> tuple:
        sc = self.tc['score']
        moved = {}
        for ob in self.tc.get('obstacles', []):
            a, b = poses0.get(ob['name']), poses1.get(ob['name'])
            if a is not None and b is not None:
                moved[ob['name']] = round(float(np.linalg.norm(a[:3, 3] - b[:3, 3])), 4)
        r['obstacle_shift'] = moved
        if r['failure_type']:
            return False, r['failure_type']
        tol = {ob['name']: ob.get('shift_tol', sc['obstacle_tol'])
               for ob in self.tc.get('obstacles', [])}
        if any(d > tol[n] for n, d in moved.items()):
            r['note'] = 'obstacle moved {}'.format(moved)
            return False, 'collision'
        if 'settle' in self.tc.get('phases', []):
            # Carry/release runs: drop checks and the settle score already decided.
            return True, None
        hold = r['phases']['hold']
        rise, dist = hold.get('min_rise'), hold.get('max_tcp_dist')
        if rise is None:
            r['note'] = 'no hold samples'
            return False, 'other'
        if rise >= sc['min_lift'] and dist <= sc['max_tcp_dist']:
            return True, None
        lifted = r['phases'].get('lift', {}).get('object_rise', 0.0) or 0.0
        r['note'] = 'hold min_rise {:.3f} max_tcp_dist {:.3f} (lift rise {:.3f})'.format(
            rise, dist, lifted)
        return False, 'drop' if lifted >= 0.5 * sc['min_lift'] else 'grasp_miss'

    # -- main loop -----------------------------------------------------------------
    def setup(self) -> bool:
        self.log('waiting for move_group, controllers and simulator')
        if not (self.mc.wait_ready(60.0) and self.io.wait_ready(10.0)):
            self.log('not ready')
            return False
        if self.chassis:
            src = self.chassis.load_ref(self.sim.get_pose(self.rc['sim']['robot_entity']))
            self.log('chassis pose source {}, reference from {}'.format(self.chassis.source, src))
            t0 = time.monotonic()
            while not self.chassis.ready() and time.monotonic() - t0 < 10.0:
                time.sleep(0.1)
            if not self.chassis.ready():
                self.log('no chassis transform on /tf')
                return False
            self.log('chassis pose ready: {}'.format(T_to_list(self.chassis.pose())))
        if 'release_base' in self.tc:
            nominal = self.tc.get('randomize', {}).get('target', {}).get('start_xyz_yaw')
            if nominal:
                # Interrupted runs leave the target displaced: start from its world pose.
                x, y, z, yaw = nominal
                self.sim.set_pose(self.task.target_name(),
                                  make_T((x, y, z), rpy_to_mat(0.0, 0.0, yaw)))
                self.sn.sleep(0.3)
            self.task.set_target_local()
            self.target_start = self.sim.get_pose(self.task.target_name())
            self.keep_out = [self.sim.get_bounds(n) for n in
                             self.tc.get('randomize', {}).get('target', {}).get('keep_out', [])]
            boxes = self.tc.get('randomize', {}).get('target', {}).get('keep_out_boxes', [])
            self.keep_out += [(np.array(b[0]), np.array(b[1])) for b in boxes]
        ko = self.tc.get('randomize', {}).get('object', {}).get('keep_out')
        if ko:
            m = float(ko.get('margin', 0.0))
            self.object_keep_out = [(b[0] - m, b[1] + m) for b in
                                    (self.sim.get_bounds(n) for n in ko['names']) if b is not None]
            self.log('object keep-out boxes: {}'.format(len(self.object_keep_out)))
        if self.recorder is not None:
            if not self.recorder.wait_ready(20.0):
                self.log('collection node not available')
                return False
            task = self.args.task_name or self.tc.get('recording', {}).get('task_name', 'task')
            t0 = time.monotonic()
            while self.recorder.status is None and time.monotonic() - t0 < 5.0:
                time.sleep(0.1)
            st = self.recorder.status
            # The node refuses to set the task it already has (a resumed or later batch run).
            already = st is not None and st.task_set and st.task_name == task
            if not already and not self.recorder.set_task(task):
                self.log('setting the recording task failed')
                return False
            self.log('recording task set: {!r}'.format(task))
        for n in self.tc.get('clutter', {}).get('pool', {}):
            if not self.sim.exists(n):
                self.log('spawning distractor {}'.format(n))
                if not (self.sim.spawn(n, make_T((30.0, 30.0, 0.05))) and self.sim.park(n)):
                    return False
        obj = self.task.obj
        if not self.sim.exists(obj):
            self.log('spawning {}'.format(obj))
            if not self.sim.spawn(obj, self.object_T()):
                return False
            self.sn.sleep(1.0)
        return True

    # refactor-exempt: one episode in order: reset, scene, phases, score, record
    def episode(self, ep: int) -> dict:
        seed = self.args.seed + ep
        np.random.seed(seed)
        t0, w0 = self.sn.now(), time.monotonic()
        rec = {'episode': ep, 'stage': self.args.tag.split('_')[0].upper(), 'seed': seed,
               'time': datetime.datetime.now().isoformat(timespec='seconds')}
        self.cur_sample = self.sample(ep) if self.tc.get('randomize') else None
        rec['sample'] = self.cur_sample
        rec['reset'] = self.reset()
        tol = self.rc.get('start_posture_tol')
        if tol:
            targets = start_posture(self.rc, self.tc)
            for k in range(2):
                err = posture_errors(self.mc, self.rc, targets)
                bad = {c: e for c, e in err.items() if e > float(tol.get(c, 1e9))}
                rec['start_posture_err'] = err
                if not bad:
                    break
                if k == 0:
                    # Off by more than the tolerance: reset once more before giving up.
                    rec['reset_retry'] = bad
                    rec['reset'] = self.reset()
            if bad:
                rec.update(success=False, failure_type='other', skipped=True,
                           note='start posture off after two resets: {}'.format(bad))
                self.log('ep {:02d} skipped: start posture off {}'.format(ep, bad))
                self._side_line({'episode': ep, 'seed': [self.args.seed, ep], 'success': False,
                                 'saved': False, 'bag': None,
                                 'discard_reason': 'start_posture {}'.format(bad)})
                rec['discard_reason'] = 'start_posture'
                return rec
        t_ep = self.sn.now()
        self.cams.frozen = {}
        try:
            poses0 = self.task.build_scene()
        except NonFiniteState:
            raise
        except Exception as e:  # noqa: B902 - a broken scene is an episode failure, not a crash
            rec.update(success=False, failure_type='other', note='scene: {}'.format(e))
            return rec
        robot0 = self.task.robot_pose()
        if self.chassis:
            rec['chassis_z_start'] = round(self.chassis.chassis_z(), 4)
        rec['robot_pose_start'] = T_to_list(robot0)
        rec['head'] = [round(v, 3) for v in self.mc.joints(
            self.rc['controllers']['head']['joints']).values()]
        self.cams.snapshot('start')
        rec['object_pose_start'] = T_to_list(poses0[self.task.obj])
        if self.recorder is not None:
            rcfg = self.tc.get('recording', {})
            # Plan the base goal before the bag starts: every bag opens with the same pre-roll
            # (robot still) and ends a fixed tail after the withdraw (see _on_withdrawn).
            self.task.preplan_drive(poses0[self.task.obj])
            self._withdrawn, self._paused, self._pause_thread = None, None, None
            self.task.on_withdrawn = self._on_withdrawn
            ok, msg = self.recorder.start()
            self._recording_active = ok
            rec['recording'] = {'started': ok, 'start_message': msg, 't_start': self.sn.now()}
            self.sn.sleep(float(rcfg.get('pre_roll_s', 0.5)))
            rec['recording']['t_motion'] = self.sn.now()
        if self.args.test_hang_episode == ep:
            self.log('test: episode {} hangs on purpose'.format(ep))
            while True:
                time.sleep(1.0)
        tracer = Tracer(self.sn, self.sim, self.task.obj) if self.args.trace else None
        video = None
        if ep == self.args.video_episode or self.args.video_all:
            vdir = '{}_ep{:02d}_frames'.format(self.plot_prefix, ep)
            video = FrameRecorder(self.sn, self.cams, vdir)
            rec['video_frames_dir'] = vdir
        r = self.task.run_pick(poses0)
        if self.recorder is not None and rec.get('recording', {}).get('started'):
            rr = rec['recording']
            if self._pause_thread is not None:
                self._pause_thread.join(timeout=30.0)
            rr['t_withdrawn'] = self._withdrawn
            if self._paused is not None:
                rr['t_paused'], rr['pause_ok'], rr['pause_message'] = self._paused
                rr['tail_s'] = round(self._paused[0] - self._withdrawn, 3)
            rr['pre_roll_s'] = round(rr['t_motion'] - rr['t_start'], 3)
            rr['record_s'] = round((rr.get('t_paused') or self.sn.now()) - rr['t_start'], 3)
            rr['pending'] = True
        if tracer:
            rec['object_trace'] = tracer.stop()
        if video:
            rec['video_frames'] = video.stop()
        poses1 = {k: self.sim.get_pose(k) for k in poses0}
        robot1 = self.task.robot_pose()
        if self.chassis:
            rec['chassis_z_end'] = round(self.chassis.chassis_z(), 4)
        ok, ftype = self.score(r, poses0, poses1)
        vinv = (r.get('validity') or {}).get('invalid')
        if self.args.test_invalid_episode == ep and vinv is not None:
            vinv = r['validity']['invalid'] = vinv + 1
            r['validity']['forced_invalid_test'] = True
        # Save rule: task success, every validity sample valid, start posture checked above.
        keep = bool(ok and vinv == 0)
        reason = None if keep else ('task_failed {}'.format(ftype) if not ok else
                                    'validity_invalid {} {}'.format(
                                        vinv, (r.get('validity') or {}).get('pairs')))
        rec['discard_reason'] = reason
        if rec.get('recording', {}).get('pending'):
            # Keep the bag only for episodes passing the save rule (DELETE removes it).
            rec['recording'].pop('pending')
            rec['recording'].update(self.recorder.finish(keep=keep))
            self._recording_active = False
            rr = rec['recording']
            # Saved only when the node answered and reported SAVED (a dying node saves partial
            # bags on its own; those must not count).
            rr['saved'] = bool(keep and rr.get('ok') and rr.get('event') == 'saved')
            if keep and rr.get('ok') and not rr['saved']:
                # Late SAVED event: confirm by the node meta listing this episode's bag.
                rr['saved'] = self._listed_by_node(rr.get('episode_name'))
                rr['saved_by'] = 'node_meta' if rr['saved'] else None
            side = {'episode': ep, 'seed': [self.args.seed, ep], 'success': ok,
                    'failure_type': ftype, 'object': (self.cur_sample or {}).get('object'),
                    'robot_start': (self.cur_sample or {}).get('robot_start'),
                    'pick_s': r.get('pick_s'), 'note': r.get('note', ''),
                    'record_s': rec['recording'].get('record_s'),
                    'pre_roll_s': rec['recording'].get('pre_roll_s'),
                    'tail_s': rec['recording'].get('tail_s'),
                    'bag': rec['recording'].get('episode_name') if rec['recording']['saved']
                    else None, 'saved': rec['recording']['saved'],
                    'bag_unconfirmed': rec['recording'].get('episode_name')
                    if keep and not rec['recording']['saved'] else None,
                    'bag_event': rec['recording'].get('event'),
                    'saved_by': rec['recording'].get('saved_by'),
                    'validity_invalid': vinv, 'posture_ok': True,
                    'discard_reason': reason if reason or rec['recording']['saved']
                    else 'save_not_confirmed',
                    'episodes_jsonl': self.jsonl}
            self._side_line(side)
            if keep and not rec['recording']['saved']:
                rec['discard_reason'] = 'save_not_confirmed'
        rec.update(r)
        rec['success'], rec['failure_type'] = ok, ftype
        if 'settle' in self.tc.get('phases', []):
            rec['s3_success'] = bool(r.get('can_held_at_release', False))
            rec['s4_success'] = bool(ok)
        rec['object_pose_end'] = T_to_list(poses1[self.task.obj])
        rec['robot_pose_end'] = T_to_list(robot1)
        rec['robot_shift_during_pick'] = round(float(np.linalg.norm(robot1[:2, 3]
                                                                    - robot0[:2, 3])), 4)
        if 'base' in rec:
            goal = rec['base']['goal']
            rec['robot_shift_after_arrival'] = round(float(np.hypot(
                robot1[0, 3] - goal[0], robot1[1, 3] - goal[1])) - rec['base']['err_xy'], 4)
        if self.cams.frozen and ep == self.args.frames_episode:
            files = self.cams.save('{}_ep{:02d}_grasp'.format(self.plot_prefix, ep))
            self.saved_frames.extend(files)
            rec['frames'] = files
        if ok and self.shakes_done < self.args.shake:
            self.shakes_done += 1
            rec['shake'] = self.task.shake()
            self.log('shake ep {:02d}: {}'.format(ep, rec['shake']))
        if video and self.args.video_all:
            if ok and ep != 0:
                import shutil
                # Keep clips of failures and episode 0 only.
                shutil.rmtree(rec.pop('video_frames_dir'), ignore_errors=True)
                rec['video_frames'] = 0
            elif not ok and self.cams.latest().get('head') is not None:
                import cv2
                path = '{}_ep{:02d}_fail_head.png'.format(self.plot_prefix, ep)
                cv2.imwrite(path, CameraGrabber.to_bgr(self.cams.latest()['head']))
                rec['fail_head_frame'] = path
        if not ok:
            self.task.recover()
        rec['control_alive'] = self.control_alive()
        rec['total_s'] = round(self.sn.now() - t0, 3)
        rec['reset_s'] = rec['reset']['reset_s']
        rec['episode_s'] = rec.get('pick_s')
        rec['overhead_s'] = round(self.sn.now() - t_ep - (rec.get('pick_s') or 0.0), 3)
        rec['total_wall_s'] = round(time.monotonic() - w0, 3)
        return rec

    def _on_withdrawn(self) -> None:
        """End of withdraw: pause the recording exactly tail_after_withdraw_s later."""
        self._withdrawn = self.sn.now()
        tail = float(self.tc.get('recording', {}).get('tail_after_withdraw_s', 1.5))

        def worker():
            while self.sn.now() < self._withdrawn + tail:
                time.sleep(0.005)
            ok, msg = self.recorder.pause()
            self._paused = (self.sn.now(), ok, msg)
        self._pause_thread = threading.Thread(target=worker, daemon=True)
        self._pause_thread.start()

    def _side_line(self, d: dict) -> None:
        if self.recorder is not None:
            with open(self.sidecar, 'a') as f:
                f.write(json.dumps(d) + '\n')

    def _abort_recording(self, why: str) -> None:
        """Discard a running bag (DELETE) so no half-written episode is ever kept."""
        if self.recorder is not None and (self._recording_active or self.recorder.recording()):
            res = self.recorder.finish(keep=False)
            self._recording_active = False
            self.log('recording discarded ({}): {}'.format(why, res.get('event')))

    def _progress(self, line: str) -> None:
        stamp = datetime.datetime.now().isoformat(timespec='seconds')
        with open(self.progress, 'a') as f:
            f.write('{} {}\n'.format(stamp, line))
        self.log('progress: ' + line)

    def _listed_by_node(self, name: Optional[str]) -> bool:
        meta = os.path.join(self.bag_root, 'recorded_bags_meta.yaml')
        if not name or not os.path.exists(meta):
            return False
        for t in ((load_yaml(meta) or {}).get('recorded_bags') or {}).get('tasks', {}).values():
            if name in (t.get('episodes_list') or []):
                return self._bag_size_gb(name) is not None
        return False

    def _bag_size_gb(self, name: Optional[str]) -> Optional[float]:
        if not name:
            return None
        hits = glob.glob(os.path.join(self.bag_root, '*', name))
        if not hits:
            return None
        n = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(hits[0])
                for f in fs)
        return round(n / 1e9, 3)

    def _resume_state(self) -> tuple:
        """(first episode to run, saved successes) from the sidecar of an earlier run."""
        first, saved, attempted = self.args.first_episode, 0, set()
        if self.args.resume and os.path.exists(self.sidecar):
            for line in open(self.sidecar):
                d = json.loads(line)
                attempted.add(int(d['episode']))
                saved += bool(d.get('success') and d.get('bag'))
            if attempted:
                first = max(attempted) + 1
        return first, saved, sorted(attempted)

    def _move_orphans(self) -> list:
        """Move bag dirs the collection node never listed as saved (crashes) to orphaned/."""
        meta = os.path.join(self.bag_root, 'recorded_bags_meta.yaml')
        listed = set()
        if os.path.exists(meta):
            tasks = ((load_yaml(meta) or {}).get('recorded_bags') or {}).get('tasks', {})
            for t in tasks.values():
                listed.update(t.get('episodes_list') or [])
        moved = []
        for d in glob.glob(os.path.join(self.bag_root, '*', 'episode_*')):
            if os.path.basename(d) not in listed and '/orphaned/' not in d:
                dst = os.path.join(self.bag_root, 'orphaned', os.path.relpath(d, self.bag_root))
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                os.rename(d, dst)
                moved.append(dst)
        return moved

    def _stuck(self, ep: int) -> None:
        self._progress('episode {} stuck (> {} s wall): discarding and exiting (3)'.format(
            ep, self.args.episode_timeout))
        self._abort_recording('stuck episode')
        # Count it as attempted so a resumed run goes on with the next episode index.
        with open(self.sidecar, 'a') as f:
            f.write(json.dumps({'episode': ep, 'seed': [self.args.seed, ep], 'success': False,
                                'failure_type': 'stuck', 'bag': None, 'saved': False,
                                'discard_reason': 'stuck (watchdog)'}) + '\n')
        os._exit(3)

    # refactor-exempt: episode loop with its stop codes (physics, collection node, disk, errors)
    def run(self) -> int:
        if not self.setup():
            return 1
        self.log('config: robot={} task={}'.format(self.args.robot_config, self.args.task_config))
        results = []
        first, saved_before = self.args.first_episode, 0
        if self.recorder is not None:
            first, saved_before, attempted = self._resume_state()
            if attempted:
                self.log('resume: {} episodes attempted before, {} saved; continuing at {}'
                         .format(len(attempted), saved_before, first))
            t0 = time.monotonic()
            while self.recorder.status is None and time.monotonic() - t0 < 5.0:
                time.sleep(0.1)
            if self.recorder.recording():
                self._abort_recording('left over from an interrupted run')
            moved = self._move_orphans()
            if moved:
                self.log('orphaned bag dirs moved: {}'.format(moved))

            def on_signal(sig, frame):
                self._abort_recording('signal {}'.format(sig))
                os._exit(130)
            signal.signal(signal.SIGINT, on_signal)
            signal.signal(signal.SIGTERM, on_signal)
        n_exc = 0
        for ep in range(first, self.args.first_episode + self.args.episodes):
            if self.chassis and not np.all(np.isfinite(self.chassis.rel())):
                (self._progress if self.recorder is not None else self.log)(
                    'chassis transform is not finite: physics invalid, stopping (6)')
                return 6
            if self.chassis:
                # Finite but flung: off the floor or far from the arena (after a stalled push).
                T = self.chassis.pose()
                far = float(np.linalg.norm(T[:2, 3] - self.robot_T(0.0)[:2, 3]))
                if abs(float(T[2, 3])) > 0.2 or far > 20.0:
                    (self._progress if self.recorder is not None else self.log)(
                        'robot at z {:.2f} m, {:.1f} m from the start: physics invalid, '
                        'stopping (6)'.format(float(T[2, 3]), far))
                    return 6
            watchdog = None
            if self.recorder is not None:
                if not self.recorder.alive():
                    self._progress('collection node not responding (no status / service): '
                                   'stopping (2)')
                    return 2
                free = shutil.disk_usage(self.bag_root).free / 1e9
                if free < self.args.min_free_gb:
                    self._progress('free disk {:.1f} GB < {} GB: stopping (4)'.format(
                        free, self.args.min_free_gb))
                    return 4
                watchdog = threading.Timer(self.args.episode_timeout, self._stuck, args=(ep,))
                watchdog.daemon = True
                watchdog.start()
            try:
                rec = self.episode(ep)
                n_exc = 0
            except NonFiniteState as e:
                # Physics blew up mid-episode; the batch driver restarts the simulator on 6.
                self._abort_recording('non-finite state')
                (self._progress if self.recorder is not None else self.log)(
                    'ep {}: {}: physics invalid, stopping (6)'.format(ep, e))
                return 6
            except Exception as e:  # noqa: B902 - one broken episode must not end a long run
                self._abort_recording('exception')
                rec = {'episode': ep, 'success': False, 'failure_type': 'other',
                       'note': 'exception: {}'.format(e), 'traceback': traceback.format_exc(),
                       'discard_reason': 'exception {}'.format(e)}
                self._side_line({'episode': ep, 'seed': [self.args.seed, ep], 'success': False,
                                 'saved': False, 'bag': None,
                                 'discard_reason': rec['discard_reason']})
                n_exc += 1
            finally:
                if watchdog is not None:
                    watchdog.cancel()
            results.append(rec)
            n_ok = saved_before + sum(1 for x in results if x.get('success') and (
                self.recorder is None or x.get('recording', {}).get('saved')))
            if self.recorder is not None:
                rr = rec.get('recording', {})
                self._progress('ep {} attempt {} success {} saved {} bag {} size_gb {} '
                               'free_gb {:.1f}{}'.format(
                                   ep, len(results), rec.get('success'), n_ok,
                                   rr.get('episode_name') if rr.get('saved') else None,
                                   self._bag_size_gb(rr.get('episode_name'))
                                   if rr.get('saved') else None,
                                   shutil.disk_usage(self.bag_root).free / 1e9,
                                   ' skipped' if rec.get('skipped') else '')
                               + ' reason {}'.format(rec.get('discard_reason')))
                if n_exc >= 3:
                    self._progress('3 exceptions in a row: stopping (5)')
                    return 5
            with open(self.jsonl, 'a') as f:
                f.write(json.dumps(rec) + '\n')
            ph = rec.get('phases', {})
            self.log('ep {:02d} success={} type={} start_to_hold={}s variant={} phases={} '
                     'base={} validity={} slip={} note={}'.format(
                         ep, rec['success'], rec['failure_type'], rec.get('pick_s'),
                         rec.get('variant'), {k: v.get('phase_s') for k, v in ph.items()},
                         rec.get('base'), rec.get('validity'), rec.get('slip'),
                         rec.get('note', '')))
            if self.args.until_successes and n_ok >= self.args.until_successes:
                self.log('{} successes reached; stopping'.format(n_ok))
                break
        self.summary(results)
        self.task.ps.clear(self.task.object_ids())
        self.task.apply_padding(False)
        self.restore_target()
        return 0

    def restore_target(self) -> None:
        """
        Leave the target at its run-start pose for the next run; a dropped object goes along.

        With randomize.target.start_xyz_yaw the next run places the target itself, so the last
        episode's scene is left untouched (moving only the bin left the can on its rim).
        """
        rz = self.tc.get('randomize', {})
        if getattr(self, 'target_start', None) is None or not rz:
            return
        if rz.get('target', {}).get('start_xyz_yaw'):
            return
        name = self.task.target_name()
        obj = self.tc['object']['name']
        T_now, T_obj = self.sim.get_pose(name), self.sim.get_pose(obj)
        box = self.sim.get_bounds(name)
        inside = (T_now is not None and T_obj is not None and box is not None
                  and bool(np.all((T_obj[:3, 3] >= box[0] - 0.02)
                                  & (T_obj[:3, 3] <= box[1] + 0.02))))
        self.sim.set_pose(name, self.target_start)
        if inside:
            self.sim.set_pose(obj, self.target_start @ inv(T_now) @ T_obj)

    def summary(self, results: list) -> None:
        n = len(results)
        ok = [r for r in results if r['success']]
        types = {}
        for r in results:
            if not r['success']:
                types[r['failure_type']] = types.get(r['failure_type'], 0) + 1
        self.log('SUMMARY {}/{} success; failures {}'.format(len(ok), n, types))
        if any('s3_success' in r for r in results):
            self.log('S3 (held at release) {}/{}; S4 (in target at rest) {}/{}'.format(
                sum(r.get('s3_success', False) for r in results), n,
                sum(r.get('s4_success', False) for r in results), n))
            stages = {}
            for r in results:
                stages[r.get('stage_reached')] = stages.get(r.get('stage_reached'), 0) + 1
            self.log('stage_reached counts {}'.format(stages))
        slips = [r['slip'] for r in results if r.get('slip', {}).get('samples')]
        if slips:
            fmt = 'slip after closing: {} of {} flagged; max drift mm {} ; max tilt deg {}'
            self.log(fmt.format(
                sum(s['slip'] for s in slips), len(slips),
                max(s['max_drift_mm'] for s in slips), max(s['max_tilt_deg'] for s in slips)))
        if ok:
            pick = [r['pick_s'] for r in ok]
            self.log('pick time (sim s) over successes: mean {:.2f} min {:.2f} max {:.2f}'.format(
                float(np.mean(pick)), min(pick), max(pick)))
            for ph in ok[0]['phases']:
                vals = [r['phases'][ph] for r in ok]
                fmt = '  {:9s} phase {:.2f}  plan(wall) {:.2f}  exec {:.2f}  traj {:.2f}'
                means = [float(np.mean([v.get(k, 0.0) for v in vals]))
                         for k in ('phase_s', 'plan_s', 'exec_s', 'traj_s')]
                self.log(fmt.format(ph, *means))
        based = [r['base'] for r in results if 'base' in r]
        if based:
            self.log('base arrival: err_xy mean {:.4f} max {:.4f} m; |err_yaw| max {:.2f} deg; '
                     'drive mean {:.2f} s; odom drift max {:.4f} m'.format(
                         float(np.mean([b['err_xy'] for b in based])),
                         max(b['err_xy'] for b in based),
                         max(abs(b['err_yaw_deg']) for b in based),
                         float(np.mean([b['drive_s'] for b in based])),
                         max(b.get('odom_drift_xy', 0.0) for b in based)))
        val = [r['validity'] for r in results if 'validity' in r]
        if val:
            pairs = {}
            for v in val:
                for p, n in v['pairs'].items():
                    pairs[p] = pairs.get(p, 0) + n
            fmt = 'validity: {} samples, {} invalid, obstacle-contact samples {}, pairs {}'
            self.log(fmt.format(
                sum(v['samples'] for v in val), sum(v['invalid'] for v in val),
                sum(v['obstacle_contacts'] for v in val), pairs))
        self.log('episodes: {}'.format(self.jsonl))
        if self.saved_frames:
            self.log('frames: {}'.format(self.saved_frames))


def main(argv=None) -> int:
    share = get_package_share_directory('sobits_vla_scripted')
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    cfg = os.path.join(share, 'config')
    ap.add_argument('--robot-config', default=os.path.join(cfg, 'sobit_home_isaac.yaml'))
    ap.add_argument('--task-config', default=os.path.join(cfg, 'task_tomato_pick.yaml'))
    ap.add_argument('--episodes', type=int, default=10)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--first-episode', type=int, default=0, help='episode index to start at')
    ap.add_argument('--tag', default='s1_pick')
    ap.add_argument('--resume', action='store_true',
                    help='record mode: continue after the episodes in the bag-dir sidecar')
    ap.add_argument('--min-free-gb', type=float, default=30.0,
                    help='record mode: stop cleanly (exit 4) below this free disk on bag-dir')
    ap.add_argument('--episode-timeout', type=float, default=150.0,
                    help='record mode: wall seconds per episode; then DELETE and exit 3')
    ap.add_argument('--test-invalid-episode', type=int, default=-1,
                    help='test only: this episode gets one forced invalid validity sample')
    ap.add_argument('--test-hang-episode', type=int, default=-1,
                    help='test only: this episode hangs after the recording started')
    ap.add_argument('--record', action='store_true',
                    help='record each episode via sobits_vla_rosbag_collection (kept if success)')
    ap.add_argument('--bag-dir', default='',
                    help='where scripted_episodes.jsonl (bag <-> episode sidecar) is written')
    ap.add_argument('--task-name', default='', help='recording task label (default: config)')
    ap.add_argument('--until-successes', type=int, default=0,
                    help='stop after this many successful episodes (0: run all --episodes)')
    ap.add_argument('--object-pose', type=float, nargs=4, metavar=('X', 'Y', 'Z', 'YAW'),
                    help='use this object pose (world) instead of the sampled one')
    ap.add_argument('--out-dir', default=os.path.join(os.getcwd(), 'scripted_runs'))
    ap.add_argument('--trace', action='store_true', help='log the object path at 10 Hz')
    ap.add_argument('--shake', type=int, default=1, help='successful episodes to shake-test')
    ap.add_argument('--frames-episode', type=int, default=0, help='episode whose frames are saved')
    ap.add_argument('--video-episode', type=int, default=-1, help='episode recorded at 10 fps')
    ap.add_argument('--video-all', action='store_true',
                    help='record every episode; keep failures and episode 0')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init(args=argv)
    runner: Optional[Runner] = None
    rc = 1
    try:
        runner = Runner(args)
        rc = runner.run()
        return rc
    finally:
        if runner is not None:
            runner.sn.shutdown()
        rclpy.try_shutdown()
        if args.record:
            # The exit code drives record_batch.sh; do not let interpreter teardown change it.
            sys.stdout.flush()
            os._exit(rc)


if __name__ == '__main__':
    sys.exit(main())
