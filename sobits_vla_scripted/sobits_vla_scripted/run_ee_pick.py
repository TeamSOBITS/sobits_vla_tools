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
Scripted pick (and place) with a floating end-effector rig (<hand>_floating).

MuJoCo, Isaac or Gazebo. Any hand: sides, TCPs, finger controllers and grip states come from the
rig's robot descriptor (ee_rig.FloatingRig). Each episode: the hands to rest (grip open), the task
placed anew (SceneResetter, the simulator found by its services), the object's ground-truth pose
read into an object frame (and the task's target, e.g. a bin, into a target frame at its opening),
the task's steps played on one side (waypoints.play), scored (held: object lifted and moved with
the TCP from score.after_step to score.check_step; with a target also placed: at rest inside the
target's box), recorded through the collection node when --record (kept on success), then released
and back to rest. One JSON line per episode in <out-dir>/<tag>_episodes.jsonl.

  ros2 run sobits_vla_scripted run_ee_pick --robot yubi_floating --descriptor-args variant:=lab \
      --task-config <share>/config/ee_pick_tomato_can.yaml --episodes 10 [--record]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
import numpy as np
from sobits_robot_descriptor import load
import yaml

from . import ros_util
from .ee_rig import FloatingRig
from .transforms import make_T, quat_to_mat, rpy_to_mat, T_to_list, xyz_rpy_to_T
from .waypoints import play


def object_frame(T_obj: np.ndarray, origin: np.ndarray, cfg: dict) -> np.ndarray:
    """
    Return the grasp frame: the object position (+ offset in world z), z up.

    x runs along the horizontal approach from origin (yaw: approach), or the object's own yaw
    (yaw: object).
    """
    p = T_obj[:3, 3] + np.asarray(cfg.get('offset', (0.0, 0.0, 0.0)), dtype=float)
    if cfg.get('yaw', 'approach') == 'object':
        yaw = math.atan2(T_obj[1, 0], T_obj[0, 0])
    else:
        yaw = math.atan2(p[1] - origin[1], p[0] - origin[0])
    return make_T(p, rpy_to_mat(0.0, 0.0, yaw))


def target_top(client, name: str, T_w: np.ndarray, cfg: dict):
    """
    Return (world pose of the target's opening centre, target axes; xy half widths) or None.

    From the simulator's world box (half widths in world axes) or else cfg box (target frame).
    """
    bb = client.get_bounds(name)
    if bb is not None:
        lo, hi = np.asarray(bb[0], dtype=float), np.asarray(bb[1], dtype=float)
        T = T_w.copy()
        T[:3, 3] = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2])
        return T, (hi[:2] - lo[:2]) / 2
    if 'box' not in cfg:
        return None
    lo, hi = (np.asarray(v, dtype=float) for v in cfg['box'])
    return T_w @ make_T(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2])), (hi[:2] - lo[:2]) / 2


class EEPickRunner:
    """Episodes of one task with one floating rig."""

    def __init__(self, args, task: dict) -> None:
        """Load the rig descriptor, connect the rig, the scene resetter and the recorder."""
        from sobits_sim_worlds.randomization.scene_reset import SceneResetter
        from sobits_sim_worlds.scene import spec
        self.args, self.task = args, task
        self.sn = ros_util.SpinningNode('ee_pick')
        dargs = dict(a.split(':=', 1) for a in args.descriptor_args)
        self.desc = load(args.robot, args=dargs)
        self.rig = FloatingRig(self.sn, self.desc, world_frame=task.get('world_frame', 'world'))
        self.resetter = SceneResetter(self.sn.node, args.simulator, spec.load(task['world_task']),
                                      callback_group=self.sn.cb)
        self.client = self.resetter.client
        self.side = args.side or task.get('side', 'right')
        self.rest = {s: xyz_rpy_to_T(list(r.get('xyz', (0, 0, 0))) + list(r.get('rpy', (0, 0, 0))))
                     for s, r in task['rest'].items() if s in self.rig.sides}
        self.recorder = None
        if args.record:
            from .recorder import RecorderClient
            node = args.collection_node or f'/{self.desc.namespace}/vla_rosbag_collection'
            self.recorder = RecorderClient(self.sn, node)
        os.makedirs(args.out_dir, exist_ok=True)
        self.jsonl = os.path.join(args.out_dir, f'{args.tag}_episodes.jsonl')

    def log(self, msg: str) -> None:
        """Log at info level."""
        self.sn.logger.info(msg)

    def world_pose(self, name: str):
        """Return an entity's ground-truth world pose as a 4x4, None if unknown."""
        p = self.client.get_pose(name)
        return None if p is None else make_T(p[:3], quat_to_mat(p[3:]))

    def reset(self):
        """Place the task anew; Isaac paused (a body teleported while playing stays pinned)."""
        pause = self.client.profile.pause_teleport
        if pause and not self.client.set_paused(True):
            self.log('could not pause the simulation for the reset')
        try:
            return self.resetter.reset()
        finally:
            if pause:
                self.client.set_paused(False)

    def to_rest(self, grip='open') -> None:
        """Grip every hand, then move each to its rest pose."""
        # grip first: in Gazebo fingers moving while the hand moves fell into a
        # +-velocity-limit cycle
        for s in self.rig.sides:
            self.rig.grip(s, grip)
        for s, T in self.rest.items():
            self.rig.move_tcp(s, T, float(self.task.get('rest_duration', 2.0)), 0.02, 0.1)

    # refactor-exempt: one episode in order: reset, frames, play, score
    def episode(self, k: int) -> dict:
        """Run and score one episode; returns its record."""
        rec = {'episode': k, 'robot': self.args.robot,
               'descriptor_args': self.args.descriptor_args, 'side': self.side,
               'task': self.args.task_config}
        t0 = time.monotonic()
        self.to_rest()
        res = self.reset()
        rec['reset'] = {'ok': res.success, 'message': res.message}
        self.sn.sleep(float(self.task.get('settle_s', 1.0)))
        name = self.task['object']
        T0w = self.world_pose(name)
        T0 = self.rig.to_base(T0w) if T0w is not None else None
        if not res.success or T0 is None:
            rec.update(success=False, failure_type='reset', wall_s=round(time.monotonic() - t0, 1))
            return rec
        rec['object_start_base'] = T_to_list(T0)
        rest = self.rest[self.side]
        frames = {'base': np.eye(4), 'rest': rest,
                  'object': object_frame(T0, rest[:3, 3], self.task.get('object_frame', {}))}
        tg = self.task.get('target')
        if tg:
            # target frame: the centre of its opening (box top), x along the approach from rest
            Ttw = self.world_pose(tg['name'])
            top = None if Ttw is None else target_top(self.client, tg['name'], Ttw, tg)
            if top is None:
                rec.update(success=False, failure_type='target_unknown',
                           wall_s=round(time.monotonic() - t0, 1))
                return rec
            top_b = self.rig.to_base(top[0])
            fc = tg.get('frame', {})
            if fc.get('yaw') == 'grasp':    # the grasp orientation kept on the carry
                frames['target'] = make_T(top_b[:3, 3], frames['object'][:3, :3])
            else:
                frames['target'] = object_frame(top_b, rest[:3, 3], fc)
            # placement test: half widths less a margin, below the opening
            box_check = (top_b, top[1] - float(tg.get('margin', 0.03)))
        if self.recorder is not None:
            ok, msg = self.recorder.start()
            rec['recording'] = {'start': ok, 'message': msg}
        sc = self.task.get('score', {})
        steps = self.task['steps']

        def index(key):
            return next((i for i, st in enumerate(steps) if st.get('name') == sc.get(key)),
                        len(steps) - 1)
        k, c = index('after_step'), index('check_step')
        out = play(self.rig, self.side, steps[:k + 1], frames, self.log)
        # held = the object moved with the TCP from the grasp on (any hand, any grasp offset)
        tcp_g, obj_g = self.rig.tcp_pose(self.side), self.rig.to_base(self.world_pose(name))
        out = self.more(out, steps[k + 1:c + 1], frames)
        T1w, tcp = self.world_pose(name), self.rig.tcp_pose(self.side)   # the held check
        out = self.more(out, steps[c + 1:], frames)
        rec['steps'] = out['steps']
        lift = float(T1w[2, 3] - T0w[2, 3]) if T1w is not None else float('nan')
        # the grasp point (object_frame offset, object axes): a swing about it is no lag
        off = self.task.get('object_frame', {}).get('offset', (0, 0, 0))
        off = np.append(np.asarray(off, dtype=float), 1.0)
        lag = float('nan')
        if T1w is not None:
            moved = (self.rig.to_base(T1w) @ off)[:3] - (obj_g @ off)[:3]
            lag = float(np.linalg.norm(moved - (tcp[:3, 3] - tcp_g[:3, 3])))
        tilt = float(np.arccos(np.clip(T1w[2, 2], -1.0, 1.0))) if T1w is not None else float('nan')
        rec.update(lift_m=round(lift, 4), object_lag_m=round(lag, 4),
                   object_tilt_rad=round(tilt, 3))
        rec['success'] = bool(out['ok'] and lift >= float(sc.get('lift_min', 0.05))
                              and lag <= float(sc.get('follow_tol', 0.03)))
        rec['failure_type'] = None
        if not rec['success']:
            rec['failure_type'] = ('step:' + out['failed_step'] if out['failed_step']
                                   else 'grasp_miss' if lift < 0.01 else 'drop')
        elif tg:
            rec['place'] = self.placed(name, *box_check, tg.get('settle', {}))
            rec['success'] = rec['place']['in_target']
            if not rec['success']:
                rec['failure_type'] = 'not_at_rest' if rec['place']['inside'] else 'missed_target'
        if self.recorder is not None:
            keep = rec['success'] or self.args.keep_failures
            rec['recording'].update(self.recorder.finish(keep=keep))
        self.rig.grip(self.side, 'open')
        rec['wall_s'] = round(time.monotonic() - t0, 1)
        return rec

    def more(self, out: dict, steps: list, frames: dict) -> dict:
        """Play further steps after a successful play; the joined result."""
        if not out['ok'] or not steps:
            return out
        more = play(self.rig, self.side, steps, frames, self.log)
        return {'ok': more['ok'], 'steps': out['steps'] + more['steps'],
                'failed_step': more['failed_step']}

    def placed(self, name: str, T_top: np.ndarray, half: np.ndarray, st: dict) -> dict:
        """Wait until the object rests (or timeout); inside = its origin within the target box."""
        still_speed = float(st.get('still_speed', 0.02))
        still_time = float(st.get('still_time', 0.5))
        t0, since = self.sn.now(), None
        while self.sn.now() - t0 < float(st.get('timeout', 5.0)):
            tw = self.client.get_twist(name)
            if tw is not None and float(np.linalg.norm(tw[0])) < still_speed:
                since = self.sn.now() if since is None else since
                if self.sn.now() - since >= still_time:
                    break
            else:
                since = None
            self.sn.sleep(0.05)
        Tw = self.world_pose(name)
        # relative to the opening's centre (target axes): within the half widths, below it
        p = (np.linalg.inv(T_top) @ np.append(self.rig.to_base(Tw)[:3, 3], 1.0))[:3]
        inside = bool(np.all(np.abs(p[:2]) <= half) and p[2] < 0.0)
        at_rest = since is not None and self.sn.now() - since >= still_time
        return {'in_target': inside and at_rest, 'inside': inside, 'at_rest': at_rest,
                'object_in_target': [round(float(v), 4) for v in p],
                'settle_s': round(self.sn.now() - t0, 2)}

    def run(self) -> int:
        """Run all episodes; returns the exit code."""
        if not self.rig.wait_ready(30.0):
            self.log('rig not ready (URDF, joint states, TF or finger controllers missing)')
            return 1
        if self.recorder is not None:
            if not self.recorder.wait_ready(20.0) or not self.recorder.set_task(
                    self.args.task_name or self.task.get('label', 'task')):
                self.log('collection node not ready')
                return 2
        n_ok = 0
        for k in range(self.args.first_episode, self.args.first_episode + self.args.episodes):
            rec = self.episode(k)
            n_ok += rec['success']
            with open(self.jsonl, 'a') as f:
                f.write(json.dumps(rec) + '\n')
            self.log(f"episode {k}: success {rec['success']} lift {rec.get('lift_m')} "
                     f"failure {rec.get('failure_type')} ({rec['wall_s']} s)")
        self.to_rest()
        self.log(f'{n_ok}/{self.args.episodes} successful; log {self.jsonl}')
        return 0


def main(argv=None) -> int:
    """Parse arguments and run."""
    share = get_package_share_directory('sobits_vla_scripted')
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--robot', default='yubi_floating', help='rig descriptor id (<hand>_floating)')
    ap.add_argument('--descriptor-args', nargs='*', default=[],
                    help='descriptor args, e.g. variant:=official')
    ap.add_argument('--task-config',
                    default=os.path.join(share, 'config', 'ee_pick_tomato_can.yaml'))
    ap.add_argument('--simulator', default='auto',
                    help='auto (the one whose services are up) | mujoco | isaac | gz')
    ap.add_argument('--side', default='', help='left | right (default: the task)')
    ap.add_argument('--episodes', type=int, default=5)
    ap.add_argument('--first-episode', type=int, default=0)
    ap.add_argument('--record', action='store_true',
                    help='record via sobits_vla_rosbag_collection')
    ap.add_argument('--keep-failures', action='store_true',
                    help='record mode: keep failed episodes too')
    ap.add_argument('--collection-node', default='',
                    help='default /<namespace>/vla_rosbag_collection')
    ap.add_argument('--task-name', default='',
                    help='recording task label (default: the task label)')
    ap.add_argument('--tag', default='ee_pick')
    ap.add_argument('--out-dir', default=os.path.join(os.getcwd(), 'scripted_runs'))
    args = ap.parse_args(argv)
    with open(args.task_config) as f:
        task = yaml.safe_load(f)
    ros_util.init()
    runner = EEPickRunner(args, task)
    try:
        return runner.run()
    finally:
        runner.sn.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
