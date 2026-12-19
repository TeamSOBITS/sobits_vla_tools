#!/usr/bin/env python3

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
Reachability of can poses on the shelf boards with the task's own base-goal search.

Per (level, y) row, x is walked outward from the board centre in 0.05 m steps and stops at
the first unreachable point in each direction. Reachable points become cells for sampling.
A point counts when base goal, pregrasp/grasp IK, approach and (task grasp.check_lift) the
post-grasp lift (can attached, open and closed hand, hand-support contact as the task allows)
all plan collision-free.
Usage (container, stack up):
  reach_probe.py --robot-config R.yaml --task-config T.yaml[,overlay.yaml] --out cells.yaml
      [--levels Z ...] [--x-range LO HI MID] [--y-edges Y0 Y1 ...] [--step S]
      [--prefilter-azimuth DEG ...] [--single LEVEL X Y] [--cells cells.yaml] [--basic-checks]
  --cells: re-check every cell of an existing cells file at its centre
  --basic-checks: no retreat / carry / duration checks (the task enables them)
  reach_probe.py --recell probe.yaml out.yaml   (cells from rows, no ROS)
Defaults are the rcw26 shelf in rcw2026_arena (SOBIT HOME's probe, 2026-11-13).
With --single only that one cell is probed (hand check). Board tops: scripts/shelf_boards.py.
Cost control: per base candidate a cheap prefilter (collision-aware IK of PRE_AZ variants only)
runs before the full variant/approach/lift check; base_free results are cached per base goal;
a cell over BUDGET_S (or the task search_budget_s) wall seconds counts as unreachable
('budget'); a board whose first
BOARD_EXIT centre cells all fail is skipped, with one diagnosed cell (no IK vs collision).
The prefilter makes the probe conservative: a cell reachable only through other variants is lost.
A budget-cut cell is retried once with RETRY_FACTOR x budget (reason suffix '_retried').
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
from sobits_vla_scripted import ros_util
from sobits_vla_scripted.base_drive import ChassisPose, make_driver
from sobits_vla_scripted.moveit_client import MoveItClient
from sobits_vla_scripted.pick_place_task import PickPlaceTask
from sobits_vla_scripted.robot_io import RobotIO
from sobits_vla_scripted.run_pick import entities, load_yaml, start_posture
from sobits_vla_scripted.scene import make_scene
from sobits_vla_scripted.transforms import make_T
from tf2_ros import Buffer, TransformListener
import yaml

# Board tops: 0.72/1.059/1.38 as sampled before; the rest from the glb (shelf_boards.py).
# Proven boards first, then the likely new ones, bottom and top last.
LEVELS = [0.720, 1.059, 1.380, 0.433, 1.656, 0.093, 2.019]
Y_EDGES = [0.2675, 0.2943, 0.3210, 0.3478, 0.3745]     # four bands, each probed at its centre
Y_BANDS = [(round((a + b) / 2, 4), (a, b)) for a, b in zip(Y_EDGES, Y_EDGES[1:])]
X_LO, X_HI, STEP, X_MID = -4.0555, -3.2525, 0.05, -3.65
BUDGET_S = 35.0                     # [s] wall per cell
BOARD_EXIT = 3                      # failed centre cells (different y) that end a board
PRE_AZ = (0.0, -30.0)               # prefilter azimuths [deg] (tilt 0, roll up)
RETRY_FACTOR = 2.0                  # budget factor for the one retry of a budget-cut cell


class Budget(Exception):
    pass


def row_cells(level, band, ok_x):
    """Cells around reachable x; the outermost stop at the last probed point (no extrapolation)."""
    out, xs = [], sorted(ok_x)
    for x in xs:
        lo = x if x == xs[0] else max(X_LO, x - STEP / 2)
        hi = x if x == xs[-1] else min(X_HI, x + STEP / 2)
        if hi > lo:
            r = ok_x[x]
            out.append({'level': level, 'x': [round(lo, 4), round(hi, 4)], 'y': list(band),
                        'group': r[4], 'lift': r[5]})
    return out


def dump(path, cells, rows, partial, extra):
    with open(path, 'w') as f:
        f.write('# Reachable can cells from scripts/reach_probe.py (walls, lateral offsets, yaw\n'
                '# alternatives, padding, approach and lift checks on). Generated, do not edit.\n'
                '# probe rows: level, x, y, ok, group, lift, base offset, yaw alt deg, seconds,\n'
                '# reason (ok | no_candidate | budget, + _retried after the 2x-budget retry)\n')
        yaml.safe_dump(dict({'complete': not partial, 'cells': cells}, **extra, probe=rows), f,
                       default_flow_style=None, sort_keys=False)


def diagnose(task, mc, tc, T_obj):
    """
    Diagnose one cell at its nominal base goal.

    Base free?, nominal-variant IK per (group, lift) with / without collisions, and the
    per-step rejection counts of the full variant search there.
    """
    goal = task.base_goal(T_obj)
    out = {'base_goal_free': bool(task.base_free(goal))}
    pb = task.plan_base(goal)
    v = task.variants(T_obj, goal)[0]
    z = float(v.grasp_T[2, 3])
    for gr, seed, fixed in task.ik_configs(z):
        coll = mc.compute_ik(gr, task.tcp, task.stamped(v.pregrasp_T), seed=seed or None,
                             avoid_collisions=True, timeout_s=0.1, base=pb)
        free = mc.compute_ik(gr, task.tcp, task.stamped(v.pregrasp_T), seed=seed or None,
                             avoid_collisions=False, timeout_s=0.1, base=pb)
        d = {'ik_collision_free': coll is not None, 'ik_ignoring_collisions': free is not None}
        if coll is None and free is not None:
            res = mc.check_validity('', mc.current_state(free, pb))
            d['contacts'] = sorted({'{}|{}'.format(c.contact_body_1, c.contact_body_2)
                                    for c in res.contacts})[:8]
        lj = task.rc['arm'].get('lift', {}).get('joint')
        out['{}@{}'.format(gr, fixed.get(lj, 'free') if lj else 'no_lift')] = d
    task.rejects.clear()
    sel = task.select_variant(T_obj, goal, base=goal, timeout=0.1)
    out['full_search_at_nominal_goal'] = {'ok': sel is not None, 'rejects': dict(task.rejects)}
    ds = [d for d in out.values() if isinstance(d, dict)]
    out['reason'] = ('base collision' if not out['base_goal_free'] else
                     'pregrasp IK ok: grasp/approach/lift or other candidates failed'
                     if any(d['ik_collision_free'] for d in ds) else
                     'collision' if any(d['ik_ignoring_collisions'] for d in ds)
                     else 'no IK (out of reach)')
    return out


def recheck_cells(task, tc, mc, cells_in, out_path, feasible, deadline, basic):
    """Probe every cell of a cells file at its centre; keep the reachable ones (same format)."""
    src_name = os.path.basename(cells_in)   # provenance only: no machine paths in the output
    src = yaml.safe_load(open(cells_in))
    shape = tc['object']['shape']
    kept, removed, rows = [], [], []
    for c in src['cells']:
        x, y = sum(c['x']) / 2.0, sum(c['y']) / 2.0
        T_obj = make_T((x, y, c['level'] + 0.003))
        Tc = T_obj.copy()
        Tc[2, 3] += shape['height'] / 2
        task.ps.add_cylinder(task.obj, shape['height'], shape['radius'], task.to_plan(Tc))
        t0 = time.time()
        reason = 'ok'
        for k in range(2):
            f = RETRY_FACTOR if k else 1.0
            spec = dict(tc['base_approach'], search_budget_s=f * float(
                tc['base_approach'].get('search_budget_s', BUDGET_S)))
            deadline[0] = time.time() + f * BUDGET_S
            reason = 'ok'
            try:
                goal, v, idx, tried = task.search_base(
                    T_obj, spec, 'object_in_base', lambda g, to, T=T_obj: feasible(T, g, to))
            except Budget:
                v, tried, reason = None, [], 'budget'
            if v is None and reason == 'ok':
                reason = ('budget' if any(t and t[0] == 'budget' for t in tried)
                          else 'no_candidate')
            if reason != 'budget':
                break
        if k:
            reason += '_retried'
        lb = task.last_base or {}
        row = [c['level'], round(x, 4), round(y, 4), v is not None, round(v.lift, 3)
               if v is not None and v.lift is not None else None,
               lb.get('offset') if v is not None else None,
               lb.get('yaw_alt_deg') if v is not None else None, round(time.time() - t0, 1),
               reason]
        rows.append(row)
        print(row, flush=True)
        if v is not None:
            kept.append(dict(c, lift=row[4]))
        else:
            removed.append(dict(c, reason=reason))
        with open(out_path, 'w') as f:
            f.write('# Re-check of {} with the current task (reach_probe.py --cells{}).\n'.format(
                src_name, ' --basic-checks' if basic else ''))
            yaml.safe_dump({'complete': len(rows) == len(src['cells']), 'cells': kept,
                            'removed_cells': removed, 'source_cells_file': src_name,
                            'recheck': rows}, f, default_flow_style=None, sort_keys=False)
    print('kept', len(kept), 'removed', len(removed))
    task.ps.clear(task.object_ids())
    task.apply_padding(False)


def recell(src, out_path):
    """Rebuild the cells of a finished probe file from its rows (no ROS)."""
    d = yaml.safe_load(open(src))
    bands = {round((a + b) / 2, 4): (a, b) for a, b in d['settings']['y_bands']}
    rows, cells = d.pop('probe'), []
    for level in d['settings']['levels']:
        for yc, band in bands.items():
            ok_x = {r[1]: r for r in rows if r[0] == level and r[2] == yc and r[3]}
            cells += row_cells(level, band, ok_x)
    extra = {k: v for k, v in d.items() if k not in ('complete', 'cells')}
    dump(out_path, cells, rows, not d['complete'], extra)
    print('cells', len(cells))


# refactor-exempt: CLI, ROS setup and the board / row walk with its budget and exits
def main():
    global LEVELS, Y_EDGES, Y_BANDS, X_LO, X_HI, STEP, X_MID, PRE_AZ
    if sys.argv[1] == '--recell':
        return recell(sys.argv[2], sys.argv[3])
    ap = argparse.ArgumentParser()
    ap.add_argument('--robot-config', required=True)
    ap.add_argument('--task-config', required=True, help='comma list: base, then overlays')
    ap.add_argument('--out', required=True)
    ap.add_argument('--levels', type=float, nargs='+', default=LEVELS)
    ap.add_argument('--x-range', type=float, nargs=3, metavar=('LO', 'HI', 'MID'),
                    default=[X_LO, X_HI, X_MID])
    ap.add_argument('--y-edges', type=float, nargs='+', default=Y_EDGES)
    ap.add_argument('--step', type=float, default=STEP)
    ap.add_argument('--prefilter-azimuth', type=float, nargs='+', default=list(PRE_AZ))
    ap.add_argument('--single', type=float, nargs=3, metavar=('LEVEL', 'X', 'Y'))
    ap.add_argument('--cells', help='re-check this cells file instead of walking x')
    ap.add_argument('--basic-checks', action='store_true')
    a = ap.parse_args()
    LEVELS, Y_EDGES, STEP, PRE_AZ = a.levels, a.y_edges, a.step, tuple(a.prefilter_azimuth)
    X_LO, X_HI, X_MID = a.x_range
    Y_BANDS = [(round((p + q) / 2, 4), (p, q)) for p, q in zip(Y_EDGES, Y_EDGES[1:])]
    basic, cells_in, out_path = a.basic_checks, a.cells, a.out
    rclpy.init()
    sn = ros_util.SpinningNode('reach_probe')
    rc, tc = load_yaml(a.robot_config), load_yaml(a.task_config)
    if basic:
        # Cell test without the retreat / carry / duration checks of the task (v5 behaviour).
        tc['grasp'].update(check_retreat=False, check_carry=False, approach_margin_s=-1e9)
    mc = MoveItClient(sn, rc['moveit'])
    mc.wait_ready(30)
    io = RobotIO(sn, rc, mc)
    sim = make_scene(sn, dict(rc['sim'], entities=entities(rc, tc)))
    cp = ChassisPose(sn, dict(rc['base']['chassis_pose'], ref_file=''),
                     lambda: sim.get_pose(rc['base']['chassis_pose'].get(
                         'entity', rc['sim']['robot_entity'])))
    cp.ref = sim.get_pose(rc['sim']['robot_entity'])
    tf = Buffer()
    TransformListener(tf, sn.node, spin_thread=False)
    task = PickPlaceTask(sn, mc, io, sim, tf, rc, tc, make_driver(sn, cp.pose, rc['base'], mc))
    t0 = time.time()
    while not cp.ready() and time.time() - t0 < 15.0:
        time.sleep(0.1)
    io.move_many(start_posture(rc, tc), tol=0.03)
    io.grip(1.0, duration=0.4)       # the reset opens the hand; a closed hand blocks pregrasp IK
    if not sim.exists(task.obj):
        from sobits_vla_scripted.transforms import xyz_rpy_to_T
        sim.spawn(task.obj, xyz_rpy_to_T(tc['object']['pose']))
        sn.sleep(1.0)
    task.build_scene()
    shape = tc['object']['shape']
    deadline = [0.0]
    free_cache = {}
    base_free = task.base_free

    def cached_free(goal):
        # Same world base goal (e.g. same x, y band on another board): same answer.
        key = (round(float(goal[0, 3]), 3), round(float(goal[1, 3]), 3),
               round(float(np.arctan2(goal[1, 0], goal[0, 0])), 3))
        if key not in free_cache:
            free_cache[key] = base_free(goal)
        return free_cache[key]
    task.base_free = cached_free

    def prefilter(T_obj, goal, to):
        pb = task.plan_base(goal)
        vs = [v for v in task.variants(T_obj, goal)
              if v.azimuth_deg in PRE_AZ and v.tilt_deg == 0.0 and v.roll == 'up']
        z = float(vs[0].grasp_T[2, 3])
        for gr, seed, _ in task.ik_configs(z):
            for v in vs:
                if mc.compute_ik(gr, task.tcp, task.stamped(v.pregrasp_T), seed=seed or None,
                                 avoid_collisions=True, timeout_s=to, base=pb) is not None:
                    return True
        return False

    def feasible(T_obj, goal, to):
        if time.time() > deadline[0]:
            raise Budget()
        if not prefilter(T_obj, goal, to):
            return None
        return task.select_variant(T_obj, goal, base=goal, timeout=to)

    if cells_in is not None:
        return recheck_cells(task, tc, mc, cells_in, out_path, feasible, deadline, basic)
    xs = [round(X_MID + k * STEP, 3) for k in range(-10, 11)
          if X_LO <= X_MID + k * STEP <= X_HI]
    levels, bands, x_mid = LEVELS, Y_BANDS, X_MID
    single = a.single is not None
    if single:
        one = list(a.single)
        levels, xs, x_mid, bands = [one[0]], [one[1]], one[1], [(one[2], (one[2], one[2]))]
        res = mc.check_validity()
        print('measured state valid:', res.valid if res else None, flush=True)
        task.debug_checks = True
    cells, rows = [], []
    extra = {'settings': {'budget_s': BUDGET_S, 'retry_factor': RETRY_FACTOR,
                          'motion_checks': 'basic' if basic else 'task',
                          'lift_mode': rc['arm'].get('lift', {}).get('mode', 'seeded'),
                          'board_exit': BOARD_EXIT,
                          'prefilter_azimuth_deg': list(PRE_AZ), 'levels': LEVELS,
                          'y_bands': [list(b[1]) for b in Y_BANDS]},
             'unreachable_boards': {}}
    for level in levels:
        centre_fail, centre_ok = 0, False
        for yc, (y0, y1) in bands:
            if not centre_ok and centre_fail >= BOARD_EXIT:
                break
            ok_x = {}
            for direction in (-1, 1):
                ordered = sorted((x for x in xs if (x - x_mid) * direction >= 0),
                                 key=lambda x: abs(x - x_mid))
                for x in ordered:
                    if direction == 1 and x == x_mid:
                        continue
                    T_obj = make_T((x, yc, level + 0.003))
                    Tc = T_obj.copy()
                    Tc[2, 3] += shape['height'] / 2
                    task.ps.add_cylinder(task.obj, shape['height'], shape['radius'],
                                         task.to_plan(Tc))
                    t0 = time.time()
                    task.rejects.clear()
                    for k in range(2):
                        # A cell cut by the budget is retried once with RETRY_FACTOR x budget.
                        f = RETRY_FACTOR if k else 1.0
                        spec = dict(tc['base_approach'], search_budget_s=f * float(
                            tc['base_approach'].get('search_budget_s', BUDGET_S)))
                        deadline[0] = time.time() + f * BUDGET_S
                        reason = 'ok'
                        try:
                            goal, v, idx, tried = task.search_base(
                                T_obj, spec, 'object_in_base',
                                lambda g, to, T=T_obj: feasible(T, g, to))
                        except Budget:
                            v, tried, reason = None, [], 'budget'
                        ok = v is not None
                        if not ok and reason == 'ok':
                            reason = 'budget' if any(t and t[0] == 'budget' for t in tried) \
                                else 'no_candidate'
                        if reason != 'budget':
                            break
                    if k:
                        reason += '_retried'
                    lb = task.last_base or {}
                    rows.append([level, x, yc, ok, v.group if ok else None,
                                 round(v.lift, 3) if ok and v.lift is not None else None,
                                 lb.get('offset') if ok else None,
                                 lb.get('yaw_alt_deg') if ok else None,
                                 round(time.time() - t0, 1), reason])
                    print(rows[-1], flush=True)
                    if single:
                        print('variant', v.describe() if ok else None,
                              'approach', getattr(v, 'approach_fraction', None),
                              'lift', getattr(v, 'lift_fraction', None), flush=True)
                        print('rejects', tried, flush=True)
                        print('step_rejects', dict(task.rejects), flush=True)
                        print('last_retreat_fail', getattr(task, 'last_retreat_fail', None),
                              flush=True)
                    if x == x_mid:
                        centre_ok |= ok
                        centre_fail += not ok
                        if not ok and str(level) not in extra['unreachable_boards']:
                            d = diagnose(task, mc, tc, T_obj)
                            d['cell'] = [level, x, yc]
                            extra['unreachable_boards'][str(level)] = d
                            print('diagnosis', d, flush=True)
                    dump(out_path, cells, rows, True, extra)
                    if not ok:
                        break
                    ok_x[x] = rows[-1]
                if direction == -1 and x_mid not in ok_x:
                    break                   # centre unreachable: skip the other side
            cells += row_cells(level, (y0, y1), ok_x)
        if centre_ok:
            extra['unreachable_boards'].pop(str(level), None)   # only some centre cells failed
    task.ps.clear(task.object_ids())
    task.apply_padding(False)
    dump(out_path, cells, rows, False, extra)
    print('cells', len(cells))
    sn.shutdown()


if __name__ == '__main__':
    main()
