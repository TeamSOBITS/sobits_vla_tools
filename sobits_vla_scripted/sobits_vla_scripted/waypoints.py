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
Waypoint player: one side's TCP poses and grip from a list of steps (task YAML), any FloatingRig.

A step (every key optional):
  name                  label in the log
  frame                 base | rest | object | current: the pose is xyz / rpy in that frame
                        (current: xyz added in base axes to the last target, rpy in its own axes);
                        no frame = no move
  xyz, rpy              [m], [rad] (fixed-axis roll, pitch, yaw)
  duration              move time [s, sim] (default 2.0)
  tol_pos, tol_rot      [m], [rad] the move counts as reached within (default 0.01, 0.05)
  settle_s              how long to wait for that (default 1.0)
  required              a move outside tolerance ends the play (default false: logged, goes on)
  grip, grip_duration   a state of the hand (open, close, ...) or a fraction (1 open .. 0 close),
                        after the move
  grip_first            grip before the move instead
  wait                  hold [s, sim] at the end of the step
TCP frame of every hand (UMI convention, hand-owned): x along the approach, y the closing axis.
"""

from __future__ import annotations

from typing import Dict, List, Optional

import numpy as np

from .transforms import rpy_to_mat, xyz_rpy_to_T


def step_pose(step: dict, frames: Dict[str, np.ndarray],
              current: Optional[np.ndarray]) -> Optional[np.ndarray]:
    """Return the step's TCP target in base_frame, None when the step does not move."""
    frame = step.get('frame')
    if frame is None:
        return None
    xyz = list(step.get('xyz', (0.0, 0.0, 0.0)))
    rpy = list(step.get('rpy', (0.0, 0.0, 0.0)))
    if frame == 'current':
        T = current.copy()
        T[:3, 3] += np.asarray(xyz, dtype=float)
        T[:3, :3] = T[:3, :3] @ rpy_to_mat(*rpy)
        return T
    if frame not in frames:
        raise KeyError(f"step {step.get('name')!r}: unknown frame {frame!r} "
                       f'(known: {sorted(frames)} + current)')
    return frames[frame] @ xyz_rpy_to_T(xyz + rpy)


def play(rig, side: str, steps: List[dict], frames: Dict[str, np.ndarray], log=None) -> dict:
    """Run the steps on one side; returns {ok, steps: [per-step result], failed_step}."""
    out, sn = [], rig.sn
    for k, step in enumerate(steps):
        name = step.get('name', f'step{k}')
        res = {'name': name}
        if step.get('grip') is not None and step.get('grip_first'):
            res['grip'] = rig.grip(side, step['grip'], step.get('grip_duration'))
        T = step_pose(step, frames, rig.last_target(side))
        if T is not None:
            res['move'] = rig.move_tcp(
                side, T, float(step.get('duration', 2.0)), float(step.get('tol_pos', 0.01)),
                float(step.get('tol_rot', 0.05)), float(step.get('settle_s', 1.0)))
        if step.get('grip') is not None and not step.get('grip_first'):
            res['grip'] = rig.grip(side, step['grip'], step.get('grip_duration'))
        if step.get('wait'):
            sn.sleep(float(step['wait']))
        out.append(res)
        if log:
            log(f'{side} {name}: {res}')
        if T is not None and step.get('required') and not res['move']['ok']:
            return {'ok': False, 'steps': out, 'failed_step': name}
    return {'ok': True, 'steps': out, 'failed_step': None}
