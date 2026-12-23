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

"""Background collision check of the measured robot state against the planning scene."""

from __future__ import annotations

import threading
from typing import Callable, Dict, Optional, Sequence


class ValidityMonitor:
    """
    Calls check_state_validity on the clamped measured state at a fixed sim-time rate.

    Invalid samples are tagged with the current phase; contacts that involve one of
    the watched obstacle ids count as collisions. base_fn, if given, supplies the planar
    base joint (x, y, yaw in the planning frame) instead of move_group's TF-based one.
    """

    def __init__(self, sn, moveit, group: str, watched: Sequence[str], period: float = 0.1,
                 base_fn: Optional[Callable[[], tuple]] = None, padding: float = 0.0,
                 trace_fn: Optional[Callable[[], tuple]] = None,
                 lock: Optional[threading.Lock] = None):
        self.sn, self.mc, self.group, self.base_fn = sn, moveit, group, base_fn
        # lock: held by the owner while it re-places the scene; one sample = base + check under it.
        self.lock = lock or threading.Lock()
        self.padding = padding
        # trace_fn -> (world x, y, yaw); with it every sample's joints + world base are kept.
        self.trace_fn, self.trace = trace_fn, []
        self.max_depth: Dict[str, float] = {}
        self.watched = set(watched)
        self.period = period
        self.phase = 'start'
        self.samples = 0
        self.invalid: list = []
        self.pairs: Dict[str, int] = {}
        self.near = 0
        self.nonfinite = 0
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        from .moveit_client import NonFiniteState
        while not self._stop.is_set():
            try:
                with self.lock:
                    # Ground-truth base in the scene's frame; move_group's own base pose is odom.
                    state = self.mc.current_state(
                        base=self.base_fn() if self.base_fn is not None else None)
                    res = self.mc.check_validity(self.group, state)
            except NonFiniteState:
                self.nonfinite += 1
                self.sn.sleep(self.period)
                continue
            if self.trace_fn is not None:
                self.trace.append({'t': round(self.sn.now(), 3), 'phase': self.phase,
                                   'world_base': [round(float(v), 5) for v in self.trace_fn()],
                                   'joints': {k: round(float(v), 5)
                                              for k, v in self.mc.joints().items()}})
            if res is not None:
                self.samples += 1
                if not res.valid:
                    # Depth beyond the planning padding is a real overlap; inside it, a near miss.
                    deep = {}
                    for c in res.contacts:
                        p = '|'.join(sorted((c.contact_body_1, c.contact_body_2)))
                        deep[p] = max(deep.get(p, 0.0), float(c.depth))
                        self.max_depth[p] = max(self.max_depth.get(p, 0.0), float(c.depth))
                    pairs = sorted(p for p, d in deep.items() if d > self.padding)
                    if not pairs:
                        self.near += 1
                        self.sn.sleep(self.period)
                        continue
                    self.invalid.append((self.phase, pairs))
                    for p in pairs:
                        self.pairs[p] = self.pairs.get(p, 0) + 1
            self.sn.sleep(self.period)

    def stop(self) -> dict:
        self._stop.set()
        self._t.join(3.0)
        per_phase: Dict[str, int] = {}
        hits = 0
        for phase, pairs in self.invalid:
            per_phase[phase] = per_phase.get(phase, 0) + 1
            if any(set(p.split('|')) & self.watched for p in pairs):
                hits += 1
        out = {'trace': self.trace} if self.trace_fn is not None else {}
        return {**out, 'samples': self.samples, 'invalid': len(self.invalid),
                'invalid_per_phase': per_phase, 'pairs': self.pairs,
                'obstacle_contacts': hits, 'padding': self.padding,
                'near_misses_within_padding': self.near, 'nonfinite_samples': self.nonfinite,
                'max_depth': {p: round(d, 4) for p, d in self.max_depth.items()}}
