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
Numpy-only SAFE-MLP monitor: the online half of safe/train.py.

score_t = sum_{k<=t} sigmoid(MLP((f_k - mu) / sd)) over the feature vectors
f_k of one rollout; the failure threshold at elapsed time t is a functional
conformal band calibrated on held-out successful rollouts, recomputed from
the stored calibration whenever the sensitivity changes.
"""

from typing import Any, NamedTuple, Optional

import numpy as np
from sobits_vla_deploy.safe.probe import band_at


class SafeMonitor:
    """Exported SAFE-MLP probe (safe/train.py --export) and its band."""

    def __init__(self, path: str) -> None:
        d = np.load(path)
        self.mu, self.sd = d['mu'], d['sd']
        self.w1, self.b1, self.w2, self.b2 = d['w1'], d['b1'], d['w2'], d['b2']
        self.grid, self.band = d['grid'], d['band']
        self.sensitivity = float(d['sensitivity'] if 'sensitivity' in d else d['alpha'])
        # Pre-sensitivity exports only hold the band for their training alpha.
        self.cal = (d['cal_mu'], d['cal_sd'], d['cal_r']) if 'cal_r' in d else None
        self.reset()

    def set_sensitivity(self, sensitivity: float) -> bool:
        """Recompute the band; False when clamped to the max calibration residual."""
        if self.cal is None:
            raise ValueError('monitor file has no calibration data; re-export it '
                             'with safe/train.py --export to change sensitivity')
        self.band, exact = band_at(*self.cal, float(sensitivity))
        self.sensitivity = float(sensitivity)
        return exact

    def reset(self) -> None:
        """Zero the cumulative score for a new rollout."""
        self.score = 0.0

    def step(self, feat: Any) -> float:
        """Add one feature vector's failure probability; return the new score."""
        z = (np.asarray(feat, np.float32) - self.mu) / self.sd
        h = np.maximum(z @ self.w1 + self.b1, 0.0)
        p = 1.0 / (1.0 + np.exp(-(h @ self.w2 + self.b2)))
        self.score += float(p.reshape(-1)[0])
        return self.score

    def threshold(self, t: float) -> float:
        """Band value at elapsed time t [s]; inf during warm-up."""
        i = int(np.clip(np.searchsorted(self.grid, t, side='right') - 1,
                        0, len(self.band) - 1))
        return float(self.band[i])


class Prediction(NamedTuple):
    """One publish tick of the monitor node."""

    score: float
    threshold: float
    failure: bool
    prediction: str


class SafeEpisode:
    """Episode clock and latched alarm around a SafeMonitor; `now` in seconds."""

    def __init__(self, monitor: SafeMonitor) -> None:
        self.monitor = monitor
        self._t0: Optional[float] = None
        self._alarm = False

    @property
    def playing(self) -> bool:
        """Whether an episode clock is running."""
        return self._t0 is not None

    def start(self, now: float) -> None:
        """Begin a new episode: score, clock and alarm reset."""
        self.monitor.reset()
        self._t0 = now
        self._alarm = False

    def on_status(self, started: bool, playing: bool, now: float) -> None:
        """Follow the deploy node's status: STARTED restarts, non-PLAYING stops."""
        if started:
            self.start(now)
        elif not playing:
            self._t0 = None

    def on_feature(self, feat: Any, now: float) -> None:
        """Score one feature vector; the alarm latches until the next start."""
        # Features can arrive before the STARTED status is seen.
        if self._t0 is None:
            self.start(now)
        s = self.monitor.step(feat)
        if s > self.monitor.threshold(now - self._t0):
            self._alarm = True

    def predict(self, now: float) -> Prediction:
        """Return score, threshold, alarm and 'success'/'failure'/'idle'."""
        if self.playing:
            thr = self.monitor.threshold(now - self._t0)
            label = 'failure' if self._alarm else 'success'
        else:
            thr, label = float('inf'), 'idle'
        return Prediction(float(self.monitor.score), thr, self._alarm, label)
