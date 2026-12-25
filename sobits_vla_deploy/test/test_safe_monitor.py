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

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.safe.monitor import SafeEpisode, SafeMonitor  # noqa: E402


def _monitor(tmp_path, logit=0.0, band=(np.inf, np.inf, 1.0, 1.5)):
    """Write a 2-dim probe whose sigmoid output is sigmoid(logit) for any input."""
    path = str(tmp_path / 'm.npz')
    np.savez(path, mu=np.zeros(2), sd=np.ones(2), grid=np.arange(len(band), dtype=float),
             band=np.array(band), alpha=0.2, w1=np.zeros((2, 3)), b1=np.zeros(3),
             w2=np.zeros((3, 1)), b2=np.array([logit]))
    return SafeMonitor(path)


def test_step_accumulates_sigmoid(tmp_path):
    mon = _monitor(tmp_path)
    assert mon.step([1.0, -1.0]) == pytest.approx(0.5)
    assert mon.step([0.0, 0.0]) == pytest.approx(1.0)
    mon.reset()
    assert mon.score == 0.0


def test_threshold_clamps_to_grid(tmp_path):
    mon = _monitor(tmp_path)
    assert mon.threshold(-1.0) == np.inf
    assert mon.threshold(2.4) == 1.0
    assert mon.threshold(99.0) == 1.5


def test_idle_until_started(tmp_path):
    ep = SafeEpisode(_monitor(tmp_path))
    j = ep.predict(5.0)
    assert (j.prediction, j.failure, j.threshold) == ('idle', False, np.inf)


def test_alarm_latches_until_next_start(tmp_path):
    ep = SafeEpisode(_monitor(tmp_path, logit=10.0))
    ep.on_status(started=True, playing=True, now=0.0)
    for t in (0.5, 1.0, 2.5):
        ep.on_feature([0.0, 0.0], t)
    j = ep.predict(2.5)
    assert j.failure and j.prediction == 'failure' and j.threshold == 1.0
    ep.on_status(started=False, playing=True, now=3.0)
    assert ep.predict(3.0).failure
    ep.on_status(started=True, playing=True, now=10.0)
    j = ep.predict(10.0)
    assert (j.score, j.failure, j.prediction) == (0.0, False, 'success')


def test_warmup_never_alarms(tmp_path):
    ep = SafeEpisode(_monitor(tmp_path, logit=10.0))
    ep.on_status(started=True, playing=True, now=0.0)
    for t in (0.1, 0.5, 1.9):
        ep.on_feature([0.0, 0.0], t)
    assert not ep.predict(1.9).failure


def test_feature_before_status_starts_clock(tmp_path):
    ep = SafeEpisode(_monitor(tmp_path))
    ep.on_feature([0.0, 0.0], 4.0)
    assert ep.playing and ep.predict(4.0).prediction == 'success'


def test_stop_goes_idle(tmp_path):
    ep = SafeEpisode(_monitor(tmp_path))
    ep.on_status(started=True, playing=True, now=0.0)
    ep.on_status(started=False, playing=False, now=1.0)
    assert not ep.playing and ep.predict(1.0).prediction == 'idle'


def _calibrated(tmp_path, n=4):
    """Monitor with n calibration residuals 1..n on a flat 5 s grid."""
    path = str(tmp_path / 'c.npz')
    np.savez(path, mu=np.zeros(2), sd=np.ones(2), grid=np.arange(5.0),
             band=np.full(5, 7.0), sensitivity=0.2, cal_mu=np.ones(5),
             cal_sd=np.ones(5), cal_r=np.arange(1.0, n + 1), w1=np.zeros((2, 3)),
             b1=np.zeros(3), w2=np.zeros((3, 1)), b2=np.zeros(1))
    return SafeMonitor(path)


def test_sensitivity_recomputes_band(tmp_path):
    mon = _calibrated(tmp_path)
    assert mon.set_sensitivity(0.2) and mon.threshold(3.0) == pytest.approx(1.0 + 4.0)
    assert mon.set_sensitivity(0.6) and mon.threshold(3.0) == pytest.approx(1.0 + 2.5)
    assert np.isinf(mon.threshold(0.0)) and mon.sensitivity == 0.6


def test_sensitivity_monotonic(tmp_path):
    mon = _calibrated(tmp_path)
    thr = []
    for s in np.linspace(0.0, 1.0, 21):
        mon.set_sensitivity(s)
        thr.append(mon.threshold(4.0))
    assert np.all(np.diff(thr) <= 0) and thr[-1] == -np.inf


def test_small_calibration_clamps_to_max(tmp_path):
    mon = _calibrated(tmp_path, n=3)
    assert not mon.set_sensitivity(0.2)
    assert mon.threshold(2.0) == pytest.approx(1.0 + 3.0)
    assert mon.set_sensitivity(0.25)


def test_sensitivity_out_of_range_rejected(tmp_path):
    mon = _calibrated(tmp_path)
    mon.set_sensitivity(0.3)
    band = mon.band.copy()
    for bad in (-0.1, 1.5):
        with pytest.raises(ValueError):
            mon.set_sensitivity(bad)
    assert np.array_equal(mon.band, band) and mon.sensitivity == 0.3


def test_old_file_keeps_band_and_refuses_change(tmp_path):
    mon = _monitor(tmp_path)
    assert mon.cal is None and mon.sensitivity == 0.2
    with pytest.raises(ValueError, match='re-export'):
        mon.set_sensitivity(0.1)
