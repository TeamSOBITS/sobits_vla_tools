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
