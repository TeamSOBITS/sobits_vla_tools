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

from sobits_vla_deploy.safe import probe  # noqa: E402


def test_auc_perfect_and_ties():
    assert probe.roc_auc_score([0, 0, 1, 1], [0.1, 0.2, 0.8, 0.9]) == 1.0
    assert probe.roc_auc_score([0, 1], [0.5, 0.5]) == 0.5


def test_stratified_folds_partition_and_balance():
    y = np.array([0] * 6 + [1] * 3)
    folds = probe.stratified_folds(y, 3)
    tests = np.concatenate([te for _, te in folds])
    assert sorted(tests) == list(range(9))
    for tr, te in folds:
        assert not set(tr) & set(te)
        assert y[te].sum() == 1


def test_train_test_split_stratified():
    idx = np.arange(8)
    y = np.array([0, 0, 0, 0, 1, 1, 1, 1])
    tr, te = probe.train_test_split(idx, 0.25, y)
    assert len(te) == 2 and y[te].sum() == 1
    assert sorted(np.concatenate([tr, te])) == list(idx)


def test_on_grid_zero_order_hold():
    out = probe.on_grid([np.array([1.0, 2.0, 3.0])], [np.array([0.5, 1.5, 2.5])],
                        np.array([0.0, 1.0, 2.0, 3.0]))
    assert out.tolist() == [[0.0, 1.0, 2.0, 3.0]]


def test_conformal_band_warmup_and_cover():
    rng = np.random.default_rng(0)
    cal = np.cumsum(rng.random((20, 10)), 1)
    band = probe.conformal_band(cal, 0.2)
    assert np.isinf(band[:int(probe.WARMUP_S)]).all()
    w = int(probe.WARMUP_S)
    covered = (cal[:, w:] <= band[w:]).all(1).mean()
    assert covered >= 0.8


def test_norm_stats():
    X = [np.array([[0.0], [2.0]]), np.array([[100.0]])]
    mu, sd = probe.norm_stats(X, [0])
    assert mu[0] == 1.0 and sd[0] == pytest.approx(1.0 + 1e-6)


def test_confusion_key():
    assert [probe.confusion_key(f, a) for f, a in
            ((1, 1), (1, 0), (0, 1), (0, 0))] == ['tp', 'fn', 'fp', 'tn']


def test_load_rollouts_skips_short(tmp_path):
    np.savez(tmp_path / 'rollout_000.npz', feats=np.zeros((3, 2)), t=np.arange(3), success=True)
    np.savez(tmp_path / 'rollout_001.npz', feats=np.zeros((1, 2)), t=np.arange(1), success=False)
    np.savez(tmp_path / 'rollout_002.npz', feats=np.ones((2, 2)), t=np.arange(2), success=False)
    X, T, y, names = probe.load_rollouts(str(tmp_path))
    assert names == ['rollout_000.npz', 'rollout_002.npz'] and y.tolist() == [0, 1]
    assert X[0].dtype == np.float32


def test_band_at_matches_conformal_band_and_is_monotonic():
    rng = np.random.default_rng(1)
    cal = np.cumsum(rng.random((15, 8)), 1)
    calib = probe.band_calibration(cal)
    assert np.array_equal(probe.band_at(*calib, 0.2)[0], probe.conformal_band(cal, 0.2))
    bands = [probe.band_at(*calib, s)[0][3] for s in (0.0, 0.05, 0.2, 0.3, 0.9)]
    assert all(a >= b for a, b in zip(bands, bands[1:]))
    assert probe.band_at(*calib, 0.1)[1] and not probe.band_at(*calib, 0.01)[1]
