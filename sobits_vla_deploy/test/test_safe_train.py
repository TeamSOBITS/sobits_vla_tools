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

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.feature_tap import FeatureTap  # noqa: E402
from sobits_vla_deploy.safe import train  # noqa: E402
from sobits_vla_deploy.safe.monitor import SafeMonitor  # noqa: E402
import torch  # noqa: E402


def _rollouts(n=12, d=4):
    rng = np.random.default_rng(0)
    X, T, y = [], [], []
    for i in range(n):
        fail = i % 2
        k = int(rng.integers(8, 14))
        X.append((rng.normal(0, 1, (k, d)) + 2.0 * fail).astype(np.float32))
        T.append(np.arange(k) * 0.5)
        y.append(fail)
    return X, T, np.array(y)


def test_cross_validate_separates_classes():
    X, T, y = _rollouts()
    grid = np.arange(0, 6 + 1e-6, 1.0)
    names = ['r{}'.format(i) for i in range(len(y))]
    summ, oof, ok_rows = train.cross_validate(X, T, y, names, grid, 6.0, 0.2, 2)
    assert summ['n'] == 12 and summ['n_fail'] == 6
    assert summ['auc']['1.0'][0] > 0.9
    assert set(oof) == set(names) and ok_rows.shape == (6, len(grid))


def test_cv_export_calibrates_on_all_successes(tmp_path):
    X, T, y = _rollouts()
    grid = np.arange(0, 6 + 1e-6, 1.0)
    names = ['r{}'.format(i) for i in range(len(y))]
    ok_rows = train.cross_validate(X, T, y, names, grid, 6.0, 0.2, 2)[2]
    path = str(tmp_path / 'm.npz')
    assert train.export(X, T, y, grid, 0.2, path, ok_rows) == (12, 6)
    mon = SafeMonitor(path)
    th = []
    for s in np.arange(1, 7) / 7:
        mon.set_sensitivity(s)
        th.append(mon.threshold(5.0))
    assert np.all(np.diff(th) <= 0) and len(set(th)) == 6


def test_export_matches_torch_scores(tmp_path):
    X, T, y = _rollouts()
    grid = np.arange(0, 6 + 1e-6, 1.0)
    path = str(tmp_path / 'm.npz')
    train.export(X, T, y, grid, 0.2, path)
    mon = SafeMonitor(path)
    seq = [mon.step(f) for f in X[1]]
    assert seq[-1] > 0 and np.all(np.diff(seq) > 0)
    assert np.isinf(mon.threshold(0.0)) and mon.sensitivity == 0.2
    before = mon.threshold(5.0)
    mon.set_sensitivity(0.0)
    assert mon.threshold(5.0) >= before


def test_feature_tap_means_module_input():
    policy = torch.nn.Sequential()
    policy.add_module('action_out_proj', torch.nn.Linear(3, 2))
    tap = FeatureTap(policy)
    assert tap.module_path == 'action_out_proj'
    policy(torch.arange(12, dtype=torch.float32).reshape(1, 4, 3))
    assert tap.pop().tolist() == [4.5, 5.5, 6.5]
    assert tap.pop() is None
    tap.remove()


def test_feature_tap_unknown_module():
    try:
        FeatureTap(torch.nn.Sequential(), 'nope')
    except ValueError:
        return
    raise AssertionError('expected ValueError')
