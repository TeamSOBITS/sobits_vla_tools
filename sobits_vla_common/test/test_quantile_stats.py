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


"""Whole-dataset quantiles, near-constant fallback and the stats.json rewrite."""

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

pd = pytest.importorskip('pandas')
pytest.importorskip('lerobot')

from sobits_vla_common.quantile_stats import (  # noqa: E402
    normalization_report, quantile_stats, recompute_dataset_quantiles,
)

RNG = np.random.default_rng(0)


def _bimodal(n=2000):
    """Two episodes far apart in dim 0; averaging their quantiles misses both tails."""
    a = RNG.normal(-9.0, 0.5, size=(n, 1))
    b = RNG.normal(9.0, 0.5, size=(n, 1))
    return np.vstack([a, b]), np.repeat([0, 1], n)


def test_quantiles_cover_all_frames_not_the_episode_average():
    x, ep = _bimodal()
    q, fallback = quantile_stats(x, ep)
    lo, hi = np.quantile(x, [0.01, 0.99])
    assert q['q01'][0] == pytest.approx(lo, abs=0.05)
    assert q['q99'][0] == pytest.approx(hi, abs=0.05)
    assert fallback == []


def test_near_constant_dim_takes_the_per_episode_envelope():
    n = 500
    still = np.zeros((2 * n, 1))
    still[n:n + 8, 0] = 0.4  # 1.6 % of episode 1 moves: above its q99, below the global one
    x = np.hstack([RNG.normal(0, 1, size=(2 * n, 1)), still])
    ep = np.repeat([0, 1], n)
    q, fallback = quantile_stats(x, ep, min_range=0.05)
    assert fallback == [1]
    assert q['q01'][1] == pytest.approx(0.0, abs=1e-6)
    assert q['q99'][1] == pytest.approx(0.4, abs=0.01)
    assert normalization_report(x, q)['max_abs'] < 1.5


def test_report_flags_tiny_spans_and_far_frames():
    x = np.array([[0.0, 0.0], [1.0, 0.001], [9.0, 0.002]])
    stats = {'q01': np.array([0.0, 0.0]), 'q99': np.array([1.0, 0.001])}
    rep = normalization_report(x, stats, names=['a', 'b'], limit=5.0)
    assert any(w.startswith('a: frames scale') for w in rep['warnings'])
    assert any(w.startswith('b: q01..q99 span') for w in rep['warnings'])
    assert rep['outside'] == pytest.approx(2 / 6)


def _write_dataset(root, x, ep):
    (root / 'meta').mkdir(parents=True)
    (root / 'data' / 'chunk-000').mkdir(parents=True)
    names = [f'j{i}' for i in range(x.shape[1])]
    feats = {k: {'dtype': 'float32', 'shape': [x.shape[1]], 'names': names}
             for k in ('observation.state', 'action')}
    (root / 'meta' / 'info.json').write_text(json.dumps({'features': feats}))
    old = {'mean': [7.0] * x.shape[1], 'q01': [-0.1] * x.shape[1], 'q99': [0.1] * x.shape[1]}
    stats = {'observation.state': old, 'action': old, 'observation.images.head': {'mean': [1]}}
    (root / 'meta' / 'stats.json').write_text(json.dumps(stats))
    frames = pd.DataFrame({'observation.state': list(x), 'action': list(x), 'episode_index': ep})
    frames.to_parquet(root / 'data' / 'chunk-000' / 'file-000.parquet')


def test_recompute_rewrites_only_the_quantiles(tmp_path):
    x, ep = _bimodal(500)
    _write_dataset(tmp_path, x, ep)
    rep = recompute_dataset_quantiles(tmp_path, write=False)
    assert json.loads((tmp_path / 'meta' / 'stats.json').read_text())['action']['q99'] == [0.1]
    assert rep['action']['outside'] < 0.05

    recompute_dataset_quantiles(tmp_path)
    stats = json.loads((tmp_path / 'meta' / 'stats.json').read_text())
    assert stats['action']['q99'][0] == pytest.approx(np.quantile(x, 0.99), abs=0.05)
    assert stats['action']['mean'] == [7.0]
    assert stats['observation.images.head'] == {'mean': [1]}
