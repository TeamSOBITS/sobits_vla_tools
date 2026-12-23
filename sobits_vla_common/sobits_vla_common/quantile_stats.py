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
Dataset quantile stats computed the way openpi does, with a guard for near-constant dims.

LeRobot <= 0.6.1 writes the dataset q01..q99 as the frame-weighted mean of per-episode
quantiles (lerobot #4156), so under QUANTILES normalization (pi0.5) many frames land far
outside [-1, 1]. Here every quantile comes from one histogram over all frames, as openpi
compute_norm_stats does. A dim whose q01..q99 span is below min_range takes the
per-episode envelope instead (lerobot PR #3804): min for lower, max for upper quantiles.
"""

from __future__ import annotations

import argparse
import glob
import logging
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

QUANTILE_KEYS = ('q01', 'q10', 'q50', 'q90', 'q99')
DEFAULT_KEYS = ('observation.state', 'action')
# rad / m: below this a q01..q99 span maps tiny motions to |x| >> 1.
DEFAULT_MIN_RANGE = 0.05
# Warn when a frame scales past this under the final q01/q99.
DEFAULT_CHECK_LIMIT = 5.0

_LOG = logging.getLogger(__name__)


def quantile_stats(
    values: np.ndarray, episodes: np.ndarray, min_range: float = DEFAULT_MIN_RANGE,
) -> tuple[Dict[str, np.ndarray], List[int]]:
    """Return ({q01..q99: (D,)}, dims that fell back to the per-episode envelope)."""
    from sobits_vla_common.lerobot_adapter import RunningQuantileStats, get_feature_stats

    values = np.asarray(values, dtype=np.float64).reshape(len(values), -1)
    episodes = np.asarray(episodes)
    running = RunningQuantileStats()
    running.update(values)
    full = running.get_statistics()
    out = {k: np.asarray(full[k], dtype=np.float64).copy() for k in QUANTILE_KEYS}
    narrow = np.flatnonzero(out['q99'] - out['q01'] < min_range)
    if narrow.size:
        per = [get_feature_stats(values[episodes == e], axis=0, keepdims=False)
               for e in np.unique(episodes) if np.count_nonzero(episodes == e) >= 2]
        for k in QUANTILE_KEYS:
            if k == 'q50':
                continue
            stacked = np.stack([np.asarray(p[k], dtype=np.float64) for p in per])
            env = stacked.min(0) if int(k[1:]) < 50 else stacked.max(0)
            out[k][narrow] = env[narrow]
    return out, narrow.tolist()


def normalization_report(values: np.ndarray, stats: Dict[str, np.ndarray],
                         names: Optional[Sequence[str]] = None,
                         min_range: float = DEFAULT_MIN_RANGE,
                         limit: float = DEFAULT_CHECK_LIMIT) -> dict:
    """Share of frames outside [-1, 1] under q01/q99, plus warnings for unsafe dims."""
    values = np.asarray(values, dtype=np.float64).reshape(len(values), -1)
    lo, hi = np.asarray(stats['q01']), np.asarray(stats['q99'])
    scaled = 2.0 * (values - lo) / np.maximum(hi - lo, 1e-8) - 1.0
    peak = np.abs(scaled).max(0)
    names = list(names) if names else [str(i) for i in range(values.shape[1])]
    warnings = []
    for d in range(values.shape[1]):
        if hi[d] - lo[d] < min_range:
            warnings.append(f'{names[d]}: q01..q99 span {hi[d] - lo[d]:.4g} < {min_range}')
        if peak[d] > limit:
            warnings.append(f'{names[d]}: frames scale to |{peak[d]:.1f}| > {limit}')
    return {'outside': float(((scaled < -1) | (scaled > 1)).mean()),
            'max_abs': float(peak.max()), 'warnings': warnings}


def recompute_dataset_quantiles(root: str | Path, keys: Sequence[str] = DEFAULT_KEYS,
                                min_range: float = DEFAULT_MIN_RANGE,
                                write: bool = True) -> dict:
    """Replace q01..q99 of `keys` in <root>/meta/stats.json; other stats stay as written."""
    import json

    import pandas as pd
    from sobits_vla_common.lerobot_adapter import load_stats, write_stats

    root = Path(root)
    files = sorted(glob.glob(str(root / 'data' / '*' / '*.parquet')))
    if not files:
        raise FileNotFoundError(f'no parquet files under {root / "data"}')
    features = json.loads((root / 'meta' / 'info.json').read_text())['features']
    keys = [k for k in keys if k in features]
    frames = pd.concat(pd.read_parquet(f, columns=[*keys, 'episode_index']) for f in files)
    stats = load_stats(root) or {}
    report = {}
    for key in keys:
        values = np.stack(frames[key].to_numpy())
        names = features[key].get('names')
        q, fallback = quantile_stats(values, frames['episode_index'].to_numpy(), min_range)
        stats.setdefault(key, {}).update(q)
        rep = normalization_report(values, q, names, min_range)
        rep['envelope_dims'] = [names[d] if names else d for d in fallback]
        report[key] = rep
        for w in rep['warnings']:
            _LOG.warning('%s %s', key, w)
    if write:
        write_stats(stats, root)
    return report


def main(argv: Optional[Sequence[str]] = None) -> None:
    """CLI: recompute q01..q99 of a local LeRobot dataset in place."""
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument('root', help='local dataset root (contains meta/ and data/)')
    parser.add_argument('--keys', nargs='+', default=list(DEFAULT_KEYS))
    parser.add_argument('--min-range', type=float, default=DEFAULT_MIN_RANGE)
    parser.add_argument('--dry-run', action='store_true', help='report only, keep stats.json')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    report = recompute_dataset_quantiles(args.root, args.keys, args.min_range, not args.dry_run)
    for key, rep in report.items():
        print(f'{key}: outside [-1, 1] {rep["outside"]:.2%}, max |x| {rep["max_abs"]:.2f}, '
              f'envelope dims {rep["envelope_dims"]}, {len(rep["warnings"])} warnings')
    target = Path(args.root) / 'meta' / 'stats.json'
    print('dry run, stats.json unchanged' if args.dry_run else f'wrote {target}')
