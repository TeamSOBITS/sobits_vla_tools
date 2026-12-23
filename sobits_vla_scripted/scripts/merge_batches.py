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
Merge batch LeRobot datasets (converted one batch at a time) into one dataset.

Usage (pixi gpu env, PYTHONPATH with sobits_vla_common):
  python merge_batches.py <repo_id> <out_root> <batch_root> [<batch_root> ...]
lerobot's aggregate_datasets concatenates data, videos and episode metadata in the given
order; q01..q99 are recomputed over all frames as the converter does for a one-shot run.
lerobot keeps each batch's index / episode_index stats unshifted: they are shifted by the
batch offsets and re-aggregated here, so stats.json equals a one-shot conversion's.
"""
import json
from pathlib import Path
import sys

import numpy as np
from sobits_vla_common.lerobot_adapter import aggregate_datasets, aggregate_feature_stats
from sobits_vla_common.quantile_stats import recompute_dataset_quantiles


def fix_index_stats(roots, out):
    infos = [json.loads((r / 'meta' / 'info.json').read_text()) for r in roots]
    stats = [json.loads((r / 'meta' / 'stats.json').read_text()) for r in roots]
    merged = json.loads((out / 'meta' / 'stats.json').read_text())
    offs = {'index': np.cumsum([0] + [i['total_frames'] for i in infos])[:-1],
            'episode_index': np.cumsum([0] + [i['total_episodes'] for i in infos])[:-1]}
    for key, off in offs.items():
        if key not in merged:
            continue
        shifted = []
        for st, c in zip(stats, off):
            ft = {k: np.asarray(v, dtype=float) for k, v in st[key].items()}
            for k in ft:
                if k in ('min', 'max', 'mean') or (k.startswith('q') and k[1:].isdigit()):
                    ft[k] = ft[k] + c
            shifted.append(ft)
        agg = aggregate_feature_stats(shifted)
        merged[key] = {k: np.asarray(v).tolist() for k, v in agg.items()}
    (out / 'meta' / 'stats.json').write_text(json.dumps(merged, indent=4))


def main():
    repo_id, out = sys.argv[1], Path(sys.argv[2])
    roots = [Path(p) for p in sys.argv[3:]]
    if out.exists():
        sys.exit('output exists: {}'.format(out))
    ids = [json.loads((r / 'meta' / 'info.json').read_text()).get('repo_id', r.name)
           for r in roots]
    aggregate_datasets(repo_ids=[str(i) for i in ids], aggr_repo_id=repo_id, roots=roots,
                       aggr_root=out)
    fix_index_stats(roots, out)
    recompute_dataset_quantiles(out)
    info = json.loads((out / 'meta' / 'info.json').read_text())
    print('merged {} batches: {} episodes, {} frames -> {}'.format(
        len(roots), info['total_episodes'], info['total_frames'], out))


if __name__ == '__main__':
    main()
