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

"""Numpy-only SAFE training helpers: splits, AUC, time grid and conformal band."""

import glob
import os

import numpy as np

WARMUP_S = 2.0


def roc_auc_score(y, s):
    """Mann-Whitney AUC, positives = 1."""
    y, s = np.asarray(y), np.asarray(s)
    pos, neg = s[y == 1], s[y == 0]
    return float(((pos[:, None] > neg[None])
                  + 0.5 * (pos[:, None] == neg[None])).mean())


def stratified_folds(y, k, seed=0):
    """Return k (train, test) index pairs with class ratios kept per fold."""
    rng = np.random.default_rng(seed)
    fold = np.zeros(len(y), int)
    for c in (0, 1):
        idx = rng.permutation(np.nonzero(y == c)[0])
        fold[idx] = np.arange(len(idx)) % k
    return [(np.nonzero(fold != f)[0], np.nonzero(fold == f)[0]) for f in range(k)]


def train_test_split(idx, test_size, stratify, random_state=0):
    """Split idx into sorted (train, test), stratified on the 0/1 labels."""
    rng = np.random.default_rng(random_state)
    idx = np.asarray(idx)
    tr, te = [], []
    for c in (0, 1):
        sub = rng.permutation(idx[stratify == c])
        n = int(round(len(sub) * test_size))
        te += list(sub[:n])
        tr += list(sub[n:])
    return np.array(sorted(tr)), np.array(sorted(te))


def load_rollouts(d):
    """Read rollout_*.npz from d; label 1 = failure, rollouts under 2 steps skipped."""
    X, T, y, names = [], [], [], []
    for f in sorted(glob.glob(os.path.join(d, 'rollout_*.npz'))):
        r = np.load(f)
        if len(r['feats']) < 2:
            continue
        X.append(r['feats'].astype(np.float32))
        T.append(r['t'])
        y.append(0 if r['success'] else 1)
        names.append(os.path.basename(f))
    return X, T, np.array(y), names


def on_grid(scores, times, grid):
    """Sample each score sequence at grid times (zero-order hold, 0 before start)."""
    out = np.zeros((len(scores), len(grid)))
    for i, (s, t) in enumerate(zip(scores, times)):
        idx = np.searchsorted(t, grid, side='right') - 1
        out[i] = np.where(idx >= 0, s[np.clip(idx, 0, None)], 0.0)
    return out


def band_calibration(cal):
    """Per-time mean, std and sorted max residuals of success scores [N, grid]."""
    w = int(WARMUP_S)
    mu, sd = cal.mean(0), cal.std(0)
    sd = np.maximum(sd, 0.1 * np.median(sd[w:]) + 1e-6)
    r = np.sort(((cal[:, w:] - mu[w:]) / sd[w:]).max(1))
    return mu, sd, r


def band_at(mu, sd, r, sensitivity):
    """
    Conformal band for sensitivity (alpha) in [0, 1]; inf in warm-up.

    Returns (band, exact); exact is False when sensitivity < 1 / (n + 1)
    cannot be honoured with n calibration runs and the max residual is used.
    """
    if not 0.0 <= sensitivity <= 1.0:
        raise ValueError(f'sensitivity must be in [0, 1], got {sensitivity}')
    n = len(r)
    k = int(np.ceil((n + 1) * (1 - sensitivity) - 1e-9))
    level = -np.inf if k <= 0 else np.quantile(r, min(1.0, k / n))
    band = mu + level * sd
    band[:int(WARMUP_S)] = np.inf
    return band, k <= n


def conformal_band(cal, sensitivity):
    """Functional conformal upper band over success scores [N, grid]; inf in warm-up."""
    return band_at(*band_calibration(cal), sensitivity)[0]


def norm_stats(X, idx):
    """Per-dimension mean and std over the rollouts in idx."""
    cat = np.concatenate([X[i] for i in idx])
    return cat.mean(0), cat.std(0) + 1e-6


def first_alarm(row, band):
    """Grid indices where the score is above the band."""
    return np.nonzero(row > band)[0]


def confusion_key(failed, alarmed):
    """Return 'tp'/'fn'/'fp'/'tn' with failure as the positive class."""
    if failed:
        return 'tp' if alarmed else 'fn'
    return 'fp' if alarmed else 'tn'
