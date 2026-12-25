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
Train the SAFE-MLP failure probe on eval rollouts and export a monitor.

usage: python -m sobits_vla_deploy.safe.train <rollout dir> [--secs 30]
       [--sensitivity 0.2] [--folds 5] [--calibration cv|split]
       [--export safe_monitor.npz]

Each rollout_*.npz holds feats [T, D], t [T] (s since PLAY) and success.
Cross-validation results go to <rollout dir>/safe_cv.json beside the input.
--sensitivity (the conformal alpha) only sets the CV report and the band
stored as default; the export keeps the calibration so the monitor can
recompute the band for any sensitivity at runtime.
--calibration cv (default) fits the exported probe on all rollouts and
calibrates the band on every success's out-of-fold CV score (CV+ /
cross-conformal style, slightly conservative), so sensitivity resolution is
1/(n_successes+1); split fits on 75% and calibrates on the held-out 25%.
Ported from the airoa safe-vla probe (SAFE-MLP + functional conformal band).
"""

import argparse
import json
import os

import numpy as np
from sobits_vla_deploy.safe.probe import (
    band_at, band_calibration, confusion_key, first_alarm, load_rollouts, norm_stats,
    on_grid, roc_auc_score, stratified_folds, train_test_split,
)
import torch

AUC_FRACTIONS = (0.25, 0.5, 0.75, 1.0)


def pad(seqs):
    """Stack variable-length [T, D] sequences into zero-padded x and mask."""
    n, d = max(len(s) for s in seqs), seqs[0].shape[1]
    x = np.zeros((len(seqs), n, d), np.float32)
    m = np.zeros((len(seqs), n), np.float32)
    for i, s in enumerate(seqs):
        x[i, :len(s)], m[i, :len(s)] = s, 1
    return torch.from_numpy(x), torch.from_numpy(m)


class MLP(torch.nn.Module):
    """Per-step failure probability, cumulated over time."""

    def __init__(self, d, h=256):
        super().__init__()
        self.net = torch.nn.Sequential(
            torch.nn.Linear(d, h), torch.nn.ReLU(), torch.nn.Linear(h, 1))

    def forward(self, x):
        """Map [B, T, D] features to a cumulative score [B, T]."""
        return torch.cumsum(torch.sigmoid(self.net(x)).squeeze(-1), dim=1)


def fit(X, y, epochs=300, lr=1e-3, wd=1e-3, seed=0):
    """Train an MLP with the class-balanced SAFE cumulative loss."""
    torch.manual_seed(seed)
    x, m = pad(X)
    yt = torch.tensor(y, dtype=torch.float32)
    w = torch.where(yt > 0, 0.5 / max(yt.mean(), 1e-3),
                    0.5 / max(1 - yt.mean(), 1e-3))
    model = MLP(x.shape[-1])
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=wd)
    steps, n = torch.cumsum(m, 1), m.sum(1)
    for _ in range(epochs):
        s = model(x)
        per_step = yt[:, None] * (steps - s) + (1 - yt[:, None]) * s
        loss = (w * ((per_step * m).sum(1) / n ** 2)).sum() / w.sum()
        opt.zero_grad()
        loss.backward()
        opt.step()
    model.eval()
    return model


def score(model, X):
    """Cumulative score per rollout, unpadded."""
    with torch.no_grad():
        out = model(pad(X)[0]).numpy()
    return [o[:len(s)] for o, s in zip(out, X)]


def _fit_with_band(X, T, y, fit_idx, cal_idx, grid, sensitivity, seed=0, oof_ok=None):
    """Normalize on fit_idx, train, calibrate on successes in cal_idx (or oof_ok)."""
    mu, sd = norm_stats(X, fit_idx)
    Z = [(x - mu) / sd for x in X]
    model = fit([Z[i] for i in fit_idx], y[fit_idx], seed=seed)
    ok = [i for i in cal_idx if y[i] == 0]
    if oof_ok is None:
        oof_ok = on_grid(score(model, [Z[i] for i in ok]), [T[i] for i in ok], grid)
    cal = band_calibration(oof_ok)
    return model, Z, mu, sd, cal, band_at(*cal, sensitivity)[0]


def _summary(y, res, sensitivity):
    return {
        'n': int(len(y)), 'n_fail': int(y.sum()),
        'auc': {str(fr): [float(np.mean(v)), float(np.std(v))] if v else None
                for fr, v in res['auc'].items()},
        'tpr': res['tp'] / max(res['tp'] + res['fn'], 1),
        'fpr': res['fp'] / max(res['fp'] + res['tn'], 1),
        'mean_detect_s': float(np.mean(res['t_det'])) if res['t_det'] else None,
        'sensitivity': sensitivity,
    }


def cross_validate(X, T, y, names, grid, secs, sensitivity, folds):
    """Out-of-fold AUC at AUC_FRACTIONS of secs, alarm rates and per-rollout traces."""
    res = {'auc': {f: [] for f in AUC_FRACTIONS},
           'tp': 0, 'fn': 0, 'fp': 0, 'tn': 0, 't_det': []}
    oof, ok_rows = {}, []
    for k, (tr, te) in enumerate(stratified_folds(y, folds)):
        ft, cal = train_test_split(tr, test_size=0.25, stratify=y[tr], random_state=k)
        model, Z, _, _, _, band = _fit_with_band(
            X, T, y, ft, cal, grid, sensitivity, seed=k)
        s_te = score(model, [Z[i] for i in te])
        g = on_grid(s_te, [T[i] for i in te], grid)
        if len(set(y[te])) > 1:
            for fr in AUC_FRACTIONS:
                col = min(int(round(fr * secs)), len(grid) - 1)
                res['auc'][fr].append(roc_auc_score(y[te], g[:, col]))
        for i, row, sc in zip(te, g, s_te):
            hit = first_alarm(row, band)
            res[confusion_key(y[i], len(hit))] += 1
            if y[i] == 0:
                ok_rows.append(row)
            if y[i] and len(hit):
                res['t_det'].append(float(grid[hit[0]]))
            oof[names[i]] = {'success': bool(y[i] == 0), 't': T[i].tolist(),
                             'score': sc.tolist(), 'band': band.tolist(),
                             'alarm': bool(len(hit))}
    return _summary(y, res, sensitivity), oof, np.array(ok_rows)


def export(X, T, y, grid, sensitivity, path, oof_ok=None):
    """
    Fit the probe and save the npz.

    With oof_ok (out-of-fold success curves on grid) the probe is fit on all
    rollouts and the band calibrated on oof_ok; otherwise a 75/25 split.
    """
    idx = np.arange(len(y))
    if oof_ok is None:
        ft, cal = train_test_split(idx, test_size=0.25, stratify=y, random_state=0)
    else:
        ft, cal = idx, []
    model, _, mu, sd, (cal_mu, cal_sd, cal_r), band = _fit_with_band(
        X, T, y, ft, cal, grid, sensitivity, oof_ok=oof_ok)
    l1, l2 = model.net[0], model.net[2]
    np.savez(path, mu=mu, sd=sd, grid=grid, band=band, sensitivity=sensitivity,
             cal_mu=cal_mu, cal_sd=cal_sd, cal_r=cal_r,
             w1=l1.weight.detach().numpy().T, b1=l1.bias.detach().numpy(),
             w2=l2.weight.detach().numpy().T, b2=l2.bias.detach().numpy())
    return len(ft), len(cal_r)


def main():
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument('rollout_dir')
    ap.add_argument('--secs', type=float, default=30.0)
    ap.add_argument('--sensitivity', type=float, default=0.2)
    ap.add_argument('--folds', type=int, default=5)
    ap.add_argument('--calibration', choices=('cv', 'split'), default='cv')
    ap.add_argument('--export', default='')
    a = ap.parse_args()
    X, T, y, names = load_rollouts(a.rollout_dir)
    grid = np.arange(0, a.secs + 1e-6, 1.0)
    print(f'{len(y)} rollouts: {(y == 0).sum()} success, {y.sum()} failure, '
          f'dim {X[0].shape[1]}')
    folds = min(a.folds, int(min((y == 0).sum(), y.sum())))
    oof_ok = None
    if folds >= 2:
        summ, oof, ok_rows = cross_validate(X, T, y, names, grid, a.secs, a.sensitivity, folds)
        print(json.dumps(summ, indent=1))
        with open(os.path.join(a.rollout_dir, 'safe_cv.json'), 'w') as f:
            json.dump({'summary': summ, 'grid': grid.tolist(), 'rollouts': oof}, f)
        if a.calibration == 'cv':
            oof_ok = ok_rows
    if a.export:
        n_fit, n_ok = export(X, T, y, grid, a.sensitivity, a.export, oof_ok)
        src = 'held-out' if oof_ok is None else 'out-of-fold'
        print(f'wrote {a.export}: fit {n_fit}, band from {n_ok} {src} successes')


if __name__ == '__main__':
    main()
