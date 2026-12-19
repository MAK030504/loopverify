"""Loop-closure verification metrics (GV-Bench conventions, as ROVER uses them).

Every function takes a confidence per candidate (higher = more likely a true loop) and a
binary label. Candidates a verifier cannot score (no relative pose, PGO not converged) get
confidence -inf: they are rejected at every threshold.

- precision_recall_curve: one point per distinct confidence threshold, accepting c >= thr.
- average_precision: sum_n (R_n - R_{n-1}) P_n over those points (step-wise, no interpolation;
  the same definition as scikit-learn's average_precision_score). Thresholds at -inf are
  excluded, so rejected candidates never count as accepted.
- max_recall_at_full_precision (MR): the largest recall over thresholds whose precision is 1.
  Ties are handled by threshold: a true loop tied with a false one is accepted only together
  with it. 0 if no threshold has precision 1.
"""
from __future__ import annotations

import numpy as np


def _check(conf, y):
    conf = np.asarray(conf, dtype=float)
    y = np.asarray(y).astype(int)
    if conf.shape != y.shape or conf.ndim != 1:
        raise ValueError("conf and y must be 1-D arrays of the same length")
    if np.isnan(conf).any():
        raise ValueError("conf contains NaN; use -inf for candidates that cannot be scored")
    if not set(np.unique(y)) <= {0, 1}:
        raise ValueError("labels must be 0 or 1")
    return conf, y


def precision_recall_curve(conf, y):
    """Return (thresholds, precision, recall), thresholds in decreasing order (finite only)."""
    conf, y = _check(conf, y)
    n_pos = int(y.sum())
    if n_pos == 0:
        raise ValueError("no positive labels: recall is undefined")
    finite = np.isfinite(conf)
    order = np.argsort(-conf[finite], kind="mergesort")
    c, yy = conf[finite][order], y[finite][order]
    tp = np.cumsum(yy)
    fp = np.cumsum(1 - yy)
    # keep the last index of each run of equal confidences (all tied candidates accepted together)
    last = np.r_[np.flatnonzero(np.diff(c) != 0), len(c) - 1] if len(c) else np.array([], int)
    thr = c[last]
    prec = tp[last] / (tp[last] + fp[last])
    rec = tp[last] / n_pos
    return thr, prec, rec


def average_precision(conf, y) -> float:
    thr, prec, rec = precision_recall_curve(conf, y)
    if len(thr) == 0:
        return 0.0
    return float(np.sum(np.diff(np.r_[0.0, rec]) * prec))


def max_recall_at_full_precision(conf, y) -> float:
    thr, prec, rec = precision_recall_curve(conf, y)
    ok = prec >= 1.0
    return float(rec[ok].max()) if ok.any() else 0.0


def at_threshold(conf, y, thr: float) -> dict:
    """Counts and precision/recall when accepting candidates with conf >= thr."""
    conf, y = _check(conf, y)
    acc = conf >= thr
    tp, fp = int((acc & (y == 1)).sum()), int((acc & (y == 0)).sum())
    n_pos = int(y.sum())
    return dict(accepted=int(acc.sum()), tp=tp, fp=fp, n_pos=n_pos, n_neg=int((y == 0).sum()),
                precision=(tp / (tp + fp)) if tp + fp else float("nan"),
                recall=(tp / n_pos) if n_pos else float("nan"))
