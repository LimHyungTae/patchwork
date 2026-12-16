#!/usr/bin/env python3
"""Summarize the per-scan file written by run_patchwork in SemanticKITTI evaluation mode.

Usage: summarize_eval.py <seq>.txt [min_precision] [min_recall]
Each line: frame, time [s], precision, recall, precision_naive, recall_naive (percent).
"precision" ignores points labelled unlabeled (0) or outlier (1), as in the upstream code;
"naive" does not.
Exit code 0 if mean precision and recall reach the thresholds (default 85 / 85).
"""
import sys

import numpy as np


def main():
    path = sys.argv[1]
    min_p = float(sys.argv[2]) if len(sys.argv) > 2 else 85.0
    min_r = float(sys.argv[3]) if len(sys.argv) > 3 else 85.0
    d = np.loadtxt(path, delimiter=",", ndmin=2)
    t, p, r, pn, rn = d[:, 1], d[:, 2], d[:, 3], d[:, 4], d[:, 5]
    valid = np.isfinite(p) & np.isfinite(r)
    mp, mr = p[valid].mean(), r[valid].mean()
    f1 = 2 * mp * mr / (mp + mr) / 100.0
    print(
        f"[demo] SemanticKITTI eval: {d.shape[0]} scans ({valid.sum()} with ground GT)"
    )
    print(
        f"[demo]   precision {mp:.2f} +- {p[valid].std():.2f} %, recall {mr:.2f} +- {r[valid].std():.2f} %, "
        f"F1 {f1:.3f}   (paper Table I, seq 00-10: 92.47 +- 4.26, 93.43 +- 4.63, 0.930)"
    )
    print(
        f"[demo]   naive precision (outliers counted as FP) {pn[valid].mean():.2f} %, "
        f"recall {rn[valid].mean():.2f} %"
    )
    print(f"[demo]   time {1000 * t.mean():.2f} ms/scan ({1.0 / t.mean():.1f} Hz)")
    return 0 if mp >= min_p and mr >= min_r else 1


if __name__ == "__main__":
    sys.exit(main())
