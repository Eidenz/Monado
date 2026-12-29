#!/usr/bin/env python3
# Copyright 2026, Eidenz
# SPDX-License-Identifier: BSL-1.0
"""Draws what `monado-fbt-replay run --csv` or `eval --csv` wrote.

plot.py run.csv out.png [from] [to]
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    path, out = sys.argv[1:3]
    lo = float(sys.argv[3]) if len(sys.argv) > 3 else -np.inf
    hi = float(sys.argv[4]) if len(sys.argv) > 4 else np.inf
    with open(path) as f:
        header = f.readline().startswith("t,")
    d = np.loadtxt(path, delimiter=",", skiprows=1 if header else 0, ndmin=2)
    d = d[(d[:, 0] >= lo) & (d[:, 0] <= hi)]
    # run: t dev track state p(3) e(3) sigma, eval: t dev taken truth(3) guess(3) sigma
    first = 4 if header else 3
    devs = [k for k in np.unique(d[:, 1]) if not header or (d[d[:, 1] == k][:, 3] > 0).any()]
    if not devs:
        sys.exit("No body trackers in this part")
    fig, axes = plt.subplots(len(devs), 3, figsize=(16, 3.2 * len(devs)), sharex=True, squeeze=False)
    for row, dev in zip(axes, devs):
        m = d[d[:, 1] == dev]
        hidden = m[:, 3] >= 3 if header else np.ones(len(m), bool)
        lost = m[:, 2] < 3 if header else np.zeros(len(m), bool)
        gaps = np.r_[False, np.diff(m[:, 0]) > 0.5]
        for k, ax in enumerate(row):
            driver = np.where(gaps, np.nan, m[:, first + k])
            est = np.where(hidden & ~gaps, m[:, first + 3 + k], np.nan)
            ax.plot(m[:, 0], driver, color="#4a7fb5", lw=1.1, label="driver" if header else "truth")
            ax.plot(m[:, 0], est, color="#d9682b", lw=1.4, label="estimate")
            ax.fill_between(m[:, 0], 0, 1, where=lost, transform=ax.get_xaxis_transform(), color="0.88", lw=0)
            ax.set_title(f"device {int(dev)}, {'x (height is y)' if k == 0 else 'height' if k == 1 else 'z'} [m]", fontsize=9)
            ax.grid(alpha=0.25)
    axes[0][0].legend(loc="upper left", fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("seconds")
    fig.tight_layout()
    fig.savefig(out, dpi=90)


main()
