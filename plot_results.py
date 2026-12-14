"""Make figures for a results scenario:  python plot_results.py results/matched"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import config as C

BLUE, ORANGE, AQUA, GRID, INK = "#257de0", "#f47230", "#00b894", "#e6e6e6", "#191919"
d = sys.argv[1]
rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(os.path.join(d, "experiments.csv")))]
plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "font.size": 10,
                     "axes.edgecolor": "#999", "axes.labelcolor": INK, "text.color": INK})


def style(ax):
    ax.yaxis.grid(True, color=GRID, lw=0.8); ax.set_axisbelow(True)


# 1. held-out RMSE before / linear only / after
fig, ax = plt.subplots(figsize=(7, 4))
x = np.arange(len(C.NOISE_LEVELS)); w = 0.26
for i, (key, lab, col) in enumerate([("rmse_before", "before calibration", ORANGE),
                                     ("rmse_linear", "linear LS only", "#9c9c9c"),
                                     ("rmse_after", "after linear + nonlinear LS", BLUE)]):
    v = [np.mean([r[key] for r in rows if r["noise"] == s]) for s in C.NOISE_LEVELS]
    b = ax.bar(x + (i - 1) * w, v, w * 0.9, color=col, label=lab)
    for xi, vi in zip(x + (i - 1) * w, v):
        ax.text(xi, vi, f"{vi:.4f}", ha="center", va="bottom", fontsize=8)
ax.set_xticks(x, [f"{s} rad" for s in C.NOISE_LEVELS]); ax.set_xlabel("position noise sigma")
ax.set_ylabel("held-out joint-position RMSE [rad]"); style(ax); ax.legend(frameon=False)
ax.set_title("Held-out RMSE (mean of 10 experiments per noise level)", loc="left", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(d, "rmse_before_after.png"), dpi=150); plt.close(fig)

# 2. parameter error after calibration
fig, ax = plt.subplots(figsize=(8, 4)); x = np.arange(9); w = 0.26
for i, (s, col) in enumerate(zip(C.NOISE_LEVELS, [AQUA, BLUE, ORANGE])):
    v = [np.mean([r[f"err_nl_{p}"] for r in rows if r["noise"] == s]) for p in C.PARAM_NAMES]
    ax.bar(x + (i - 1) * w, v, w * 0.9, color=col, label=f"sigma = {s} rad")
ax.axhline(5, color="#666", lw=1, ls="--"); ax.text(8.45, 5.2, "5 %", ha="right", fontsize=8, color="#666")
ax.set_xticks(x, C.PARAM_NAMES); ax.set_ylabel("mean parameter error [%]"); style(ax)
ax.legend(frameon=False); ax.set_title("Parameter error after calibration (mean over 10 seeds)", loc="left", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(d, "parameter_error.png"), dpi=150); plt.close(fig)

# 3. example held-out trajectory
e = np.load(os.path.join(d, "example_heldout.npz"))
fig, ax = plt.subplots(figsize=(7.5, 3.6))
ax.plot(e["t"], e["truth"][:, 0], color=INK, lw=2, label="true arm")
ax.plot(e["t"], e["nominal"][:, 0], color=ORANGE, lw=1.5, label="nominal model (uncalibrated)")
ax.plot(e["t"], e["calibrated"][:, 0], color=BLUE, lw=1.5, label="calibrated model")
ax.set_xlabel("time [s]"); ax.set_ylabel("joint 1 position [rad]"); style(ax); ax.legend(frameon=False, fontsize=8)
ax.set_title("Held-out chirp excitation, joint 1 (noise level 0.005 rad, seed 0)", loc="left", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(d, "heldout_example.png"), dpi=150); plt.close(fig)
print("figures written to", d)
