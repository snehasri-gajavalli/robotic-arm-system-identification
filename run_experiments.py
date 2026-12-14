"""Run all experiments (3 noise levels x N_SEEDS seeds = 30) and write results/<scenario>/*.

Usage:  python run_experiments.py --stribeck 0      # matched model structure   -> results/matched
        python run_experiments.py --stribeck 0.5    # unmodelled Stribeck effect -> results/stribeck_0.5
"""
import argparse
import csv
import os
from multiprocessing import Pool

import numpy as np

import arm
import config as C
import estimate as E
import trajectories as TR

OUT_BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")


def init_worker(stribeck, valid_gain_scale):
    """Apply the command-line settings inside each worker (Windows spawns fresh processes)."""
    C.STRIBECK_FRAC = stribeck
    C.VALID_GAIN_SCALE = valid_gain_scale


def run_one(args):
    ni, seed = args
    sigma = C.NOISE_LEVELS[ni]
    rng = np.random.default_rng([C.SEED, ni, seed])

    # nominal (uncalibrated) model: each parameter off by 20-35 % with random sign
    mag = rng.uniform(*C.NOMINAL_PERTURB, size=9)
    theta_nom = C.THETA_TRUE * (1 + mag * rng.choice([-1, 1], size=9))

    # ---- noisy training data from the hidden "true" arm
    train = []
    for name, fn in TR.TRAIN.items():
        u = fn(rng)
        d = arm.simulate(C.THETA_TRUE, u, truth=True)
        q_meas = d["q"][:: C.DECIM] + sigma * rng.standard_normal((TR.N_STEPS // C.DECIM, 3))
        tau = d["tau"][:: C.DECIM]
        tau_meas = tau * (1 + C.TORQUE_NOISE_FRAC * rng.standard_normal(tau.shape))
        train.append(dict(name=name, u=u, q_meas=q_meas, tau_meas=tau_meas))

    # ---- held-out trajectories (noise-free truth for the RMSE)
    held = []
    for name, fn in TR.HELD_OUT.items():
        u = fn(rng)
        held.append(dict(name=name, u=u, q_true=arm.simulate(C.THETA_TRUE, u, truth=True, gain_scale=C.VALID_GAIN_SCALE)["q"]))

    # ---- calibration
    th_lin = np.clip(E.linear_ls(train), C.LOWER_FRAC * theta_nom, C.UPPER_FRAC * theta_nom)  # keep physical
    th_nl = E.nonlinear_ls(train, th_lin, theta_nom)

    res = dict(noise=sigma, seed=seed,
               rmse_before=E.heldout_rmse(theta_nom, held),
               rmse_linear=E.heldout_rmse(th_lin, held),
               rmse_after=E.heldout_rmse(th_nl, held))
    for tag, th in (("nom", theta_nom), ("lin", th_lin), ("nl", th_nl)):
        for k, nme in enumerate(C.PARAM_NAMES):
            res[f"{tag}_{nme}"] = th[k]
            res[f"err_{tag}_{nme}"] = 100 * abs(th[k] - C.THETA_TRUE[k]) / C.THETA_TRUE[k]
    extra = None
    if ni == 1 and seed == 0:   # example for plotting
        ex = held[0]
        extra = dict(t=TR.T, ref=ex["u"], truth=ex["q_true"],
                     nominal=arm.simulate(theta_nom, ex["u"])["q"],
                     calibrated=arm.simulate(th_nl, ex["u"])["q"])
    return res, extra


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--stribeck", type=float, default=C.STRIBECK_FRAC)
    ap.add_argument("--valid-gain-scale", type=float, default=C.VALID_GAIN_SCALE,
                    help="scale of the stabilising PD gains in the held-out validation runs (lower = more sensitive)")
    args = ap.parse_args()
    scen = "matched" if args.stribeck == 0 else f"stribeck_{args.stribeck:g}"
    if args.valid_gain_scale != 1.0:
        scen += f"_valgain_{args.valid_gain_scale:g}"
    OUT = os.path.join(OUT_BASE, scen)
    os.makedirs(OUT, exist_ok=True)
    jobs = [(ni, s) for ni in range(len(C.NOISE_LEVELS)) for s in range(C.N_SEEDS)]
    with Pool(2, initializer=init_worker, initargs=(args.stribeck, args.valid_gain_scale)) as pool:
        out = pool.map(run_one, jobs)
    rows = [o[0] for o in out]
    with open(os.path.join(OUT, "experiments.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    for _, extra in out:
        if extra is not None:
            np.savez(os.path.join(OUT, "example_heldout.npz"), **extra)

    # ---------------- summary
    pn = C.PARAM_NAMES
    L = [f"# Results - scenario: {scen} (STRIBECK_FRAC = {args.stribeck:g}, VALID_GAIN_SCALE = {args.valid_gain_scale:g})", "", f"{len(rows)} experiments = {len(C.NOISE_LEVELS)} noise levels x {C.N_SEEDS} seeds. "
         "Held-out RMSE: joint position [rad], pooled over 3 unseen trajectories.", "",
         "| noise sigma [rad] | RMSE before | RMSE after linear only | RMSE after calibration (linear + nonlinear) |",
         "|---|---|---|---|"]
    for s in C.NOISE_LEVELS:
        r = [x for x in rows if x["noise"] == s]
        m = lambda k: np.mean([x[k] for x in r])
        L.append(f"| {s} | {m('rmse_before'):.4f} | {m('rmse_linear'):.4f} | {m('rmse_after'):.4f} |")
    L.append(f"| **all 30** | **{np.mean([x['rmse_before'] for x in rows]):.4f}** | "
             f"**{np.mean([x['rmse_linear'] for x in rows]):.4f}** | **{np.mean([x['rmse_after'] for x in rows]):.4f}** |")
    L += ["", "## Parameter error after calibration [%], mean over seeds", "",
          "| noise sigma [rad] | " + " | ".join(pn) + " | mean | max | share of 9 params within 5 % |",
          "|---|" + "---|" * (len(pn) + 3)]
    for s in C.NOISE_LEVELS + ["all"]:
        r = rows if s == "all" else [x for x in rows if x["noise"] == s]
        e = np.array([[x[f"err_nl_{p}"] for p in pn] for x in r])
        L.append(f"| {s} | " + " | ".join(f"{v:.1f}" for v in e.mean(0)) +
                 f" | {e.mean():.1f} | {e.max():.1f} | {100*np.mean(e < 5):.0f} % |")
    L += ["", "(`max` is the worst single parameter estimate in any experiment of that row.)", "",
          "## Per-experiment: all 9 parameters within 5 %?", ""]
    for s in C.NOISE_LEVELS:
        r = [x for x in rows if x["noise"] == s]
        ok = sum(all(x[f"err_nl_{p}"] < 5 for p in pn) for x in r)
        L.append(f"- sigma = {s}: {ok} of {len(r)} experiments")
    L.append("- mean over params < 5 % in " +
             f"{sum(np.mean([x[f'err_nl_{p}'] for p in pn]) < 5 for x in rows)} of {len(rows)} experiments")
    with open(os.path.join(OUT, "summary.md"), "w") as f:
        f.write("\n".join(L) + "\n")
    print("\n".join(L))
