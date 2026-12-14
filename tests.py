"""Consistency checks: the C simulator and the Python inverse dynamics must agree."""
import numpy as np

import arm
import config as C
import trajectories as TR

rng = np.random.default_rng(1)
worst = 0.0
for name, fn in {**TR.TRAIN, **TR.HELD_OUT}.items():
    u = fn(rng)
    d = arm.simulate(C.THETA_TRUE, u)
    tau_py = arm.inverse_dynamics(C.THETA_TRUE, d["q"], d["qd"], d["qdd"])
    err = np.max(np.abs(tau_py - d["tau"]))
    worst = max(worst, err)
    sat = np.mean(np.abs(d["tau"]) >= C.TAU_MAX - 1e-9)
    print(f"{name:12s} max|tau_py - tau_sim| = {err:.2e} N m | saturated {100*sat:.2f}% | "
          f"max|q| {np.abs(d['q']).max():.2f} rad | max|qd| {np.abs(d['qd']).max():.2f} rad/s")
assert worst < 1e-6, "C and Python dynamics disagree"
print("OK: C simulator and Python inverse dynamics agree")
