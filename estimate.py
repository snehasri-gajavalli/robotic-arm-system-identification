"""Parameter estimation: (1) linear least squares, (2) nonlinear output-error least squares."""
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

import arm
import config as C

DT_REC = C.DT * C.DECIM


def smooth_derivatives(q_meas):
    """Velocity / acceleration from noisy position with a Savitzky-Golay filter."""
    kw = dict(window_length=C.SG_WINDOW, polyorder=C.SG_POLY, delta=DT_REC, axis=0)
    return (savgol_filter(q_meas, deriv=0, **kw),
            savgol_filter(q_meas, deriv=1, **kw),
            savgol_filter(q_meas, deriv=2, **kw))


def linear_ls(datasets):
    """Stage 1. tau - known_torque(q,qd,qdd) = Y(qd,qdd) theta, solved with np.linalg.lstsq.
    Each dataset: dict with q_meas, tau_meas (both at the recorded rate)."""
    A, b = [], []
    trim = C.SG_WINDOW // 2 + 1
    for d in datasets:
        q, qd, qdd = smooth_derivatives(d["q_meas"])
        sl = slice(trim, -trim)
        q, qd, qdd, tau = q[sl], qd[sl], qdd[sl], d["tau_meas"][sl]
        A.append(arm.regressor(qd, qdd))
        b.append((tau - arm.known_torque(q, qd, qdd)).reshape(-1))
    A, b = np.vstack(A), np.concatenate(b)
    theta, *_ = np.linalg.lstsq(A, b, rcond=None)
    return theta


def nonlinear_ls(datasets, theta_init, theta_nominal):
    """Stage 2. Output-error fit: simulate the closed-loop arm with candidate parameters and
    minimise the joint-position residual to the measured positions (scipy least_squares, TRF)."""
    lo, hi = C.LOWER_FRAC * theta_nominal, C.UPPER_FRAC * theta_nominal

    def resid(theta):
        out = []
        for d in datasets:
            sim = arm.simulate(theta, d["u"])["q"][:: C.DECIM]
            out.append((sim - d["q_meas"]).ravel())
        return np.concatenate(out)

    best = None
    for x0 in (np.clip(theta_init, lo * 1.001, hi * 0.999), theta_nominal.copy()):
        r = least_squares(resid, x0, bounds=(lo, hi), x_scale=theta_nominal,
                          diff_step=1e-4, method="trf", xtol=1e-10, ftol=1e-10, max_nfev=60)
        if best is None or r.cost < best.cost:
            best = r
    return best.x


def heldout_rmse(theta, held_out):
    """Joint-position RMSE [rad] of the model(theta) vs the true arm, pooled over held-out runs
    (same excitation torque and same stabilising controller for both; noise-free truth)."""
    se, n = 0.0, 0
    for h in held_out:
        q = arm.simulate(theta, h["u"], gain_scale=C.VALID_GAIN_SCALE)["q"]
        se += np.sum((q - h["q_true"]) ** 2)
        n += q.size
    return float(np.sqrt(se / n))
