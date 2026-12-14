"""3-DoF planar manipulator: fast simulator (C via ctypes) + Python inverse dynamics / regressor."""
import ctypes
import os
import subprocess

import numpy as np

import config as C

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "sim.c")
_LIB = os.path.join(_HERE, "libsim.so")


def _load():
    if (not os.path.exists(_LIB)) or os.path.getmtime(_LIB) < os.path.getmtime(_SRC):
        subprocess.check_call(["gcc", "-O3", "-march=native", "-shared", "-fPIC",
                               _SRC, "-o", _LIB, "-lm"])
    lib = ctypes.CDLL(_LIB)
    dp = ctypes.POINTER(ctypes.c_double)
    lib.simulate.argtypes = [dp, dp, dp, dp, ctypes.c_double, ctypes.c_double, ctypes.c_double,
                             ctypes.c_double, ctypes.c_int, ctypes.c_double, ctypes.c_double, dp, dp, dp, dp, dp]
    lib.simulate.restype = None
    return lib


_lib = _load()
_GEOM = np.concatenate([C.MASS, C.LEN, C.LCOM]).astype(float)


def _p(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def simulate(theta, u, truth=False, gain_scale=1.0):
    """Simulate the arm under gravity compensation + weak PD + excitation torque u (n,3).
    truth=True adds the unmodelled Stribeck friction of the hidden true arm (see config).
    Returns dict of (n,3) arrays: q, qd, qdd, tau (state / applied torque at each step start)."""
    theta = np.ascontiguousarray(theta, dtype=float)
    u = np.ascontiguousarray(u, dtype=float)
    n = u.shape[0]
    q, qd, tau, qdd = (np.zeros((n, 3)) for _ in range(4))
    _lib.simulate(_p(theta), _p(_GEOM), _p(np.ascontiguousarray(C.KP * gain_scale, dtype=float)),
                  _p(np.ascontiguousarray(C.KD * gain_scale, dtype=float)), C.TAU_MAX, C.EPS_FRICTION,
                  C.GRAV, C.DT, n, (C.STRIBECK_FRAC if truth else 0.0), C.STRIBECK_VEL, _p(u), _p(q), _p(qd), _p(tau), _p(qdd))
    return dict(q=q, qd=qd, qdd=qdd, tau=tau)


# ------------------------------------------------------------------ Python dynamics
def _kinematics(q, qd):
    N = q.shape[0]
    phi = np.cumsum(q, axis=1)
    om = np.cumsum(qd, axis=1)
    c, s = np.cos(phi), np.sin(phi)
    J = np.zeros((N, 3, 2, 3))
    a0 = np.zeros((N, 3, 2))
    for i in range(3):
        for k in range(i + 1):
            jx = -C.LCOM[i] * s[:, i]
            jy = C.LCOM[i] * c[:, i]
            for j in range(k, i):
                jx = jx - C.LEN[j] * s[:, j]
                jy = jy + C.LEN[j] * c[:, j]
            J[:, i, 0, k] = jx
            J[:, i, 1, k] = jy
        ax = -C.LCOM[i] * c[:, i] * om[:, i] ** 2
        ay = -C.LCOM[i] * s[:, i] * om[:, i] ** 2
        for j in range(i):
            ax = ax - C.LEN[j] * c[:, j] * om[:, j] ** 2
            ay = ay - C.LEN[j] * s[:, j] * om[:, j] ** 2
        a0[:, i, 0], a0[:, i, 1] = ax, ay
    return J, a0


def known_torque(q, qd, qdd):
    """Part of the joint torque that does NOT depend on the 9 unknown parameters
    (point-mass inertia, Coriolis/centripetal and gravity terms)."""
    J, a0 = _kinematics(q, qd)
    tau = np.zeros_like(q)
    gvec = np.array([0.0, C.GRAV])
    for i in range(3):
        Ji = J[:, i]
        acc = np.einsum("nxk,nk->nx", Ji, qdd) + a0[:, i]
        F = C.MASS[i] * (acc + gvec)
        tau += np.einsum("nxk,nx->nk", Ji, F)
    return tau


def regressor(qd, qdd):
    """Y such that  tau - known_torque = Y @ theta  (flattened over joints), shape (3N, 9)."""
    N = qd.shape[0]
    alpha = np.cumsum(qdd, axis=1)            # angular acceleration of each link
    Y = np.zeros((N, 3, 9))
    for i in range(3):
        for k in range(i + 1):
            Y[:, k, i] = alpha[:, i]          # inertia I_i acts on joints k <= i
    for k in range(3):
        Y[:, k, 3 + k] = qd[:, k]
        Y[:, k, 6 + k] = np.tanh(qd[:, k] / C.EPS_FRICTION)
    return Y.reshape(3 * N, 9)


def inverse_dynamics(theta, q, qd, qdd):
    Y = regressor(qd, qdd)
    return known_torque(q, qd, qdd) + (Y @ theta).reshape(-1, 3)
