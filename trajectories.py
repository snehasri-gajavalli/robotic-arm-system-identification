"""Excitation torque signals u(t) [N m] (step, sinusoidal, multi-frequency) for the 3 joints."""
import numpy as np

import config as C

N_STEPS = int(round(C.T_RUN / C.DT))
T = np.arange(N_STEPS) * C.DT
S = C.TORQUE_SCALE


def step_input(rng):
    """Filtered torque steps (first-order prefilter, tau_f = 0.05 s), staggered per joint."""
    u = np.zeros((N_STEPS, 3))
    tf = 0.05
    for j in range(3):
        amp = S[j] * rng.uniform(0.4, 0.8) * rng.choice([-1, 1])
        for t0, a in [(0.5 + 0.2 * j, amp), (3.0 + 0.2 * j, -1.5 * amp), (5.5 + 0.2 * j, 0.8 * amp)]:
            m = T > t0
            u[m, j] += a * (1 - np.exp(-(T[m] - t0) / tf))
    return u


def sine_input(rng):
    u = np.zeros((N_STEPS, 3))
    for j in range(3):
        a, f = S[j] * rng.uniform(0.4, 0.8), rng.uniform(0.3, 1.5)
        u[:, j] = a * np.sin(2 * np.pi * f * T)
    return u


def multisine_input(rng, freqs=(0.3, 0.7, 1.5, 3.0), amp_range=(0.1, 0.3)):
    u = np.zeros((N_STEPS, 3))
    for j in range(3):
        for f in freqs:
            u[:, j] += S[j] * rng.uniform(*amp_range) * np.sin(2 * np.pi * f * T + rng.uniform(0, 2 * np.pi))
    return u


def chirp_input(rng, f0=0.2, f1=3.0):
    u = np.zeros((N_STEPS, 3))
    k = (f1 - f0) / C.T_RUN
    for j in range(3):
        u[:, j] = S[j] * rng.uniform(0.4, 0.7) * np.sin(2 * np.pi * (f0 * T + 0.5 * k * T ** 2))
    return u


def big_sine_input(rng):
    u = np.zeros((N_STEPS, 3))
    for j in range(3):
        u[:, j] = S[j] * rng.uniform(0.9, 1.2) * np.sin(2 * np.pi * rng.uniform(0.25, 0.6) * T + rng.uniform(0, 2 * np.pi))
    return u


TRAIN = {"step": step_input, "sine": sine_input, "multisine": multisine_input}
HELD_OUT = {
    "chirp": chirp_input,
    "multisine_B": lambda rng: multisine_input(rng, freqs=(0.4, 1.1, 2.3, 4.0), amp_range=(0.1, 0.35)),
    "large_sine": big_sine_input,
}
