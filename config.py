"""All project settings live here. Change values here, not in the code."""
import numpy as np

# ---------------------------------------------------------------- reproducibility
SEED = 2026

# ---------------------------------------------------------------- simulation
DT = 1e-3            # integration / controller step [s] (1 kHz, RK4 with zero-order-hold torque)
T_RUN = 8.0          # duration of every run [s]
DECIM = 5            # recorded data rate = 1/(DT*DECIM) = 200 Hz
GRAV = 9.81

# ---------------------------------------------------------------- arm (planar 3R, vertical plane)
# Known geometry and masses (not estimated)
MASS = np.array([2.0, 1.5, 1.0])         # link masses [kg]
LEN = np.array([0.40, 0.35, 0.25])       # link lengths [m]
LCOM = np.array([0.20, 0.175, 0.125])    # joint -> link centre of mass [m]

# Hidden "true" parameters (the 9 that are identified)
#   [I1 I2 I3 | D1 D2 D3 | Fc1 Fc2 Fc3]
#   I  = link rotational inertia about its centre of mass [kg m^2]
#   D  = viscous joint damping [N m s/rad]
#   Fc = Coulomb joint friction [N m]
THETA_TRUE = np.array([0.030, 0.018, 0.006,
                       0.60, 0.40, 0.20,
                       0.50, 0.35, 0.20])
PARAM_NAMES = ["I1", "I2", "I3", "D1", "D2", "D3", "Fc1", "Fc2", "Fc3"]
EPS_FRICTION = 0.02  # smoothing of Coulomb friction: Fc * tanh(qd / eps) [rad/s]

# Unmodelled effect in the hidden true arm only: Stribeck friction (extra stiction at low speed),
#   Fc * (1 + STRIBECK_FRAC * exp(-(qd/STRIBECK_VEL)^2)) * tanh(qd/eps).
# The identified model does NOT contain it -> a realistic simulation-to-reference gap.
# Set STRIBECK_FRAC = 0 for a perfectly matched model structure.
STRIBECK_FRAC = 0.5
STRIBECK_VEL = 0.15  # [rad/s]

# Nominal (uncalibrated) model: every true parameter is off by a random
# 20-35 % with a random sign. This produces the "before calibration" error.
NOMINAL_PERTURB = (0.20, 0.35)

# ---------------------------------------------------------------- excitation / stabilisation
# Torque input = gravity compensation + weak stabilising PD about q = 0 + excitation torque u(t)
KP = np.array([10.0, 6.0, 2.5])
KD = np.array([3.0, 2.0, 0.5])
TAU_MAX = 120.0      # torque saturation [N m]
# Scale applied to the stabilising PD gains for the HELD-OUT validation runs only (1 = same as training;
# 0 = open-loop prediction with gravity compensation only).
VALID_GAIN_SCALE = 1.0
TORQUE_SCALE = np.array([14.0, 6.0, 1.5])   # excitation torque amplitude scale per joint [N m]

# ---------------------------------------------------------------- experiments
NOISE_LEVELS = [0.002, 0.005, 0.010]   # joint-position noise sigma [rad]: low / medium / high
TORQUE_NOISE_FRAC = 0.01               # 1 % multiplicative torque measurement noise
N_SEEDS = 10                           # 3 noise levels x 10 seeds = 30 experiments

# ---------------------------------------------------------------- estimation
SG_WINDOW = 21       # Savitzky-Golay window (samples at 200 Hz) for velocity / acceleration
SG_POLY = 3
LOWER_FRAC, UPPER_FRAC = 0.1, 3.0   # parameter bounds relative to the nominal model
