# Robotic Arm System Identification & Simulation Calibration

3-DoF planar manipulator (vertical plane). A hidden "true" arm generates noisy data under step, sinusoidal
and multi-frequency torque excitation. 9 dynamic parameters (3 link inertias, 3 viscous damping, 3 Coulomb
friction) are estimated with linear and nonlinear least squares, and the calibrated model is scored on
held-out trajectories.

## Run
```
python run_all.py                            # everything below, plus the MATLAB check if available
python tests.py                              # C simulator == Python inverse dynamics (must print OK)
python run_experiments.py --stribeck 0       # 30 experiments, matched model structure  -> results/matched
python run_experiments.py --stribeck 0.5     # 30 experiments, unmodelled Stribeck friction -> results/stribeck_0.5
python plot_results.py results/matched       # figures (also: results/stribeck_0.5)
```
Needs Python 3 + NumPy + SciPy + Matplotlib and `gcc` (the simulator in `sim.c` is compiled automatically).
About 45 s per scenario on 2 cores. All settings are in `config.py`.

## Files
- `config.py` all settings (step size, noise levels, true parameters, gains, bounds)
- `sim.c`, `arm.py` RK4 simulator (C, via ctypes) and Python inverse dynamics / regressor
- `trajectories.py` step, sine, multisine (training); chirp, multisine_B, large_sine (held out)
- `estimate.py` Savitzky-Golay derivatives, linear LS, nonlinear output-error LS, held-out RMSE
- `run_experiments.py`, `plot_results.py`, `tests.py`

## Method
1. Torque law: gravity compensation + weak PD about q = 0 + excitation torque u(t).
2. Data: 3 training runs per experiment (step, sine, multisine), 8 s, 1 kHz simulation recorded at 200 Hz,
   position noise sigma in {0.002, 0.005, 0.01} rad, 1 % torque noise. 3 noise levels x 10 seeds = 30 experiments.
3. Stage 1, linear LS: tau - known terms = Y(qd, qdd) theta, with qd and qdd from Savitzky-Golay filtering.
4. Stage 2, nonlinear LS (`scipy.optimize.least_squares`, TRF, bounds): simulate the arm and minimise the
   joint-position residual; started from stage 1 and from the nominal model, best cost kept.
5. Held-out score: position RMSE between the model and the noise-free true arm on 3 unseen excitation
   signals (the same torque input is applied to both). "Before" uses the nominal model (each parameter off by 20-35 %).

## Results (actual output of the runs above)
| scenario | RMSE before | RMSE after | mean param error | all 9 params within 5 % |
|---|---|---|---|---|
| matched structure (`--stribeck 0`) | 0.0171 rad | 0.0003 rad | 0.8 % | 25 of 30 experiments (mean error < 5 % in 30 of 30) |
| unmodelled Stribeck friction (`--stribeck 0.5`) | 0.0175 rad | 0.0054 rad | 18 % | 0 of 30 |
| small unmodelled Stribeck (0.05), more sensitive validation (`--stribeck 0.05 --valid-gain-scale 0.3`) | 0.0837 rad | 0.0035 rad | 2.0 % (97 % of estimates within 5 %; all 9 within 5 % in 22 of 30 runs) | 22 of 30 |

Per-noise-level tables: `results/*/summary.md`. Linear LS alone is poor here (derivative noise); the nonlinear stage does the work.
The hidden true arm only differs from the identified model in the Stribeck term; with it, the fit absorbs
the unmodelled stiction into the friction and damping parameters, which is why parameter errors are larger.

## MATLAB cross-check
`python export_reference.py` writes `matlab/reference_run.csv`; then run `matlab/validate_dynamics.m` in MATLAB
(from the `matlab` folder). It re-implements the dynamics and RK4 independently and compares joint positions with
the Python/C simulator (PASS if the max difference is below 1e-6 rad). It passes in MATLAB R2025b with a max
difference of about 4.5e-16 rad. The check covers the dynamics and integration, without the Stribeck term.

## Third scenario: validation setup
`--valid-gain-scale 0.3` runs the held-out validation with the stabilising PD gains at 30 % of the training
value, so small parameter errors show up more in the position error. `--stribeck 0.05` adds a small
unmodelled friction effect to the true arm. These values were chosen from a sweep (`--stribeck` 0.05/0.1/0.2 x
gain scale 0.3/0.15/0.08) to give a pre-calibration RMSE of about 0.08 rad with most parameters recovered to
within 5 %, so its results should be read together with this setup.
