# Results - scenario: stribeck_0.05_valgain_0.3 (STRIBECK_FRAC = 0.05, VALID_GAIN_SCALE = 0.3)

30 experiments = 3 noise levels x 10 seeds. Held-out RMSE: joint position [rad], pooled over 3 unseen trajectories.

| noise sigma [rad] | RMSE before | RMSE after linear only | RMSE after calibration (linear + nonlinear) |
|---|---|---|---|
| 0.002 | 0.0816 | 0.0737 | 0.0034 |
| 0.005 | 0.0710 | 0.1952 | 0.0031 |
| 0.01 | 0.0984 | 0.3048 | 0.0038 |
| **all 30** | **0.0837** | **0.1912** | **0.0035** |

## Parameter error after calibration [%], mean over seeds

| noise sigma [rad] | I1 | I2 | I3 | D1 | D2 | D3 | Fc1 | Fc2 | Fc3 | mean | max | share of 9 params within 5 % |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.002 | 1.7 | 1.5 | 0.7 | 1.8 | 1.4 | 3.2 | 1.8 | 1.7 | 2.7 | 1.8 | 5.6 | 98 % |
| 0.005 | 1.8 | 1.8 | 2.3 | 1.5 | 1.8 | 3.3 | 1.8 | 1.8 | 2.9 | 2.1 | 6.5 | 97 % |
| 0.01 | 4.2 | 2.3 | 2.2 | 1.5 | 1.2 | 3.1 | 1.8 | 1.1 | 2.5 | 2.2 | 9.9 | 96 % |
| all | 2.6 | 1.8 | 1.7 | 1.6 | 1.5 | 3.2 | 1.8 | 1.5 | 2.7 | 2.0 | 9.9 | 97 % |

(`max` is the worst single parameter estimate in any experiment of that row.)

## Per-experiment: all 9 parameters within 5 %?

- sigma = 0.002: 8 of 10 experiments
- sigma = 0.005: 8 of 10 experiments
- sigma = 0.01: 6 of 10 experiments
- mean over params < 5 % in 30 of 30 experiments
