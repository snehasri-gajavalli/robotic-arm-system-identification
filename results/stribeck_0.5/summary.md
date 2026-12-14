# Results - scenario: stribeck_0.5 (STRIBECK_FRAC = 0.5, VALID_GAIN_SCALE = 1)

30 experiments = 3 noise levels x 10 seeds. Held-out RMSE: joint position [rad], pooled over 3 unseen trajectories.

| noise sigma [rad] | RMSE before | RMSE after linear only | RMSE after calibration (linear + nonlinear) |
|---|---|---|---|
| 0.002 | 0.0170 | 0.0193 | 0.0055 |
| 0.005 | 0.0172 | 0.0404 | 0.0061 |
| 0.01 | 0.0182 | 0.0516 | 0.0046 |
| **all 30** | **0.0175** | **0.0371** | **0.0054** |

## Parameter error after calibration [%], mean over seeds

| noise sigma [rad] | I1 | I2 | I3 | D1 | D2 | D3 | Fc1 | Fc2 | Fc3 | mean | max | share of 9 params within 5 % |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.002 | 20.4 | 12.8 | 8.6 | 17.3 | 13.0 | 31.5 | 17.6 | 16.5 | 27.6 | 18.4 | 46.2 | 8 % |
| 0.005 | 16.5 | 12.1 | 12.2 | 15.9 | 17.7 | 32.9 | 18.1 | 18.9 | 28.2 | 19.2 | 64.7 | 8 % |
| 0.01 | 14.0 | 14.7 | 7.1 | 15.2 | 12.1 | 30.9 | 17.4 | 13.8 | 26.1 | 16.8 | 44.5 | 8 % |
| all | 17.0 | 13.2 | 9.3 | 16.1 | 14.3 | 31.8 | 17.7 | 16.4 | 27.3 | 18.1 | 64.7 | 8 % |

(`max` is the worst single parameter estimate in any experiment of that row.)

## Per-experiment: all 9 parameters within 5 %?

- sigma = 0.002: 0 of 10 experiments
- sigma = 0.005: 0 of 10 experiments
- sigma = 0.01: 0 of 10 experiments
- mean over params < 5 % in 0 of 30 experiments
