# Results - scenario: matched (STRIBECK_FRAC = 0, VALID_GAIN_SCALE = 1)

30 experiments = 3 noise levels x 10 seeds. Held-out RMSE: joint position [rad], pooled over 3 unseen trajectories.

| noise sigma [rad] | RMSE before | RMSE after linear only | RMSE after calibration (linear + nonlinear) |
|---|---|---|---|
| 0.002 | 0.0162 | 0.0196 | 0.0001 |
| 0.005 | 0.0171 | 0.0399 | 0.0003 |
| 0.01 | 0.0179 | 0.0511 | 0.0004 |
| **all 30** | **0.0171** | **0.0369** | **0.0003** |

## Parameter error after calibration [%], mean over seeds

| noise sigma [rad] | I1 | I2 | I3 | D1 | D2 | D3 | Fc1 | Fc2 | Fc3 | mean | max | share of 9 params within 5 % |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.002 | 0.7 | 0.6 | 0.4 | 0.2 | 0.1 | 0.2 | 0.2 | 0.1 | 0.1 | 0.3 | 2.1 | 100 % |
| 0.005 | 1.8 | 1.4 | 1.0 | 0.6 | 0.3 | 0.4 | 0.5 | 0.3 | 0.1 | 0.7 | 5.2 | 99 % |
| 0.01 | 3.8 | 1.7 | 2.0 | 0.8 | 0.8 | 0.7 | 0.9 | 0.7 | 0.4 | 1.3 | 10.9 | 96 % |
| all | 2.1 | 1.2 | 1.2 | 0.5 | 0.4 | 0.4 | 0.5 | 0.3 | 0.2 | 0.8 | 10.9 | 98 % |

(`max` is the worst single parameter estimate in any experiment of that row.)

## Per-experiment: all 9 parameters within 5 %?

- sigma = 0.002: 10 of 10 experiments
- sigma = 0.005: 9 of 10 experiments
- sigma = 0.01: 6 of 10 experiments
- mean over params < 5 % in 30 of 30 experiments
