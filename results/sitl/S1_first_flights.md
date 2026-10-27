# First S1 flights of tiltrotor_ctrl (2026-10-21), SPEC 9 metrics over the profile (t <= 90 s)

EKF = what the law used (EKF2, position extrapolated); GT = gz ground truth in the paper frame (50 Hz).

| run | max|e_x| [m] | max|e_z| [m] | RMS e_z cruise [mm] | param. err. | t to 5 % [s] | max|e_gamma| [deg] | max|e_theta| fwd/back [deg] | T max [N] | lambda_min fwd/end |
|---|---|---|---|---|---|---|---|---|---|
| S1_try1 EKF | 0.158 | 0.228 | 118.1 | 0.090 | nan | 0.08 | 0.46 / 0.86 | 22.8 | 0.0035 / 1.36 |
| S1_try1 GT | 1.860 | 0.678 | 388.9 | 0.090 | nan | 0.08 | 0.46 / 0.86 | 22.8 | 0.0035 / 1.36 |
| S1_try2 EKF | 0.236 | 0.399 | 214.0 | 0.199 | 15.1 | 0.17 | 0.94 / 1.27 | 23.9 | 0.0414 / 0.82 |
| S1_try2 GT | 0.213 | 0.715 | 426.0 | 0.199 | 15.1 | 0.17 | 0.94 / 1.27 | 23.9 | 0.0414 / 0.82 |
| S1_try3_imuctrl3 EKF | 0.140 | 0.219 | 116.8 | 0.152 | 46.1 | 0.12 | 0.45 / 0.79 | 23.1 | 0.0047 / 0.89 |
| S1_try3_imuctrl3 GT | 0.220 | 0.394 | 184.1 | 0.152 | 46.1 | 0.12 | 0.45 / 0.79 | 23.1 | 0.0047 / 0.89 |
| reference_measured_nominal (v18b) | 0.010 | 0.038 | 1.1 | 0.000 | 45.7 | 0.04 | 0.20 / 0.25 | 25.4 | 0.0065 / 1.18 |

- S1_try1: heading east, airspeed/sideslip and gravity fusion on
- S1_try2: heading north (GPS scale), no airspeed/sideslip fusion
- S1_try3_imuctrl3: as try2 + EKF2_IMU_CTRL 3 (no gravity fusion)
