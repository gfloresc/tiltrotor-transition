# SITL material for the paper (campaign F3, 2026-10-27, regularized law of paper v23)

Source: `docs/sitl_report.md` (Sections 2-11) of the tiltrotor_px4 project. All numbers are ground truth from
Gazebo, mean of 5 runs per scenario unless noted. Figures in the style of the paper (`figs/*.pdf` for LaTeX, `*.png`
to view).

## Setup (for the text)
- PX4 v1.17 with the controller as a C++ module (`tiltrotor_ctrl`) at 1 kHz, offboard; Gazebo Harmonic, 1 kHz
  physics, lockstep. Vehicle of Table I; aerodynamics of Section II with the plant coefficients (0.25, 4.8) through a
  Gazebo plugin; Gazebo/PX4 add the 6-DOF rigid body, actuators (motor model, geared tilt servo wn 30 rad/s, zeta
  0.85), sensors and EKF2.
- The law is the same C++ code as a host simulator verified against the Python reference to below 1e-9 (relative).
- Estimation: EKF2 with a motion-capture-like position, velocity and heading (S1-S3); a GPS + barometer run
  (realism). The law reads EKF2 at 100 Hz (position extrapolated with the velocity between samples).
- Measurement processing (not part of the law): the along-track wind is estimated from a pitot tube and the
  aerodynamic model of the law uses the airspeed; for a tail wind the estimate is limited so the airspeed of the
  model stays >= 2 m/s (the model holds for flow from the front).
- Lateral-directional dynamics: a minimal roll/heading/lateral stabilizer (support function, not a contribution).
- Scenarios: S1 nominal; S2 the disturbances of the paper (Delta_x, Delta_z, Delta_theta, Delta_gamma); S3 steady
  head or tail wind 2.5 m/s, 1-cos gusts of 1.5 m/s (3 s) at 12, 32, 60 s, turbulence 0.3 m/s (1 s); GPS = S1 with
  GPS. Each on the straight path of the paper and on a circle of radius 100.3 m (one turn) at constant altitude.

## Main numbers (straight path, ground truth, mean +- std of 5)
| scenario | max e_x [m] | max e_z [m] | RMS e_z cruise [mm] | param. err. | max e_theta fwd/back [deg] |
|---|---|---|---|---|---|
| S1 | 0.048 +- 0.021 | 0.031 +- 0.002 | 4.4 | 0.009 | 0.54 / 0.29 |
| S2 | 0.148 +- 0.016 | 0.060 +- 0.009 | 25.9 | 0.017 | 0.90 / 0.74 |
| S3 head | 0.069 +- 0.022 | 0.073 +- 0.014 | 30.6 | 0.028 | 0.62 / 0.61 |
| S3 tail | 0.071 +- 0.008 | 0.268 +- 0.038 | 62.8 | 0.085 | 1.27 / 0.62 |
| S1 GPS | 0.167 +- 0.016 | 0.205 +- 0.033 | 150.3 | 0.018 | 0.46 / 0.40 |

Reference (Python, measured): S1 0.022 / 0.031 m, 1.9 mm, 0.006, 0.41 / 0.33 deg; S2 0.153 / 0.050 m, 20.0 mm,
0.002, 0.84 / 0.83 deg. Tilt error below 0.1 deg in every flight. Parameter error below 5 % at 45.6 s in S1
(reference 39.8 s). Circle: S1 0.037 / 0.036 m, S2 0.174 / 0.054 m (full tables in `tables_*.md`).

## Figures
- `sitl_snapshots`: representative figure, the tilt-rotor in Gazebo (S1, world without markers) at (a) hover,
  (b) forward transition at gamma = 45 deg, (c) cruise, (d) back transition at the largest tilt past vertical
  (braking), with the speed, tilt and pitch of the same flight and the four instants marked; the stills alone are
  `sitl_snapshots_1..4.png` (graphical abstract). Script `scripts/sitl_snapshot_fig.py`.
- `sitl_s1_translational`: S1 run 1 against the reference: speed, altitude, errors, thrust (paper Fig. 2 style).
- `sitl_s1_inner`: S1 tilt and pitch loops (paper Fig. 3 style).
- `sitl_s1_cl_hat`: lift estimates of the 5 S1 runs and the GPS run against the reference.
- `sitl_s2_translational`: S2 run 1 against its reference.
- `sitl_s3_tail_translational`: tail wind run 1 (largest altitude error, at t ~ 14.5 s).
- `sitl_wind`: pitot wind estimate against the applied along-track wind, (a) head, (b) tail.
- `sitl_cl_hat_all`: lift estimates of every run, S1, S2, S3 head and tail, straight path and circle.
- `sitl_circle`: circle, e_x, e_z and radial deviation of run 1 per scenario.

## Points for the discussion
- Lift convergence follows Theorem 1(ii): the forward transition, flown level, hardly changes alpha (rank-one
  regressor), so the coefficients converge only after the back transition provides the rank condition (S1: 5 % at
  45.6 s). Under S2 disturbances and wind the estimates stay in the residual set, not at the true values.
- Head wind: with the pitot airspeed the estimates stay near the true values (without it they went to the bound of
  the projection box and e_z reached 0.62 m).
- Tail wind: the pitot reads the airspeed only above 2 m/s, so until t ~ 14 s the law flies with zero wind; with the
  12 s gust this gives the largest altitude error (0.27 m).
- GPS: altitude error from the GPS/barometer height (cruise offset +103 to +187 mm between runs).
- Circle with wind: radial drift up to 2.9 m (head start) and 6.9 m (tail start) from the minimal lateral
  stabilizer; outside the scope of the longitudinal law.
- Supplementary video: `results/video_supp/supplementary_video.mp4` (3:59, narrated).
