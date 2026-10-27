# SITL report: tilt-rotor transition controller in PX4 (paper 1)

Status: 2026-10-27 (final campaign F3 with the regularized law of paper v23, Section 12). Pack v18b (`spec/tiltrotor_pack/`), PX4 v1.17.0 own clone, branch `tiltrotor-transition`.
Software-in-the-loop report, extended scenario by scenario.

## 1. Versions
| item | version |
|---|---|
| PX4 | v1.17.0 + module `tiltrotor_ctrl`, airframes 4070 / 4071 (commit in `PX4-Autopilot`, branch `tiltrotor-transition`) |
| Gazebo | gz-sim 8.15 (Harmonic), 1 kHz physics, lockstep |
| vehicle | `tiltrotor_t1` from `scripts/make_model.py` (Table I; support values in the README) |
| reference | pack v18b `sim_tiltrotor.py`, `reference_measured_nominal.csv` (S1), `reference_measured.csv` (S2) |

## 2. Corrections of the simulation environment
Found while flying the module; none changes the law or the paper model. All are in the airframe, the model
generator or gz_bridge, each with a comment.

| # | problem (measured) | correction |
|---|---|---|
| 1 | Servo outputs are integers (mixer `uint16`, range 0..1000): a tilt command toggled between two steps of 0.12 deg, and the gz `JointPositionController` (PD on the error) turned each step into a 0.10 rad/s kick of the joint rate. The tilt loop and, through the measured tilt rate in dot theta_d, the pitch loop chattered at 70 Hz (sigma_theta std 0.065 vs 0.0012 in the reference). | `SIM_GZ_SV_MIN/MAX` 0..60000 (0.002 deg per step), disarmed/failsafe values rescaled; metadata limit in gz_bridge `module.yaml` raised to 65535. Angles unchanged. |
| 2 | The MC land detector reads `vehicle_thrust_setpoint`, which nobody publishes with direct actuators: it reported "landed" in flight and disarmed the vehicle during the takeoff. | `COM_DISARM_LAND -1`, `COM_DISARM_PRFLT -1`; the module detects the touchdown by height, the flight script disarms. |
| 3 | The ESC arming check of the failure detector raced with the first `actuator_motors` of the module (intermittent "ESC failure" disarm right after arming). | `FD_ESCS_EN 0`. |
| 4 | gz NavSat converts the world position with the WGS84 ellipsoid, EKF2 projects on a 6371 km sphere: east-west scale differs by 0.28 % at 47.4 deg (1.8 m of x error over the 630 m of the profile, against ground truth). | The vehicle spawns heading north (`PX4_GZ_MODEL_POSE` yaw 90 deg ENU in `scripts/sitl.sh`): north-south scales agree to 0.015 %. |
| 5 | EKF2 airspeed and sideslip fusion (enabled by `rc.vtol_defaults`) produced a false wind of 0.76 m/s without wind and biased the velocity used by the law. | `EKF2_ARSP_THR 0`, `EKF2_FUSE_BETA 0`. |
| 6 | EKF2 gravity-vector fusion assumes that the accelerometer measures only gravity; with lift and transitions it biased the vertical accelerometer bias (vertical velocity bias 0.2-0.26 m/s, z offset of the same size through xi4 = 0). | `EKF2_IMU_CTRL 3` (4070). |
| 7 | EKF2 traded tilt for accelerometer bias: 4071 (position-only aiding) already on the ground before arming (0.07 -> 0.26 m/s^2, 1.5-2.6 deg of roll/pitch error in flight); 4070 in the profile (pitch error 0.35 -> 5.4 deg, x oscillation of 3 m). The gz IMU accelerometer bias is a 0.006 m/s^2 random walk. | `EKF2_IMU_CTRL 1` (gyro bias only) in both: 4071 attitude error 0.2 deg RMS, 0.5 deg max. |
| 9 | `trc_debug` had a uORB queue of 1: the logger lost 11 % of the 1 kHz messages without counting dropouts; the law states and positions were logged in float32. | `ORB_QUEUE_LENGTH 16` (0.007 % gaps); positions, velocities and law states in float64 (exact ULog replay). |
| 8 | Default `IMU_GYRO_RATEMAX` 400 gave `vehicle_angular_velocity` at 333 Hz; `EKF2_GPS_DELAY` 110 ms with the delay-free gz GPS lags the EKF. | `IMU_GYRO_RATEMAX 1000`, `EKF2_GPS_DELAY 0`, `EKF2_ASP_DELAY 0`. |
| 10 | With tail wind in hover the flow reaches the wing from behind (alpha near +-180 deg). The aero plugin clamped alpha to alpha_max = 0.6 rad, so the lift kept its full value and flipped sign with the small vertical air velocity: +-5.5 N (a quarter of the weight) in hover, e_z +-0.7 m (runs `S3v19pre_*`). | Reversed flow (`alpha_rev` 2.0 rad < \|alpha\| <= pi, alpha wrapped): CL, CD - CD0 and the angle-of-attack part of Cm fade linearly to 0 at pi; the force is continuous (0.15-0.39 N in the same hover). S1 and S2 reach \|alpha\| <= 1.78 rad: unchanged. |
| 11 | Correction 2 left the land detector without its input: with direct actuators nobody publishes `vehicle_thrust_setpoint`, the detector reported landed / at rest in flight and EKF2 fused zero velocity and a zero gyro bias update; in GPS runs the heading drifted. | The module publishes `vehicle_thrust_setpoint` (50 Hz while engaged): normalized thrust sum T / (4 T_max) along the rotor axis (x = T_n sin gamma, z = -T_n cos gamma). Landed flag 0 in flight. |
| 12 | The gz Harmonic magnetometer, through the axis mapping of gz_bridge, did not follow the pitch of the vehicle (gz-sim PR #2460): body x component 0.218 at -8.3 deg pitch instead of 0.277; EKF2 heading error +8 deg in hover to -16 deg in the back transition (GPS airframe 4070). | gz magnetometer removed from the model, PX4 `sensor_mag_sim` (`SENS_EN_MAGSIM 1`, 4070): heading error below 1 deg (max 2.1 deg). |
| 13 | The gz `air_speed` system computes the airspeed from the link velocity only: it ignores the wind of `TiltrotorAeroSystem` (no wind in `libgz-sim8-air-speed-system`). | Pitot simulated by `TiltrotorAeroSystem` with the same air-relative velocity as the aero forces: dp = rho/2 v_ax \|v_ax\| + noise (1 Pa, 100 Hz, own seed, so the turbulence realization is unchanged), published as `gz.msgs.AirSpeed` on the topic of the PX4 airspeed link; the airspeed link of the model is kept as an inert link (same mass and inertia). |

## 3. Support models of the vehicle (not in the paper)
- Tilt and control-surface servos (2026-10-21): geared position servo, gz system `TiltrotorServoSystem`. The
  command response is the identified second order (wn 30 rad/s, zeta 0.85, integrated by RK4 at every physics step)
  and the joint is driven to it by a velocity command, so the fuselage motion does not back-drive the joint. With the
  previous `JointPositionController` PD the tilt assemblies lagged the fuselage pitch (relative response
  -theta_ddot / (s^2 + 2 zeta wn s + wn^2), 0.74 at 6 Hz); the measured tilt rate then entered sigma_gamma and dot
  theta_d (in hover theta_d = gamma - phi*) and closed a 6.2 Hz limit cycle (sigma_theta std 0.029). Identified again
  (`results/identification/actuator_fit_geared.txt`): tilt and elevator wn 30.4-31.2 rad/s, zeta 0.855-0.866 for
  every step size (5-90 deg), no delay beyond the 1 ms PX4 output -> gz step.
- Rotor drag of the gz motor model off for paper 1 (`rotorDragCoefficient 0`, 2026-10-21); x500 value 8.06e-5
  measured in the tunnel (README) for a later paper.
- Wind of S3 (`TiltrotorAeroSystem`, environment variables `TILTROTOR_WIND`, `TILTROTOR_GUST_DIR`,
  `TILTROTOR_GUST`, `TILTROTOR_TURB`): uniform wind w = w0 + (g(t_p) + u) e with steady w0, discrete 1-cos gusts g on
  the profile time t_p of the module (forwarded by gz_bridge in `trc_wrench`, so the gusts fall at the same phase of
  every run) and first-order Gauss-Markov turbulence u (seeded). It enters only the air-relative velocity of the
  aero plugin; the applied wind is logged in `tiltrotor_aero.wind_ned`.
- Along-track wind estimate for the law (measurement processing, not part of the law or the paper; `TRC_WIND_EST`
  1, `TRC_WIND_TAU` 0.5 s, `TRC_WIND_VMIN` 2 m/s): the pitot dp is low-pass filtered (50 ms) and converted to the
  true airspeed along body x, v_a; with the EKF2 velocity v and the path tangent h, w = (v . b - v_a) / (h . b) (b the
  body x axis), low-pass filtered with `TRC_WIND_TAU` and updated only while v_a > `TRC_WIND_VMIN` and h . b > 0.7.
  The aero model of the law (TiltCore `setWind`) and the dynamic pressure of the blending use the air-relative velocity
  v - w; with w = 0 the arithmetic is the reference one (host verification unchanged, 2.2e-9). The paper model holds
  for flow from the front only: a tail wind estimate is limited so that v - w >= `TRC_WIND_VMIN` (w = 0 below that
  ground speed). Without the limit, 2.5 m/s of tail wind gave reversed flow in the model at the end of the back
  transition (ground speed below the wind), C_La went to its lower bound and the vehicle flipped near hover in 5 of
  10 runs (campaign F1, superseded). With tail wind the estimate starts only when v_a passes 2 m/s (t ~ 14 s, ground
  speed ~ 4.5 m/s), so the forward transition until then flies with w = 0.
- Lateral-directional stabilizer of the module: roll and heading hold (PD) with a weak lateral position loop through
  the roll reference (limit 5 deg); in-pair differential thrust (lateral arm and rotor drag torques, blended with
  gamma) and elevons with the blending of eq. (44). Parameters `TRC_ROLL_*`, `TRC_YAW_*`, `TRC_LAT_*`.

## 4. State estimation
| airframe | use | position source | rate / latency to the law |
|---|---|---|---|
| 4071 `gz_tiltrotor_t1_mocap` | S1/S2 targets | EKF2 fusing the gz pose of base_link as external vision (OdometryPublisher 200 Hz, 3 mm white noise added by gz_bridge), height from vision, no GPS / magnetometer / barometer fusion | `vehicle_local_position` 100 Hz (EKF2 output, sample age 0-10 ms, extrapolated with the velocity by the module, pack 5c); EKF2 minus vision pose 3 mm RMS per axis; no measurable lag at the 33 Hz at which the vision pose is logged |
| 4070 `gz_tiltrotor_t1` | realism run | EKF2 with gz GPS (30 Hz) and barometer | `vehicle_local_position` 100 Hz |

Common to both: EKF2 accelerations (`vehicle_local_position` ax, az) 1-7 ms after the raw accelerometer (4 ms
typical), held with the position sample; `vehicle_angular_velocity` 4-5 ms after the raw gyro (IMU_GYRO_CUTOFF 40 Hz,
left as is; with 200 Hz the lag is 0.75 ms and the S1 pitch errors do not change, see Section 7).

## 5. Verification (SPEC Section 3)
- Host simulator (pack 11.1): `sim_host/verify.sh` -> `results/host/verify.txt`. Row replay of every reference CSV
  <= 2.2e-9 relative except the signals amplified by sqrt|sigma| or second differences; closed loop against both
  measured references with identical SPEC 9 metrics; continuous reference: states to 1e-8, identical metrics.
- Verification 5.5 (hover, `results/module/hover_mocap_geared.json`): T of the module 19.605 N = `actuator_motors`
  19.605 N = ESC k_T w^2 19.605 N (w = 1000 sqrt(v) to 1e-5), gz rotor speeds 19.613 N, m g 19.613 N.
- Delays of the output path: IMU sample -> `actuator_motors` / `actuator_servos` 0 ms (lockstep), ->
  `actuator_outputs` 0 ms (p99 1 ms), + gz 1-2 ms (motors), 1 ms (servos): total 1-2 ms, below the 5 ms of the
  pack. Module, outputs and joint states at 1000 Hz.
- ULog replay through the host core (SPEC 3.2): `sim_host/replay_ulog` (`results/sitl/<run>.csv` from
  `scripts/ulog_to_ref.py`), the memory-record rule of the module reproduced from the sample times. On `S1_gps_2`
  (float64 log): every column within 2e-5 relative except u_gamma (2e-3, sqrt|sigma_gamma| amplification of the
  float32 tilt measurements); adaptation memory identical at every step. Since the pitot wind (Section 10) the
  table carries `wind_hat` and the TRC_WIND_EST / TRC_WIND_VMIN parameters, and the replay applies the tail-wind limit
  of the module; since the memory rule of v23 (replacement only of samples entered for >= tau_m) the replay
  rebuilds t in double from the integer microseconds of timestamp_sample (the float32 t column moved the replacement
  instants by one record and the memory diverged). F3 (`F3_s1_1`, `F3_s2_1`, `F3_s3_tail_1`, `F3_gps_1`): every
  column below 1e-4 relative except the tilt loop (u_gamma up to 5e-3, sigma_gamma 1.2e-4); estimates 6e-6; memory
  sizes identical at every step.

## 6. Answers to Q1-Q9 (pack Section 10)
- Q1: paper x = cos(psi0) N + sin(psi0) E, z = -D, origin at the engagement point, psi0 = EKF2 heading at
  engagement (vehicle spawned heading north, psi0 ~ 0). The lateral position y = -sin(psi0) N + cos(psi0) E feeds only
  the stabilizer.
- Q2: theta_paper = Euler pitch of `vehicle_attitude` (FRD/NED, nose up positive), measured equal in sign to the
  reference along the profile (theta -9.4 deg at t ~ 53 s in both); q_paper = Euler pitch rate
  w_y cos(phi) - w_z sin(phi) from `vehicle_angular_velocity`.
- Q3: positive tilt joint tilts the rotor toward the nose, zero = rotors vertical (milestone (a)); the law uses the
  mean of the four measured joints (`tiltrotor_joints`, 1 kHz).
- Q4: `vehicle_local_position` ax, az (EKF2 velocity derivative), 100 Hz, 1-7 ms after the raw accelerometer.
- Q5: world g 9.80665; the module uses `TRC_G` 9.80665, the host comparison 9.81; i_w kept at the geometric value of
  the model (trim with 9.81, 4.9385 deg).
- Q6: k_T 1e-5, w_max 1000 rad/s, thrust 10 v N per rotor (THR_MDL_FAC 1), hover 19.605 N vs m g 19.613 N.
- Q7: elevator = the tilt servo (geared model above).
- Q8: own plugin `TiltrotorAeroSystem` realizes eqs. (2)-(3), C_m(alpha) and C_m_delta exactly (tunnel: 1 mN, 1 mN m).
- Q9: see Section 4.

## 7. S1 and S2 with pack v19 (2026-10-22)
Pack v19: accelerations for zeta (19) and dot theta_d = filtered derivative of the held EKF2 velocity
(tau 10 ms, `TRC_ACC_SRC 1`), the processing the real vehicle will have. Host against the v19 CSVs: closed loop 2.2e-9,
identical metrics (`results/host/verify.txt`).

Airframe 4071: EKF2 fuses the mocap position, velocity and yaw (`EKF2_EV_CTRL 15`, mocap = isolate the law from
the estimation error). With position and yaw only, EKF2 flew with its velocity 7.7 cm/s below the rate of its own
position in cruise (0.55 %, the residual tilt acting as a constant acceleration); with d theta_d / dx ~ -0.3 rad/m that
biased dot theta_d by -0.013 rad/s and the pitch error by -0.18 deg (`S1v19_mocap_*`, superseded). Located by replaying
the log with each input of the directional derivative replaced (accelerations by the ground truth, gamma_dot by the
derivative of gamma, the adaptation rate term off): none removed the bias; the EKF2 velocity did.

Ground truth, mean of 3 runs (`results/sitl/S1_summary.md`, `S2_summary.md`, figures in `results/sitl/figs/`):
| | max|e_x| [m] | max|e_z| [m] | RMS e_z cruise [mm] | param. err. | t to 5 % [s] | max|e_gamma| [deg] | max|e_theta| fwd/back [deg] |
|---|---|---|---|---|---|---|---|
| S1 SITL (mocap) | 0.046 | 0.025 | 2.6 | 0.003 | 41.6 | 0.05 | 0.52 / 0.29 |
| S1 target (reference_measured_nominal v19) | 0.022 | 0.037 | 1.0 | 0.011 | 39.7 | 0.04 | 0.41 / 0.33 |
| S2 SITL (mocap) | 0.167 | 0.055 | 25.9 | 0.010 | 46.6 | 0.04 | 0.89 / 0.76 |
| S2 target (reference_measured v19) | 0.153 | 0.056 | 20.8 | 0.003 | 46.0 | 0.04 | 0.85 / 0.83 |

S2 chain check (`scripts/s2_check.py`): the prediction error of the lift measurement against the requested
disturbance has slope 0.99 for Delta_x in the three runs and 0.60 for Delta_z (r 0.36), the same as the reference
(1.00 and 0.61, r 0.41): the force is applied in full, with the right sign and frame. Delta_gamma enters the tilt
servo model as an acceleration, as in the reference. CPU load of other processes below 0.2 cores in all runs (guard
6); one run (`S1v19_mocap_1`) had two logger dropouts (55 and 134 ms) and one 6 ms step of the module.

GPS realism (4070, same measurement processing, 3 runs, reported apart): run 1 flew the profile (ground truth e_x
0.51 m, e_z 0.12 m, RMS e_z cruise 72 mm, parameter error 0.046, pitch 1.41 / 0.72 deg); runs 2 and 3 diverged at the
start of the profile (t 4-8 s): the GPS-aided EKF2 velocity lagged the motion (at t + 4 s: EKF2 vN -0.07 m/s, true
-1.17 m/s), e_x grew to 2-6 m, theta_d saturated at 25 deg and the vehicle hit the ground. GPS: 30 Hz, eph 0.9 m,
velocity variance 0.4. The lift estimates of run 1 are in `S1_cl_hat.pdf`.

## 8. S3 wind (2026-10-22)
Mocap airframe 4071, pack v19 law and measurement, 3 runs per direction. Wind along the flight direction (north):
steady 2.5 m/s head or tail, three 1-cos gusts of 1.5 m/s and 3 s in the direction of the mean wind at profile times
12 s (forward transition), 32 s (cruise) and 60 s (back transition), turbulence 0.3 m/s with 1 s correlation, seed =
run number. Applied wind checked in the ULog (head run 1: mean -2.53..-2.63 m/s north outside the gusts, std
0.24-0.30, gust windows -3.46 m/s mean; cruise airspeed 16.7 m/s at 14 m/s ground speed). No reference exists for S3;
S1 is the comparison. CPU load of other processes below 6 cores before every run (tail run 1: 0.4 before, 14.5
after; its metrics agree with runs 2 and 3).

| scenario (ground truth, mean of 3) | max\|e_x\| [m] | max\|e_z\| [m] | RMS e_z cruise [mm] | param. err. | max\|e_gamma\| [deg] | max\|e_theta\| fwd/back [deg] |
|---|---|---|---|---|---|---|
| S3 head wind | 0.205 | 0.618 | 250 | 0.250 | 0.05 | 0.58 / 0.45 |
| S3 tail wind | 0.229 | 0.314 | 98 | 0.376 | 0.05 | 0.80 / 0.64 |
| S1 (mocap, no wind) | 0.046 | 0.025 | 2.6 | 0.003 | 0.05 | 0.52 / 0.29 |

Mechanism. The law takes the airspeed as the inertial speed (pack: wind is a disturbance), so with a steady wind
the true dynamic pressure is ((14 +- 2.5)/14)^2 = 1.39 (head) or 0.68 (tail) times the modeled one. The composite
adaptation absorbs it into the lift parameters: head wind drives both estimates to the upper bound of the projection
box (C_L0 1.40, C_La 1.25 times the true values, box [0.1, 0.35] x [3, 6]) by t = 16 s, tail wind drives C_La to the
lower bound (0.63) and C_L0 to 0.76-0.79. The parameter error therefore measures the wind, not a failure of
convergence. At the bound the lift excess of the head wind is not fully compensated and the gusts add 30 % more:
max |e_z| in the gust windows 0.35-0.41 m (12 s), 0.56-0.65 m (32 s, cruise), 0.12-0.17 m (60 s); outside the gusts
0.27-0.28 m (head), 0.12-0.17 m (tail). In hover the lift regressor is zero and a head wind leaves a 12-17 cm altitude
offset (lift of the wing at 2.5 m/s, 0.5-1.2 N); tail wind 4-6 cm. Pitch and tilt loops are hardly affected (e_gamma
as in S1, e_theta up to 1.0 deg). Figures `results/sitl/figs/S3_{head,tail}_2_*.pdf`, videos of run 1 in
`results/sitl/videos/`, tables `results/sitl/S3_{head,tail}_summary.md`.


## 9. Circle at constant altitude (video demonstration, 2026-10-22)
Support function, not part of the law or the paper's scenarios: `TRC_PATH 1` flies the nominal profile along a circle
through the engagement point, tangent to the engagement heading (`TRC_CIRC_R` 100.27 m = 630 m / 2 pi, one turn;
`TRC_CIRC_DIR` 1, left). The wrapper gives the law the arc length as x and the radial deviation as the lateral y
(TiltCore unchanged); the lateral stabilizer takes the tangent as heading reference with the yaw rate v/R and the
coordinated-turn bank atan(v^2/(R g)) as feedforwards (bank limit 0.45 rad; the lateral correction keeps
`TRC_PHI_MAX`). `TRC_PATH 0` (default) is the straight path of S1-S3, unchanged. Mocap airframe 4071, two flights
(test `circle_test`, video `logs/video/circle`): max |e_x| 9.1 / 11.8 cm, max |e_z| 3.1 / 3.5 cm, radial deviation
below 0.6 m, bank 11.5 deg in cruise (11.3 predicted), max |e_theta| 0.52 deg, end of the profile 0.2-0.3 m from the
start point. The ground truth of `ulog_to_ref.py` uses the same projection (`x_gt` arc length, `y_gt` radial).
Videos: `scripts/record_videos.sh circle`, clip `results/videos/circle.mp4`, segment 04 of the supplementary video.

Arc-length rate (2026-10-23): the projection of the velocity on the tangent is scaled by R / rho (rho the distance to
the center), so that dx/dt is the rate of the arc length at radius R also off the circle; without it a radial offset
(crosswind) biased dx/dt and e_x by up to 0.55 m. The lateral stabilizer is the minimal support function of Section 3:
with the wind fixed in the world the vehicle meets it head on, across and from behind in one lap, and the crosswind
shows as radial drift (Section 11); the along-track wind estimate does not see the cross component. Videos with three
cameras (follow, far follow with the circle drawn on the ground, whole circle with the phases colored) in
`results/videos/circle.mp4` (nominal) and `circle_wind.mp4` (2.5 m/s, gusts, turbulence).


## 10. Pitot wind estimate, land detector and magnetometer (2026-10-23)
Corrections 11-13 of Section 2 and the wind estimate of Section 3. S3 head wind, seed 1, ground truth: without the
estimate max |e_x| 0.244 m, max |e_z| 0.653 m, RMS e_z cruise 241 mm, final estimates (0.318, 6.00) (upper bound of
the box); with it 0.082 m, 0.154 m, 35 mm, (0.245, 4.70). The estimate follows the applied along-track wind within the
filter lag (`results/sitl/figs/F2_wind.pdf`); without wind it stays within +-0.1 m/s. GPS airframe 4070: before
corrections 11-12, 2 of 3 runs diverged at the start of the profile (Section 7); after them, 3 of 3 runs flew and the
EKF2 heading error stayed below 1 deg (max 2.1 deg).

## 11. Final campaign F2 (2026-10-24)
PX4 `a47991d07a` (tail wind limit of Section 3), `scripts/campaign.sh F2 <line|circle> <scenario> 1 2 3 4 5`, 50
runs, seed = run number for the wind, all completed (no timeout, no forced disarm); CPU load of other processes below
1 core before every run. Scenarios as in Sections 7-8 (S3: 2.5 m/s, gusts 1.5 m/s at 12, 32 and 60 s, turbulence 0.3
m/s), wind estimate on; GPS = airframe 4070 nominal. Table: `scripts/campaign_summary.py F2` ->
`results/sitl/F2_summary.md`; S1 and S2 against their targets with every SPEC 9 metric in
`results/sitl/F2_S1_vs_target.md`, `F2_S2_vs_target.md`.

### Straight line (y = lateral deviation)

| scenario | max\|e_x\| [m] | max\|e_z\| [m] | RMS e_z cruise [mm] | param. err. | max\|e_gamma\| [deg] | max\|e_theta\| fwd [deg] | max\|e_theta\| back [deg] | max\|y\| [m] |
|---|---|---|---|---|---|---|---|---|
| S1 nominal (mocap) | 0.043 +- 0.008 | 0.031 +- 0.004 | 4.5 +- 1.9 | 0.012 +- 0.006 | 0.05 +- 0.00 | 0.52 +- 0.03 | 0.30 +- 0.04 | 0.55 +- 0.13 |
| S2 disturbances (mocap) | 0.154 +- 0.010 | 0.058 +- 0.005 | 25.7 +- 1.8 | 0.029 +- 0.007 | 0.05 +- 0.00 | 0.91 +- 0.04 | 0.75 +- 0.03 | 0.50 +- 0.11 |
| S3 head wind (mocap) | 0.059 +- 0.012 | 0.080 +- 0.010 | 32.1 +- 4.9 | 0.036 +- 0.023 | 0.05 +- 0.00 | 0.61 +- 0.07 | 0.62 +- 0.07 | 0.56 +- 0.17 |
| S3 tail wind (mocap) | 0.086 +- 0.021 | 0.283 +- 0.041 | 69.3 +- 19.3 | 0.084 +- 0.038 | 0.05 +- 0.00 | 1.35 +- 0.08 | 0.59 +- 0.18 | 0.54 +- 0.12 |
| S1 nominal (GPS) | 0.154 +- 0.009 | 0.154 +- 0.028 | 72.5 +- 34.8 | 0.037 +- 0.015 | 0.05 +- 0.00 | 0.60 +- 0.14 | 0.48 +- 0.10 | 0.77 +- 0.21 |

### Circle (TRC_PATH 1) (y = radial deviation)

| scenario | max\|e_x\| [m] | max\|e_z\| [m] | RMS e_z cruise [mm] | param. err. | max\|e_gamma\| [deg] | max\|e_theta\| fwd [deg] | max\|e_theta\| back [deg] | max\|y\| [m] |
|---|---|---|---|---|---|---|---|---|
| S1 nominal (mocap) | 0.036 +- 0.011 | 0.038 +- 0.005 | 5.4 +- 3.1 | 0.009 +- 0.005 | 0.05 +- 0.00 | 0.50 +- 0.05 | 0.34 +- 0.05 | 0.62 +- 0.04 |
| S2 disturbances (mocap) | 0.162 +- 0.009 | 0.054 +- 0.004 | 25.4 +- 0.5 | 0.026 +- 0.012 | 0.05 +- 0.00 | 0.87 +- 0.04 | 0.77 +- 0.05 | 1.20 +- 0.05 |
| S3 head wind (mocap) | 0.179 +- 0.019 | 0.104 +- 0.016 | 43.1 +- 6.7 | 0.046 +- 0.019 | 0.05 +- 0.00 | 0.66 +- 0.05 | 0.69 +- 0.09 | 3.02 +- 0.24 |
| S3 tail wind (mocap) | 0.202 +- 0.024 | 0.262 +- 0.042 | 34.1 +- 4.3 | 0.120 +- 0.040 | 0.05 +- 0.00 | 1.26 +- 0.10 | 0.56 +- 0.12 | 6.32 +- 1.12 |
| S1 nominal (GPS) | 0.407 +- 0.026 | 0.177 +- 0.079 | 92.6 +- 47.7 | 0.025 +- 0.016 | 0.05 +- 0.00 | 0.58 +- 0.14 | 0.55 +- 0.23 | 0.86 +- 0.09 |

Against the targets (mean of 5, ground truth): S1 0.043 / 0.031 m, RMS e_z cruise 4.5 mm, parameter error 0.012,
5 % at 42.9 s, pitch 0.52 / 0.30 deg (target 0.022 / 0.037 m, 1.0 mm, 0.011, 39.7 s, 0.41 / 0.33 deg); S2 0.154 /
0.058 m, 25.7 mm, 0.029, pitch 0.91 / 0.75 deg (target 0.153 / 0.056 m, 20.8 mm, 0.003, 0.85 / 0.83 deg).

Reading.
- S1 and S2 reproduce the earlier 3-run results (Section 7) on 5 runs; the circle changes S1 and S2 by less than 1 cm.
- Head wind: with the estimate the lift parameters stay inside the box and converge near the true values (parameter
  error 0.036, against 0.250 at the bound without it, Section 8); max |e_z| 0.080 m against 0.618 m.
- Tail wind: max |e_z| 0.283 m, at t = 14-15 s in every run. The pitot reads the airspeed only once it passes
  2 m/s (ground speed ~ 4.5 m/s), at the same time as the 12 s gust, so the forward transition flies with w = 0 until
  then and the estimate enters as a step of the modeled airspeed (filter 0.5 s); cruise 69 mm RMS, back transition
  below 9 cm. Without the limit of Section 3 the end of the back transition failed in 5 of 10 runs (F1).
- GPS: the altitude error is the GPS / barometer height (mean cruise offset -21 to +114 mm between runs, eph 0.9 m); on the
  circle e_x 0.41 m is the WGS84 / sphere scale difference of correction 4, which on the circle acts also on the east
  displacement (0.28 % of up to 200 m).
- Circle with wind: the wind is fixed in the world, so in one lap it is head, cross and tail wind. Radial drift up to
  3.0 m (head start) and 6.3 m (tail start) from the minimal lateral stabilizer (heading hold against the
  weathercock, roll limit 5 deg of the lateral correction); the along-track estimate does not see the cross
  component, and with head start C_L0 ends near 0.18 (`F2_cl_hat.pdf` (b)). Support function, documented as such.
- Inner loops: max |e_gamma| 0.05 deg in every scenario; max |e_theta| below 1.4 deg (tail wind, forward transition).

Figures (`results/sitl/figs/`): `F2_<scenario>_1_{translational,inner,trajectory,adaptation}.pdf` (SPEC 8 style, run
1; S1 against reference_measured_nominal, S2 against reference_measured, S3 and GPS against the nominal reference),
`F2_S1_cl_hat.pdf` (S1 estimates of 5 runs and GPS against the target), `F2_wind.pdf` (estimate against applied
along-track wind, S3 head and tail), `F2_cl_hat.pdf` (estimates of every run, line and circle), `F2_circle.pdf`
(circle e_x, e_z, radial deviation, run 1). The circle videos (Section 9) were recorded with `5c6e9f3179`; the tail
limit acts only below `TRC_WIND_VMIN` + w of ground speed with tail wind, which the circle video (head wind at the
start and end, full speed elsewhere) does not reach.


## 12. Final campaign F3: regularized law of paper v23 (2026-10-27)
Law changes (2026-10-26): the aerodynamic model of the controller multiplied by chi(V_a)
(C^3 step 0.5-1.0 m/s) in the allocation, the regressors, f_D of zeta and the nominal moment; smooth projection onto
the same box (layer 2 % of the width, mu = 1e-3); memory samples entering and leaving with C^3 weights over 0.2 s,
memory term normalized by N = 15, replacement only of fully entered samples. Python first (pack and paper
`sim_tiltrotor.py`, references regenerated, old ones in `spec/tiltrotor_pack/archive_v19_refs/`), host
`sim_host/verify.sh` (replay 2.3e-10, closed loop 6.2e-10), then the module (`TiltCore.cpp`).

`scripts/campaign.sh F3 ...`, 50 runs, same order and seeds as F2. In the first pass the machine was loaded (1 to
5 cores of other processes in the line runs and in the first circle runs of S3 tail and S1) and the disk filled
during two runs: late position samples (pos_age > 10 ms) gave steps of 1.4 or 2.8 cm in the EKF2 position (one or two
ms at 14 m/s) in 3 of 5 S1 runs (max |e_x| 0.059 m). Those 32 runs and the 2 truncated ones were flown again on the
idle machine (other cores 0.06-0.28); the tables are from the final set. `results/sitl/F3_summary.md`,
`F3_S1_vs_target.md`, `F3_S2_vs_target.md`.

| scenario (line) | max\|e_x\| [m] | max\|e_z\| [m] | RMS e_z cruise [mm] | param. err. | t to 5 % [s] | max\|e_theta\| fwd/back [deg] | lambda_min fwd / end |
|---|---|---|---|---|---|---|---|
| S1 | 0.048 +- 0.021 | 0.031 +- 0.002 | 4.4 +- 1.8 | 0.009 +- 0.005 | 45.6 | 0.54 / 0.29 | 0.0079 / 1.12 |
| S2 | 0.148 +- 0.016 | 0.060 +- 0.009 | 25.9 +- 1.5 | 0.017 +- 0.012 | 47.5 | 0.90 / 0.74 | 0.0087 / 1.35 |
| S3 head | 0.069 +- 0.022 | 0.073 +- 0.014 | 30.6 +- 3.8 | 0.028 +- 0.012 | 46.4 | 0.62 / 0.61 | 0.068 / 2.25 |
| S3 tail | 0.071 +- 0.008 | 0.268 +- 0.038 | 62.8 +- 13.5 | 0.085 +- 0.025 | 30.9 | 1.27 / 0.62 | 0.103 / 1.22 |
| S1 GPS | 0.167 +- 0.016 | 0.205 +- 0.033 | 150.3 +- 32.7 | 0.018 +- 0.004 | 46.8 | 0.46 / 0.40 | 0.010 / 1.18 |

Circle: S1 0.037 / 0.036 m, S2 0.174 / 0.054 m, S3 head 0.183 / 0.092 m (radial 2.9 m), S3 tail 0.188 / 0.271 m
(radial 6.9 m), GPS 0.395 / 0.181 m. Targets (Python, measured actuators): S1 0.022 / 0.031 m, 1.9 mm, 0.006, 39.8 s,
0.41 / 0.33 deg, lambda_min 0.0056 / 1.10; S2 0.153 / 0.050 m, 20.0 mm, 0.002, 46.3 s.

Margins over the 50 runs (profile state): |theta_d| <= 11.2 deg, |theta| <= 11.2 deg, h' >= 3.96, 0.46 <= T <= 29.9
N, |delta| <= 7.1 deg, pair thrusts in [0.23, 15.1] N, d = qbar + qbar0 cos^2 gamma >= 19.95 Pa; theta_d and delta
never saturate; a single rotor at 0 N only on the circle with wind (head or tail), in the transitions, at most 2.8 %
of the profile (mixer scales the lateral differential). max |e_gamma| below 0.06 deg except `F3_gps_circ_4` (0.087).

Reading.
- Against F2 the regularized law changes the errors by less than the spread between runs; the parameter error is
  equal or smaller (S2 0.029 -> 0.017, tail 0.084 -> 0.085, GPS 0.037 -> 0.018). S1 max |e_x| 0.048 +- 0.021 comes
  from `F3_s1_3` (0.083 m at t = 20 s), where the EKF2 position is 5 cm from ground truth; the law tracks EKF2 (F2 had
  offsets up to +-7 cm too).
- GPS: cruise offset of the estimated height +103 to +187 mm in the five runs (F2: -21 to +114 mm).
- Figures: `paper/tiltrotor_transition_2026/supp/` (`sitl_*_translational.pdf` from run 1, `F3_{wind,cl_hat,circle}.pdf`),
  `results/sitl/figs/F3_S1_cl_hat.pdf`.
