# tiltrotor_ctrl: every signal of the transition law (REF_COLUMNS of the pack reference) at every control step,
# the measurements in the paper frame, the realization and the lateral stabilizer. Paper frame: x forward along the
# heading at engagement, z up, theta nose up, gamma tilt toward the nose. SI units, radians. Position, velocity and
# the law states in float64 (exact ULog replay through the host core).

uint64 timestamp          # time since system start (microseconds)
# queue so that the logger records every step (with length 1 it lost 11 % of the 1 kHz messages, no dropout counted)
uint8 ORB_QUEUE_LENGTH = 16
uint64 timestamp_sample   # vehicle_attitude sample that triggered the step (microseconds)

uint8 STATE_IDLE = 0
uint8 STATE_TAKEOFF = 1
uint8 STATE_HOVER = 2
uint8 STATE_PROFILE = 3
uint8 STATE_LAND = 4
uint8 STATE_TOUCHDOWN = 5
uint8 state
bool airborne
bool new_pos              # a new vehicle_local_position sample arrived in this step
float32 t                 # paper time (from the profile start; time from the state start in the support phases) [s]
float32 dt                # control period [s]

# measurements used by the law (position extrapolated between EKF2 samples, pack 5c)
float64 x
float64 vx
float64 z
float64 vz
float32 theta
float32 q                 # theta rate (Euler)
float32 gamma             # mean of the four measured tilt joints
float32 gamma_dot
float32 ax_meas           # accelerations used by the law (TRC_ACC_SRC: velocity derivative or EKF2)
float32 az_meas
float32 pos_age           # time since the position sample [s]

# reference
float32 x_d
float32 vx_d
float32 ax_d
float32 z_d
float32 theta_ref

# law
float32 u_x
float32 u_z
float32[4] xi
float64 theta_d
float32 theta_d_dot
float32 hprime
float32 thrust            # T [N]
float32 tau               # [N m]
float32 ma_nom
float32 sigma_th
float64 i_th
float32 gamma_d
float32 gamma_d_dot
float32 gamma_d_ddot
float32 sigma_ga
float64 i_ga
float32 u_gamma
float64 cl0_hat
float64 cla_hat
float32 dcl0_hat
float32 dcla_hat
float32 lambda_min
float32[2] zeta
float64 thrust_hat        # T_hat used in zeta (motor model of the commanded thrust)
uint8 mem_size
bool theta_d_sat

# realization
float32 qbar              # dynamic pressure of the air-relative velocity (estimated wind) [Pa]
float32 wind_hat          # along-track wind estimate from the pitot (> 0 tail wind) [m/s]
float32 tas               # pitot true airspeed along the body x axis [m/s]
float32 t_front           # front pair thrust [N]
float32 t_rear
float32 delta             # elevator [rad], > 0 nose up
float32 gamma_cmd         # tilt servo command (double integral of u_gamma) [rad]
float32 gamma_cmd_dot
float32[4] rotor_thrust   # rotors 0..3 [N] (with the lateral differential)
bool thrust_sat           # a rotor at 0 or at its maximum
bool delta_sat
bool gamma_cmd_sat

# lateral-directional stabilizer (support function)
float32 phi
float32 psi_err
float32 y                 # lateral position (right of the path) [m]
float32 vy
float32 phi_d
float32 tau_roll
float32 tau_yaw
float32 aileron           # [rad], > 0 rolls right wing down
