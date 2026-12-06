# Disturbance of scenario S2 (pack Section 7) requested by tiltrotor_ctrl at every control step and forwarded by
# gz_bridge to the TiltrotorWrenchSystem plugin (force and torque at the centre of mass) and to the tilt servos
# (TiltrotorServoSystem, acceleration added to the servo model, as Delta_gamma acts on the joint in the reference).

uint64 timestamp          # time since system start (microseconds)
float32 t                 # paper time of the disturbance [s]
float32[3] force_ned      # m (Delta_x, Delta_z) in the paper frame, as NED force [N]
float32[3] torque_frd     # J Delta_theta about the body pitch axis [N m]
float32 tilt_accel        # Delta_gamma [rad/s^2]
float32[4] delta          # Delta_x, Delta_z [m/s^2], Delta_theta, Delta_gamma [rad/s^2]
