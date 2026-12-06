# Aerodynamic wrench and state applied by the TiltrotorAeroSystem Gazebo plugin (paper eqs. (2)-(3) with the plant
# coefficients), forwarded by gz_bridge. Ground truth for the adaptation (true lift) and the aero checks.

uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # simulation time of the physics step (microseconds)
float32[3] force_ned      # aerodynamic force, NED frame [N]
float32[3] torque_frd     # aerodynamic moment about the CoM, body FRD frame [N m]
float32 alpha             # angle of attack of the wing (fuselage alpha + i_w) [rad]
float32 qbar              # dynamic pressure [Pa]
float32 airspeed          # |air-relative velocity in the body x-z plane| [m/s]
float32 cl                # lift coefficient (plant)
float32 cd                # drag coefficient
float32 cm                # pitching moment coefficient (nose up positive)
float32 delta_e           # elevator deflection, positive nose up [rad]
float32 delta_a           # aileron deflection, positive rolls the right wing down [rad]
float32[3] wind_ned       # wind used by the plugin, NED [m/s]
