# Joint states of the tiltrotor_t1 Gazebo model (JointStatePublisher), forwarded by gz_bridge.
# Measured tilt for the tilt loop of tiltrotor_ctrl and ground truth for the actuator identification.

uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # simulation time of the physics step (microseconds)
float32[4] tilt           # tilt of rotors 0..3 from the body vertical, positive toward the nose [rad]
float32[4] tilt_rate      # [rad/s]
float32[4] rotor_speed    # rotor speed of rotors 0..3 (joint velocity x rotorVelocitySlowdownSim) [rad/s]
float32 elevator          # elevator joint position [rad]
float32 elevon_left       # [rad]
float32 elevon_right      # [rad]
