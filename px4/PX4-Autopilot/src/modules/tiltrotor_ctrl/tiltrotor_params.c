/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file tiltrotor_params.c
 * Parameters of tiltrotor_ctrl. The law (Table I, gains of pack Section 6) is fixed in TiltCore; these are the
 * flight phases, the measurement processing of pack 5c and the support functions.
 */

/**
 * Command: 1 start the 90 s profile (from hover), 2 land (hover or after the back transition)
 * @value 0 none
 * @value 1 start profile
 * @value 2 land
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_CMD, 0);

/**
 * Scenario S2: disturbances of the paper (pack Section 7) applied in Gazebo during the profile
 * @boolean
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_DIST, 0);

/**
 * Gravity used by the law (world value; 9.81 only for the comparison against the pack CSVs)
 * @unit m/s^2
 * @decimal 5
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_G, 9.80665f);

/**
 * Takeoff height (z_d of the paper)
 * @unit m
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_TKO_ALT, 20.0f);

/**
 * Takeoff duration (quintic)
 * @unit s
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_TKO_T, 25.0f);

/**
 * Landing duration (quintic)
 * @unit s
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_LND_T, 25.0f);

/**
 * Extrapolate the position between EKF2 samples with the velocity (pack 5c)
 * @boolean
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_POS_EXT, 1);

/**
 * Use T_hat (commanded thrust through the motor model) in the lift measurement zeta (pack 5c)
 * @boolean
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_T_HAT, 1);

/**
 * Source of the accelerations for zeta (19) and dot theta_d
 *
 * 0: EKF2 ax, az (held); 1: filtered derivative of the held EKF2 velocity (pack 5c, v19).
 *
 * @value 0 EKF2
 * @value 1 velocity derivative
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_ACC_SRC, 1);

/**
 * Time constant of the filtered velocity derivative (TRC_ACC_SRC 1)
 * @unit s
 * @decimal 4
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_ACC_TAU, 0.010f);

/**
 * Dynamic pressure of the torque split, eq. (44) [Pa]
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_QBAR0, 20.0f);

/**
 * Motor model of T_hat: time constant rising
 * @unit s
 * @decimal 4
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_TAU_UP, 0.0125f);

/**
 * Motor model of T_hat: time constant falling
 * @unit s
 * @decimal 4
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_TAU_DN, 0.025f);

/**
 * Maximum thrust per rotor (actuator_motors 1); Tmax of the law = 4 x this
 * @unit N
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_ROT_TMAX, 10.0f);

/**
 * Lateral offset of the rotors (support value)
 * @unit m
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_LY, 0.35f);

/**
 * Rotor drag torque / thrust (support value, CA_ROTORn_KM)
 * @unit m
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_KM, 0.02f);

/**
 * Wing span (support value)
 * @unit m
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_SPAN, 1.2f);

/**
 * Roll moment derivative of the aileron (support value of the aero plugin)
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_CLDA, 0.3f);

/**
 * Roll inertia (support value)
 * @unit kg m^2
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_JXX, 0.08f);

/**
 * Yaw inertia (support value)
 * @unit kg m^2
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_JZZ, 0.12f);

/**
 * Roll hold: angle gain
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_ROLL_P, 25.0f);

/**
 * Roll hold: rate gain
 * @unit 1/s
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_ROLL_D, 10.0f);

/**
 * Heading hold: angle gain
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_YAW_P, 9.0f);

/**
 * Heading hold: rate gain
 * @unit 1/s
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_YAW_D, 6.0f);

/**
 * Lateral position loop: position gain (roll reference = -(k y + kv vy) / g)
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_LAT_K, 0.3f);

/**
 * Lateral position loop: velocity gain
 * @unit 1/s
 * @decimal 3
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_LAT_KV, 0.8f);

/**
 * Lateral position loop: roll reference limit
 * @unit deg
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_PHI_MAX, 5.0f);

/**
 * Path of the profile: 0 straight line, 1 circle
 *
 * Support function (not part of the law): with 1 the paper frame becomes the frame of a circle through the
 * engagement point, tangent to the engagement heading; the law receives the arc length as x and the radial
 * deviation as the lateral y, and the lateral stabilizer follows the tangent with coordinated-turn feedforwards.
 * @min 0
 * @max 1
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_PATH, 0);

/**
 * Circle path: radius (630 m / 2 pi closes one turn with the profile of the paper)
 * @unit m
 * @min 20
 * @decimal 2
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_CIRC_R, 100.27f);

/**
 * Circle path: turn direction, 1 left (counter-clockwise from above), -1 right
 * @min -1
 * @max 1
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_CIRC_DIR, 1);

/**
 * Along-track wind estimate from the pitot used by the law
 *
 * Measurement processing (not part of the law): the aerodynamic model of the law takes the air-relative velocity
 * v - w, with w the along-track wind estimated from the pitot (true airspeed along the body x axis) and the EKF2
 * velocity. 0: w = 0 (the law uses the inertial velocity, as in the reference). The estimate is logged in both cases.
 * @value 0 off
 * @value 1 on
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_INT32(TRC_WIND_EST, 1);

/**
 * Time constant of the wind estimate low-pass filter
 * @unit s
 * @decimal 2
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_WIND_TAU, 0.5f);

/**
 * Minimum pitot airspeed (flow from the front) to update the wind estimate
 *
 * Also the minimum air-relative speed of the law: a tail wind estimate is limited to v - TRC_WIND_VMIN (0 below).
 * @unit m/s
 * @decimal 1
 * @group Tiltrotor Ctrl
 */
PARAM_DEFINE_FLOAT(TRC_WIND_VMIN, 2.0f);
