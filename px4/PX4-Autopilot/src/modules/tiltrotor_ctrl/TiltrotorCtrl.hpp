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
 * @file TiltrotorCtrl.hpp
 *
 * PX4 wrapper of TiltCore (transition law of the tilt-rotor paper) for the quad tilt-rotor tiltrotor_t1:
 *  - runs on every vehicle_attitude sample (1 kHz), Offboard with direct actuators (actuator_motors, actuator_servos;
 *    the control allocator is off),
 *  - measurements in the paper frame (x along the heading at engagement, z up), position extrapolated between the
 *    EKF2 samples and EKF2 accelerations held with them, T_hat for zeta (pack 5c),
 *  - realization (support functions): torque split eq. (44) into the front/rear pair thrusts and the elevator, tilt
 *    servo command = double integral of u_gamma, lateral-directional stabilizer (roll and heading hold with a weak
 *    lateral position loop) by in-pair differential thrust and elevons,
 *  - phases: takeoff (smooth reference to TRC_TKO_ALT), hover, the 90 s profile of the paper (TRC_CMD 1), landing
 *    (TRC_CMD 2),
 *  - trc_debug with every signal at every step.
 */

#pragma once

#include "TiltCore.hpp"

#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tiltrotor_joints.h>
#include <uORB/topics/trc_debug.h>
#include <uORB/topics/trc_wrench.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>

using namespace time_literals;

class TiltrotorCtrl : public ModuleBase<TiltrotorCtrl>, public ModuleParams, public px4::WorkItem
{
public:
	TiltrotorCtrl();
	~TiltrotorCtrl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	enum class State : uint8_t {
		Idle = trc_debug_s::STATE_IDLE,
		Takeoff = trc_debug_s::STATE_TAKEOFF,
		Hover = trc_debug_s::STATE_HOVER,
		Profile = trc_debug_s::STATE_PROFILE,
		Land = trc_debug_s::STATE_LAND,
		Touchdown = trc_debug_s::STATE_TOUCHDOWN,
	};

	/** quintic rest-to-rest p0 -> p1 in time T */
	struct Quintic {
		double p0{0.0}, p1{0.0}, T{1.0};
		void eval(double t, double &p, double &v, double &a) const;
	};

	void Run() override;
	void parametersUpdated();
	void setCommand(int32_t cmd);
	void readMeasurements(hrt_abstime t_sample);
	void updateStateMachine(hrt_abstime now);
	void lateral(double gamma, double qbar, double &tau_roll, double &tau_yaw, double &aileron);
	void publishActuators(hrt_abstime now, hrt_abstime t_sample);
	void publishDisturbance(double t, bool active);
	double since(hrt_abstime t0, hrt_abstime now) const { return (now > t0) ? (now - t0) * 1e-6 : 0.0; }

	uORB::SubscriptionCallbackWorkItem _vehicle_attitude_sub{this, ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _differential_pressure_sub{ORB_ID(differential_pressure)};
	uORB::Subscription _tiltrotor_joints_sub{ORB_ID(tiltrotor_joints)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 100_ms};

	uORB::Publication<actuator_motors_s>       _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<actuator_servos_s>       _actuator_servos_pub{ORB_ID(actuator_servos)};
	uORB::Publication<offboard_control_mode_s> _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<trc_debug_s>             _trc_debug_pub{ORB_ID(trc_debug)};
	uORB::Publication<trc_wrench_s>            _trc_wrench_pub{ORB_ID(trc_wrench)};
	uORB::Publication<vehicle_thrust_setpoint_s> _vehicle_thrust_setpoint_pub{ORB_ID(vehicle_thrust_setpoint)};

	vehicle_control_mode_s _control_mode{};
	vehicle_land_detected_s _land_detected{};

	tiltrotor::TiltCore _core{};
	tiltrotor::Params _P{};
	State _state{State::Idle};
	trc_debug_s _dbg{};

	// raw measurements
	double _q_att[4] {1.0, 0.0, 0.0, 0.0};
	double _rates[3] {};                       ///< body rates FRD [rad/s]
	double _phi{0.0}, _theta{0.0}, _psi{0.0};
	double _ned[3] {}, _v_ned[3] {}, _a_ned[3] {};
	hrt_abstime _pos_sample{0};
	bool _pos_valid{false};
	double _tilt{0.0}, _tilt_rate{0.0};
	hrt_abstime _joints_time{0};

	// paper frame (origin and heading at engagement)
	double _ned0[3] {};
	double _psi0{0.0};
	double _x{0.0}, _vx{0.0}, _z{0.0}, _vz{0.0}, _ax{0.0}, _az{0.0}, _y{0.0}, _vy{0.0};
	double _ax_ekf{0.0}, _az_ekf{0.0};          ///< EKF2 accelerations (TRC_ACC_SRC 0)
	double _circ_c[2] {};                       ///< circle path (TRC_PATH 1): center, NED [m]
	double _psi_path{0.0};                      ///< heading of the path tangent at the vehicle (unwrapped) [rad]
	double _turn_ff{0.0};                       ///< path curvature times turn direction (0 on the straight path) [1/m]
	double _v_prev[2] {}, _acc_f[2] {};         ///< filtered derivative of the held velocity (pack 5c, v19)
	bool _acc_init{false};
	double _tas{0.0};                           ///< pitot: true airspeed along the body x axis [m/s]
	double _w_hat{0.0};                         ///< along-track wind estimate (> 0 tail wind) [m/s]
	double _dp_f{0.0};                          ///< filtered pitot differential pressure [Pa]
	static constexpr double kDpTau = 0.05;      ///< its time constant [s]
	hrt_abstime _dp_sample{0};

	// phases
	hrt_abstime _last_sample{0};
	hrt_abstime _t_state{0};
	hrt_abstime _t_profile{0};
	hrt_abstime _last_record{0};
	hrt_abstime _last_offboard_pub{0};
	Quintic _q_z{};
	double _x_hold{0.0}, _z_hold{0.0};
	bool _airborne{false};
	double _dt{0.001};

	// realization
	double _T_hat{0.0};
	double _gamma_cmd{0.0}, _gamma_cmd_dot{0.0};
	double _rotor_T[4] {};
	double _delta{0.0}, _aileron{0.0};
	bool _thrust_sat{false}, _delta_sat{false}, _gamma_cmd_sat{false};

	perf_counter_t _loop_perf;
	perf_counter_t _repeat_perf;

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::TRC_CMD>) _param_cmd,
		(ParamInt<px4::params::TRC_DIST>) _param_dist,
		(ParamFloat<px4::params::TRC_G>) _param_g,
		(ParamFloat<px4::params::TRC_TKO_ALT>) _param_tko_alt,
		(ParamFloat<px4::params::TRC_TKO_T>) _param_tko_t,
		(ParamFloat<px4::params::TRC_LND_T>) _param_lnd_t,
		(ParamInt<px4::params::TRC_POS_EXT>) _param_pos_ext,
		(ParamInt<px4::params::TRC_T_HAT>) _param_t_hat,
		(ParamInt<px4::params::TRC_ACC_SRC>) _param_acc_src,
		(ParamFloat<px4::params::TRC_ACC_TAU>) _param_acc_tau,
		(ParamFloat<px4::params::TRC_QBAR0>) _param_qbar0,
		(ParamFloat<px4::params::TRC_TAU_UP>) _param_tau_up,
		(ParamFloat<px4::params::TRC_TAU_DN>) _param_tau_dn,
		(ParamFloat<px4::params::TRC_ROT_TMAX>) _param_rot_tmax,
		(ParamFloat<px4::params::TRC_LY>) _param_ly,
		(ParamFloat<px4::params::TRC_KM>) _param_km,
		(ParamFloat<px4::params::TRC_SPAN>) _param_span,
		(ParamFloat<px4::params::TRC_CLDA>) _param_clda,
		(ParamFloat<px4::params::TRC_JXX>) _param_jxx,
		(ParamFloat<px4::params::TRC_JZZ>) _param_jzz,
		(ParamFloat<px4::params::TRC_ROLL_P>) _param_roll_p,
		(ParamFloat<px4::params::TRC_ROLL_D>) _param_roll_d,
		(ParamFloat<px4::params::TRC_YAW_P>) _param_yaw_p,
		(ParamFloat<px4::params::TRC_YAW_D>) _param_yaw_d,
		(ParamFloat<px4::params::TRC_LAT_K>) _param_lat_k,
		(ParamFloat<px4::params::TRC_LAT_KV>) _param_lat_kv,
		(ParamFloat<px4::params::TRC_PHI_MAX>) _param_phi_max,
		(ParamInt<px4::params::TRC_PATH>) _param_path,
		(ParamFloat<px4::params::TRC_CIRC_R>) _param_circ_r,
		(ParamInt<px4::params::TRC_CIRC_DIR>) _param_circ_dir,
		(ParamInt<px4::params::TRC_WIND_EST>) _param_wind_est,
		(ParamFloat<px4::params::TRC_WIND_TAU>) _param_wind_tau,
		(ParamFloat<px4::params::TRC_WIND_VMIN>) _param_wind_vmin
	)
};
