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
 * @file TiltrotorCtrl.cpp
 */

#include "TiltrotorCtrl.hpp"

#include <cmath>

#include <mathlib/mathlib.h>
#include <matrix/math.hpp>

using tiltrotor::kPi;

static constexpr double kAirborneHeight = 0.10;   ///< height above the engagement point that ends the ground phase [m]
static constexpr double kLandBelow = 0.3;         ///< the landing reference ends this far below the engagement point [m]
static constexpr double kRecordPeriod = 0.01;     ///< memory sample period of the adaptive law [s]
static constexpr double kPhiTurnMax = 0.45;      ///< bank limit with the turn feedforward of the circle path [rad]

static double wrapPi(double a)
{
	while (a > kPi) { a -= 2.0 * kPi; }

	while (a < -kPi) { a += 2.0 * kPi; }

	return a;
}

void TiltrotorCtrl::Quintic::eval(double t, double &p, double &v, double &a) const
{
	const double s = math::constrain(t / T, 0.0, 1.0);
	const double d = p1 - p0;
	p = p0 + d * (10.0 * s * s * s - 15.0 * s * s * s * s + 6.0 * s * s * s * s * s);
	v = (t < T) ? d * (30.0 * s * s - 60.0 * s * s * s + 30.0 * s * s * s * s) / T : 0.0;
	a = (t < T) ? d * (60.0 * s - 180.0 * s * s + 120.0 * s * s * s) / (T * T) : 0.0;
}

TiltrotorCtrl::TiltrotorCtrl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")),
	_repeat_perf(perf_alloc(PC_COUNT, MODULE_NAME": repeated sample"))
{
	parametersUpdated();
	_trc_debug_pub.advertise();
}

TiltrotorCtrl::~TiltrotorCtrl()
{
	perf_free(_loop_perf);
	perf_free(_repeat_perf);
}

bool TiltrotorCtrl::init()
{
	if (!_vehicle_attitude_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TiltrotorCtrl::setCommand(int32_t cmd)
{
	_param_cmd.set(cmd);
	_param_cmd.commit_no_notification();
}

void TiltrotorCtrl::parametersUpdated()
{
	updateParams();
	_P = tiltrotor::Params{};          // Table I and the gains of pack Section 6 (v17)
	_P.g = double(_param_g.get());     // world value in flight; i_w stays the geometric (trim with 9.81) value
	_P.qbar0 = double(_param_qbar0.get());
	_P.Tmax = 4.0 * double(_param_rot_tmax.get());
	_core.setParams(_P);

	const int32_t cmd = _param_cmd.get();

	if (cmd == 0) {
		return;
	}

	const hrt_abstime now = hrt_absolute_time();

	if (cmd == 1 && _state == State::Hover) {
		// paper time t = 0: the vehicle is in hover at the reference point
		_core.clearOverride();
		_core.resetAdaptation();
		_t_profile = _last_sample;
		_last_record = 0;
		_state = State::Profile;
		PX4_INFO("profile started");

	} else if (cmd == 2 && (_state == State::Hover || _state == State::Profile)) {
		const double t = since(_t_profile, _last_sample);

		if (_state == State::Profile && t < _P.t4) {
			PX4_WARN("landing refused before the end of the back transition (t = %.1f s)", t);

		} else {
			const tiltrotor::Ref r = _core.reference(_state == State::Profile ? t : 0.0);
			_x_hold = r.xd;
			_q_z.p0 = r.zd;
			_q_z.p1 = -kLandBelow;
			_q_z.T = double(_param_lnd_t.get());
			_t_state = _last_sample;
			_state = State::Land;
			PX4_INFO("landing from %.1f m", r.zd);
		}

	} else {
		PX4_WARN("command %d ignored in state %d", int(cmd), int(_state));
	}

	(void)now;
	setCommand(0);
}

void TiltrotorCtrl::readMeasurements(hrt_abstime t_sample)
{
	vehicle_angular_velocity_s av;

	if (_vehicle_angular_velocity_sub.update(&av)) {
		for (int i = 0; i < 3; i++) { _rates[i] = double(av.xyz[i]); }
	}

	vehicle_local_position_s lp;

	if (_vehicle_local_position_sub.update(&lp)) {
		_pos_valid = lp.xy_valid && lp.z_valid && lp.v_xy_valid && lp.v_z_valid;
		_ned[0] = double(lp.x); _ned[1] = double(lp.y); _ned[2] = double(lp.z);
		_v_ned[0] = double(lp.vx); _v_ned[1] = double(lp.vy); _v_ned[2] = double(lp.vz);
		_a_ned[0] = double(lp.ax); _a_ned[1] = double(lp.ay); _a_ned[2] = double(lp.az);
		_pos_sample = lp.timestamp_sample;
		_dbg.new_pos = true;
	}

	tiltrotor_joints_s j;

	if (_tiltrotor_joints_sub.update(&j)) {
		_tilt = 0.25 * (double(j.tilt[0]) + double(j.tilt[1]) + double(j.tilt[2]) + double(j.tilt[3]));
		_tilt_rate = 0.25 * (double(j.tilt_rate[0]) + double(j.tilt_rate[1]) + double(j.tilt_rate[2]) +
				     double(j.tilt_rate[3]));
		_joints_time = j.timestamp;
	}

	const matrix::Eulerd e{matrix::Quatd(_q_att[0], _q_att[1], _q_att[2], _q_att[3])};
	_phi = e.phi();
	_theta = e.theta();
	_psi = e.psi();

	// paper frame: x along the heading at engagement, z up, origin at the engagement point; the position sample is
	// extrapolated with its velocity to the attitude sample (pack 5c), the accelerations are held
	const double age = (_pos_sample > 0 && t_sample > _pos_sample) ? (t_sample - _pos_sample) * 1e-6 : 0.0;
	const double ext = (_param_pos_ext.get() == 1) ? age : 0.0;
	const double pn = _ned[0] + _v_ned[0] * ext, pe = _ned[1] + _v_ned[1] * ext;
	const double dd = _ned[2] + _v_ned[2] * ext - _ned0[2];
	// path tangent h and its right r (NED, horizontal); ks scales the tangential velocity to the rate of x
	double hn = std::cos(_psi0), he = std::sin(_psi0);
	double rn = -he, re = hn;
	double ks = 1.0;

	if (_param_path.get() == 1 && _state != State::Idle) {
		// circle path (support function, TRC_PATH 1): x is the arc length from the engagement point, y the radial
		// deviation (right of the path positive), the frame turns with the tangent at the vehicle
		const double R = double(_param_circ_r.get());
		const double dir = (_param_circ_dir.get() < 0) ? -1.0 : 1.0;
		const double cn = pn - _circ_c[0], ce = pe - _circ_c[1];
		const double rho = tiltrotor::max(::hypot(cn, ce), 1e-3);
		rn = dir * cn / rho;
		re = dir * ce / rho;
		hn = re;
		he = -rn;
		_psi_path += wrapPi(std::atan2(he, hn) - _psi_path);
		_x = dir * R * (_psi0 - _psi_path);
		_y = dir * (rho - R);
		_turn_ff = -dir / R;
		// x = R times the polar angle: dx/dt = (R / rho) h . v (without it a radial deviation in crosswind biased the
		// along-track speed seen by the law, e.g. 2.6 % at 2.6 m inside: e_x 0.55 m, circle_wind 2026-10-23)
		ks = R / rho;

	} else {
		const double dn = pn - _ned0[0], de = pe - _ned0[1];
		_x = hn * dn + he * de;
		_y = rn * dn + re * de;
		_psi_path = _psi0;
		_turn_ff = 0.0;
	}

	_z = -dd;
	_vx = ks * (hn * _v_ned[0] + he * _v_ned[1]);
	_vy = rn * _v_ned[0] + re * _v_ned[1];
	_vz = -_v_ned[2];
	_ax_ekf = ks * (hn * _a_ned[0] + he * _a_ned[1]);
	_az_ekf = -_a_ned[2];
	_dbg.pos_age = (float)age;

	// along-track wind from the pitot (measurement processing, not part of the law): the pitot measures the
	// air-relative velocity along the body x axis b, TAS = (v - w) . b; with a horizontal wind along the path
	// tangent h, w_h = (v . b - TAS) / (h . b), low-pass filtered. Only while the flow on the pitot comes from the
	// front faster than TRC_WIND_VMIN (a pitot is not calibrated for reversed flow, and its noise dominates at low
	// airspeed); the estimate is held otherwise. A head wind is seen already in hover
	differential_pressure_s dp;

	if (_differential_pressure_sub.update(&dp)) {
		// the pressure is low-pass filtered before the square root (kDpTau): at zero airspeed the noise alone gives
		// sqrt(2 |n| / rho) = 1-2 m/s, whose peaks crossed the gate and biased the estimate in hover (W21_s1_1)
		const double dt_w = (_dp_sample > 0 && dp.timestamp_sample > _dp_sample) ?
				    math::min((dp.timestamp_sample - _dp_sample) * 1e-6, 0.1) : 0.0;
		_dp_sample = dp.timestamp_sample;
		_dp_f += dt_w / (kDpTau + dt_w) * (double(dp.differential_pressure_pa) - _dp_f);
		_tas = (_dp_f >= 0.0 ? 1.0 : -1.0) * std::sqrt(2.0 * std::fabs(_dp_f) / _P.rho);
		const matrix::Dcmd Rb{matrix::Quatd(_q_att[0], _q_att[1], _q_att[2], _q_att[3])};
		const double vb = Rb(0, 0) * _v_ned[0] + Rb(1, 0) * _v_ned[1] + Rb(2, 0) * _v_ned[2];
		const double hb = hn * Rb(0, 0) + he * Rb(1, 0);
		const double vmin = double(_param_wind_vmin.get());

		if (_state != State::Idle && _tas > vmin && hb > 0.7) {
			const double tau = double(_param_wind_tau.get());
			_w_hat += dt_w / (tau + dt_w) * ((vb - _tas) / hb - _w_hat);
		}
	}
}

void TiltrotorCtrl::updateStateMachine(hrt_abstime now)
{
	const bool armed_offboard = _control_mode.flag_armed && _control_mode.flag_control_offboard_enabled;

	if (!armed_offboard) {
		if (_state != State::Idle) {
			PX4_INFO("disengaged (armed %d, offboard %d)", _control_mode.flag_armed,
				 _control_mode.flag_control_offboard_enabled);
		}

		_state = State::Idle;
		return;
	}

	switch (_state) {
	case State::Idle: {
			const bool joints_ok = _joints_time != 0 && now - _joints_time < 50_ms;

			if (!_pos_valid || !joints_ok) {
				break;
			}

			// engagement: paper frame origin and heading, law reset, tilt command at the measured tilt
			for (int i = 0; i < 3; i++) { _ned0[i] = _ned[i]; }

			_psi0 = _psi;
			_psi_path = _psi;
			{
				// circle path: center on the side of the turn, R from the engagement point
				const double R = double(_param_circ_r.get());
				const double dir = (_param_circ_dir.get() < 0) ? -1.0 : 1.0;
				_circ_c[0] = _ned[0] + dir * R * std::sin(_psi0);
				_circ_c[1] = _ned[1] - dir * R * std::cos(_psi0);
			}
			_core.reset();
			_gamma_cmd = _tilt;
			_gamma_cmd_dot = 0.0;
			_T_hat = 0.0;
			_acc_init = false;
			_w_hat = 0.0;
			_airborne = false;
			_q_z.p0 = 0.0;
			_q_z.p1 = double(_param_tko_alt.get());
			_q_z.T = double(_param_tko_t.get());
			_x_hold = 0.0;
			_t_state = now;
			_last_record = 0;
			_state = State::Takeoff;
			PX4_INFO("takeoff to %.1f m", double(_param_tko_alt.get()));
			break;
		}

	case State::Takeoff:
		if (since(_t_state, now) > _q_z.T + 5.0) {
			_z_hold = _q_z.p1;
			_t_state = now;
			_state = State::Hover;
			PX4_INFO("hover at %.1f m", _z_hold);
		}

		break;

	case State::Land:
		if (since(_t_state, now) > _q_z.T && _z < 0.05) {   // the land detector is not usable (see airframe)
			_state = State::Touchdown;
			_t_state = now;
			PX4_INFO("touchdown");
		}

		break;

	default:
		break;
	}
}

void TiltrotorCtrl::lateral(double gamma, double qbar, double &tau_roll, double &tau_yaw, double &aileron)
{
	// roll and heading hold with a weak lateral position loop through the roll reference (support function); in
	// cruise a bank also turns the lift, with the same sign as the thrust in hover
	// on the circle path (TRC_PATH 1) the heading reference is the path tangent, with the yaw rate v kappa and the
	// coordinated-turn bank atan(v^2 kappa / g) as feedforwards (kappa = _turn_ff, signed: left turn negative)
	const double phi_max = math::radians(double(_param_phi_max.get()));
	const double phi_ff = std::atan(_vx * std::fabs(_vx) * _turn_ff / _P.g);
	const double phi_d = (_state == State::Touchdown || !_airborne) ? 0.0 :
			     math::constrain(phi_ff + math::constrain(-(double(_param_lat_k.get()) * _y
					     + double(_param_lat_kv.get()) * _vy) / _P.g, -phi_max, phi_max),
					     -kPhiTurnMax, kPhiTurnMax);
	const double e_psi = wrapPi(_psi - _psi_path);
	const double r_ff = _vx * _turn_ff;
	tau_roll = double(_param_jxx.get()) * (-double(_param_roll_p.get()) * (_phi - phi_d)
					       - double(_param_roll_d.get()) * _rates[0]);
	tau_yaw = double(_param_jzz.get()) * (-double(_param_yaw_p.get()) * e_psi
					      - double(_param_yaw_d.get()) * (_rates[2] - r_ff));
	// roll shared between the rotors and the elevons with the blending of eq. (44)
	const double c = std::cos(gamma);
	const double vs = qbar / tiltrotor::max(qbar + _P.qbar0 * c * c, 1e-3);
	const double kail = qbar * _P.S * double(_param_span.get()) * double(_param_clda.get());
	aileron = (qbar > 1.0 && kail > 0.0) ? math::constrain(vs * tau_roll / kail, -0.5, 0.5) : 0.0;
	tau_roll -= (qbar > 1.0 && kail > 0.0) ? aileron * kail : 0.0;
	_dbg.phi = (float)_phi;
	_dbg.psi_err = (float)e_psi;
	_dbg.y = (float)_y;
	_dbg.vy = (float)_vy;
	_dbg.phi_d = (float)phi_d;
}

void TiltrotorCtrl::Run()
{
	if (should_exit()) {
		_vehicle_attitude_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s pu;
		_parameter_update_sub.copy(&pu);
		parametersUpdated();
	}

	vehicle_attitude_s att;

	if (!_vehicle_attitude_sub.update(&att)) {
		perf_end(_loop_perf);
		return;
	}

	const hrt_abstime ts = att.timestamp_sample;

	if (ts <= _last_sample) {
		perf_count(_repeat_perf);
		perf_end(_loop_perf);
		return;
	}

	_dt = (_last_sample == 0) ? 0.001 : math::constrain((ts - _last_sample) * 1e-6, 2e-4, 0.02);
	_last_sample = ts;

	for (int i = 0; i < 4; i++) { _q_att[i] = double(att.q[i]); }

	_vehicle_control_mode_sub.update(&_control_mode);
	_vehicle_land_detected_sub.update(&_land_detected);
	_dbg.new_pos = false;
	readMeasurements(ts);
	updateStateMachine(ts);

	const bool engaged = _state != State::Idle;

	if (engaged) {
		// ---- reference of the phase and paper time
		double t = 0.0;

		if (_state == State::Profile) {
			t = since(_t_profile, ts);

		} else {
			t = since(_t_state, ts);
			double zd = _z_hold, vzd = 0.0, azd = 0.0;

			if (_state == State::Takeoff || _state == State::Land || _state == State::Touchdown) {
				_q_z.eval(t, zd, vzd, azd);
			}

			_core.setOverride(t, _x_hold, 0.0, 0.0, zd, vzd, azd);
		}

		if (!_airborne && _z > kAirborneHeight) {
			_airborne = true;
			PX4_INFO("airborne");
		}

		// ---- law
		const double theta_dot = _rates[1] * std::cos(_phi) - _rates[2] * std::sin(_phi);
		const tiltrotor::Meas y{t, _x, _vx, _z, _vz, _theta, theta_dot, _tilt, _tilt_rate};
		// the aero model of the law holds for flow from the front: a tail wind estimate is limited so that the
		// air-relative speed of the law stays at or above TRC_WIND_VMIN (w = 0 below that ground speed, as without the
		// estimate); unlimited, the end of the back transition with 2.5 m/s tail wind gave reversed flow in the model,
		// C_La at its lower bound and a flip near hover (F1_s3_tail_*)
		double w = 0.0;

		if (_param_wind_est.get() == 1) {
			w = (_w_hat > 0.0) ? math::max(0.0, math::min(_w_hat, _vx - double(_param_wind_vmin.get()))) : _w_hat;
		}

		_core.setWind(w, 0.0);
		_core.allocate(y);
		const double T = _core.out().T;
		const bool record = _last_record == 0 || since(_last_record, ts) > kRecordPeriod - 5e-4;

		if (record) { _last_record = ts; }

		// accelerations for zeta (19) and dot theta_d (pack 5c, v19): filtered derivative s / (tau s + 1) of the held
		// EKF2 velocity at the control rate (EKF2 ax, az carry gravity through the attitude error of the estimator)
		if (_param_acc_src.get() == 1) {
			const double vnow[2] {_vx, _vz};

			if (!_acc_init) {
				_v_prev[0] = vnow[0]; _v_prev[1] = vnow[1];
				_acc_f[0] = _acc_f[1] = 0.0;
				_acc_init = true;
			}

			const double tau = double(_param_acc_tau.get());

			for (int j = 0; j < 2; j++) {
				_acc_f[j] = _acc_f[j] + _dt / (tau + _dt) * ((vnow[j] - _v_prev[j]) / _dt - _acc_f[j]);
				_v_prev[j] = vnow[j];
			}

			_ax = _acc_f[0];
			_az = _acc_f[1];

		} else {
			_ax = _ax_ekf;
			_az = _az_ekf;
		}

		_core.finish(y, _ax, _az, (_param_t_hat.get() == 1) ? _T_hat : T, record);

		if (_airborne) {   // no integration while on the ground (contact forces are not in the model)
			_core.integrate(_dt);
		}

		const tiltrotor::Out &o = _core.out();
		// module-side estimate of the applied thrust (identified motor model, no delay; pack 5c)
		const double tu = double(_param_tau_up.get()), td = double(_param_tau_dn.get());
		_T_hat += _dt * (T - _T_hat) / (T > _T_hat ? tu : td);

		// ---- realization: torque split (44), tilt servo command, lateral stabilizer
		const double qbar = 0.5 * _P.rho * ((_vx - w) * (_vx - w) + _vz * _vz);   // air-relative
		const tiltrotor::TiltCore::Split sp = _core.split(o.T, o.tau, qbar, _tilt);
		_delta = sp.delta;
		_delta_sat = std::fabs(sp.delta) >= _P.delta_max;

		_gamma_cmd_dot += _dt * o.u_g;
		_gamma_cmd += _dt * _gamma_cmd_dot;
		const double g_lo = -_P.eps_tilt, g_hi = kPi / 2 + _P.eps_tilt;
		_gamma_cmd_sat = _gamma_cmd <= g_lo || _gamma_cmd >= g_hi;
		_gamma_cmd = math::constrain(_gamma_cmd, g_lo, g_hi);

		double tau_roll, tau_yaw;
		lateral(_tilt, qbar, tau_roll, tau_yaw, _aileron);
		// in-pair differential thrust: s = d_f + d_r acts through the lateral arm, dd = d_f - d_r through the rotor
		// drag torques; roll = 2 ly c s + 2 km sn dd, yaw = 2 ly sn s - 2 km c dd (c = cos gamma, sn = sin gamma)
		const double c = std::cos(_tilt), sn = std::sin(_tilt);
		const double ly = double(_param_ly.get()), km = double(_param_km.get());
		const double sum = (c * tau_roll + sn * tau_yaw) / (2.0 * ly);
		const double dif = (sn * tau_roll - c * tau_yaw) / (2.0 * km);
		double d_f = 0.5 * (sum + dif), d_r = 0.5 * (sum - dif);
		// the longitudinal thrusts have priority: scale the differential into [0, Tmax] of every rotor
		const double tmax = double(_param_rot_tmax.get());
		const double hf = 0.5 * sp.Tf, hr = 0.5 * sp.Tr;
		double k = 1.0;

		if (std::fabs(d_f) > 1e-9) { k = tiltrotor::min(k, tiltrotor::max(0.0, tiltrotor::min(hf, tmax - hf)) / std::fabs(d_f)); }

		if (std::fabs(d_r) > 1e-9) { k = tiltrotor::min(k, tiltrotor::max(0.0, tiltrotor::min(hr, tmax - hr)) / std::fabs(d_r)); }

		d_f *= k;
		d_r *= k;
		// rotors: 0 front right, 1 rear left, 2 front left, 3 rear right
		_rotor_T[0] = hf - d_f;
		_rotor_T[1] = hr + d_r;
		_rotor_T[2] = hf + d_f;
		_rotor_T[3] = hr - d_r;
		_thrust_sat = k < 1.0;

		for (int i = 0; i < 4; i++) {
			_thrust_sat |= _rotor_T[i] <= 0.0 || _rotor_T[i] >= tmax;
			_rotor_T[i] = math::constrain(_rotor_T[i], 0.0, tmax);
		}

		if (_state == State::Touchdown) {
			for (int i = 0; i < 4; i++) { _rotor_T[i] = 0.0; }

			_gamma_cmd = 0.0;
			_gamma_cmd_dot = 0.0;
			_delta = 0.0;
			_aileron = 0.0;
		}

		// ---- debug
		const tiltrotor::Ref r = _core.reference(t);
		_dbg.t = (float)t;
		_dbg.x = _x; _dbg.vx = _vx; _dbg.z = _z; _dbg.vz = _vz;
		_dbg.theta = (float)_theta; _dbg.q = (float)theta_dot; _dbg.gamma = (float)_tilt; _dbg.gamma_dot = (float)_tilt_rate;
		_dbg.ax_meas = (float)_ax; _dbg.az_meas = (float)_az;
		_dbg.x_d = (float)r.xd; _dbg.vx_d = (float)r.vx; _dbg.ax_d = (float)r.ax; _dbg.z_d = (float)r.zd;
		_dbg.theta_ref = (float)r.th;
		_dbg.u_x = (float)o.ux; _dbg.u_z = (float)o.uz;

		for (int i = 0; i < 4; i++) { _dbg.xi[i] = (float)o.xi[i]; }

		_dbg.theta_d = o.th_d; _dbg.theta_d_dot = (float)o.th_d_dot; _dbg.hprime = (float)o.hprime;
		_dbg.thrust = (float)o.T; _dbg.tau = (float)o.tau; _dbg.ma_nom = (float)o.Ma;
		_dbg.sigma_th = (float)o.st; _dbg.i_th = o.I_th;
		_dbg.gamma_d = (float)o.gam_d; _dbg.gamma_d_dot = (float)o.gam_d_dot; _dbg.gamma_d_ddot = (float)o.gam_d_ddot;
		_dbg.sigma_ga = (float)o.sg; _dbg.i_ga = o.I_ga; _dbg.u_gamma = (float)o.u_g;
		_dbg.cl0_hat = o.p[0]; _dbg.cla_hat = o.p[1];
		_dbg.dcl0_hat = (float)o.dp[0]; _dbg.dcla_hat = (float)o.dp[1];
		_dbg.lambda_min = (float)o.lam; _dbg.zeta[0] = (float)o.zeta[0]; _dbg.zeta[1] = (float)o.zeta[1];
		_dbg.thrust_hat = _T_hat;
		_dbg.mem_size = (uint8_t)_core.memSize();
		_dbg.theta_d_sat = o.th_d_sat;
		_dbg.qbar = (float)qbar;
		_dbg.wind_hat = (float)_w_hat; _dbg.tas = (float)_tas;
		_dbg.t_front = (float)sp.Tf; _dbg.t_rear = (float)sp.Tr; _dbg.delta = (float)_delta;
		_dbg.gamma_cmd = (float)_gamma_cmd; _dbg.gamma_cmd_dot = (float)_gamma_cmd_dot;

		for (int i = 0; i < 4; i++) { _dbg.rotor_thrust[i] = (float)_rotor_T[i]; }

		_dbg.thrust_sat = _thrust_sat; _dbg.delta_sat = _delta_sat; _dbg.gamma_cmd_sat = _gamma_cmd_sat;
		_dbg.tau_roll = (float)tau_roll; _dbg.tau_yaw = (float)tau_yaw; _dbg.aileron = (float)_aileron;

		publishActuators(hrt_absolute_time(), ts);
	}

	publishDisturbance(_state == State::Profile ? since(_t_profile, ts) : 0.0,
			   _state == State::Profile && _param_dist.get() == 1);

	// ---- offboard heartbeat (direct actuators: the control allocator stops publishing)
	const hrt_abstime t_wall = hrt_absolute_time();

	if (t_wall - _last_offboard_pub > 20_ms) {
		offboard_control_mode_s ocm{};
		ocm.direct_actuator = true;
		ocm.timestamp = t_wall;
		_offboard_control_mode_pub.publish(ocm);
		_last_offboard_pub = t_wall;

		// normalized thrust setpoint of the rotors (body FRD) for the land detector: with direct actuators nobody
		// publishes it, the detector kept the last value of the multicopter controller (about 0), reported landed
		// and at rest in hover and cruise, and EKF2 fused zero velocity and zero gyro (S1, GPS logs of 2026-10-22)
		if (engaged) {
			vehicle_thrust_setpoint_s th{};
			const double tn = (_rotor_T[0] + _rotor_T[1] + _rotor_T[2] + _rotor_T[3]) / (4.0 * double(_param_rot_tmax.get()));
			th.timestamp_sample = ts;
			th.xyz[0] = (float)(tn * std::sin(_tilt));
			th.xyz[2] = (float)(-tn * std::cos(_tilt));
			th.timestamp = t_wall;
			_vehicle_thrust_setpoint_pub.publish(th);
		}
	}

	_dbg.state = (uint8_t)_state;
	_dbg.airborne = _airborne;
	_dbg.dt = (float)_dt;
	_dbg.timestamp_sample = ts;
	_dbg.timestamp = hrt_absolute_time();
	_trc_debug_pub.publish(_dbg);

	perf_end(_loop_perf);
}

void TiltrotorCtrl::publishActuators(hrt_abstime now, hrt_abstime t_sample)
{
	// motors: thrust 10 v N per rotor (rotor speed 1000 sqrt(v) with THR_MDL_FAC 1, k_T 1e-5; measured)
	actuator_motors_s mot{};
	mot.timestamp_sample = t_sample;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) { mot.control[i] = NAN; }

	const double tmax = double(_param_rot_tmax.get());

	for (int i = 0; i < 4; i++) { mot.control[i] = (float)math::constrain(_rotor_T[i] / tmax, 0.0, 1.0); }

	// servos: Servo1 left elevon, Servo2 right elevon, Servo3 elevator (joint = 0.5 v rad, > 0 nose up / trailing
	// edge as the aero plugin), Servo4..7 tilts of rotors 0, 2, 1, 3 (joint = -15 + 60 (v + 1) deg)
	actuator_servos_s sv{};
	sv.timestamp_sample = t_sample;

	for (int i = 0; i < actuator_servos_s::NUM_CONTROLS; i++) { sv.control[i] = NAN; }

	sv.control[0] = (float)math::constrain(-_aileron / 0.5, -1.0, 1.0);
	sv.control[1] = (float)math::constrain(_aileron / 0.5, -1.0, 1.0);
	sv.control[2] = (float)math::constrain(_delta / 0.5, -1.0, 1.0);
	const float tilt_v = (float)math::constrain((math::degrees(_gamma_cmd) + 15.0) / 60.0 - 1.0, -1.0, 1.0);

	for (int i = 3; i < 7; i++) { sv.control[i] = tilt_v; }

	mot.timestamp = sv.timestamp = now;
	_actuator_motors_pub.publish(mot);
	_actuator_servos_pub.publish(sv);
}

void TiltrotorCtrl::publishDisturbance(double t, bool active)
{
	// scenario S2 (pack Section 7): the accelerations of the paper during the profile, applied in Gazebo as the
	// force m (Delta_x, Delta_z) and the torque J Delta_theta at the CoM and as Delta_gamma on the tilt servos
	trc_wrench_s w{};

	if (active) {
		const double Dx = 0.25 * std::sin(0.7 * t) + 0.15;
		const double Dz = 0.10 * std::cos(0.5 * t) - 0.05;
		const double Dth = 0.5 * std::sin(2.0 * t);
		const double Dga = 0.3 * std::sin(1.5 * t) + 0.2;
		w.force_ned[0] = (float)(_P.m * Dx * std::cos(_psi0));
		w.force_ned[1] = (float)(_P.m * Dx * std::sin(_psi0));
		w.force_ned[2] = (float)(-_P.m * Dz);
		w.torque_frd[1] = (float)(_P.J * Dth);
		w.tilt_accel = (float)Dga;
		w.delta[0] = (float)Dx; w.delta[1] = (float)Dz; w.delta[2] = (float)Dth; w.delta[3] = (float)Dga;
	}

	w.t = (float)t;
	w.timestamp = hrt_absolute_time();
	_trc_wrench_pub.publish(w);
}

int TiltrotorCtrl::task_spawn(int argc, char *argv[])
{
	TiltrotorCtrl *instance = new TiltrotorCtrl();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int TiltrotorCtrl::print_status()
{
	PX4_INFO("state %d, airborne %d, t %.2f s, x %.3f z %.3f theta %.2f deg gamma %.2f deg", int(_state), _airborne,
		 double(_dbg.t), _x, _z, math::degrees(_theta), math::degrees(_tilt));
	perf_print_counter(_loop_perf);
	perf_print_counter(_repeat_perf);
	return 0;
}

int TiltrotorCtrl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TiltrotorCtrl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Transition controller of the tilt-rotor paper (TiltCore, pack v18b) for tiltrotor_t1: direct actuators in Offboard,
1 kHz on vehicle_attitude. Takeoff when armed in Offboard, TRC_CMD 1 starts the 90 s profile, TRC_CMD 2 lands.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tiltrotor_ctrl", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int tiltrotor_ctrl_main(int argc, char *argv[])
{
	return TiltrotorCtrl::main(argc, argv);
}
