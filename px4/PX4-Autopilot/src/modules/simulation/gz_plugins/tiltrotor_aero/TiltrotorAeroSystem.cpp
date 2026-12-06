/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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
 * @file TiltrotorAeroSystem.cpp
 *
 * Model system: aerodynamics of the tilt-rotor of the transition paper (Flores, Khasawneh), applied at the
 * center of mass of the base link. Replaces the LiftDrag systems so that the plant of the SITL is the model
 * of the paper, eqs. (2)-(3), with known ("true") coefficients.
 *
 * Longitudinal (paper): in the body x-z plane (FLU), with the air-relative velocity v_a = v - w (w: wind),
 *   V = |(u, w_z)|, alpha_f = atan2(-w_z, u), alpha = alpha_f + i_w, qbar = rho V^2 / 2,
 *   L = qbar S (CL0 + CLa alpha), D = qbar S (CD0 + CDa alpha^2), M = qbar S cbar (Cm0 + Cma alpha + Cmd delta_e),
 *   lift normal to v_a in the x-z plane (toward body up), drag along -v_a, M nose-up positive.
 *   delta_e = elevator_sign * (elevator joint position): positive is nose up.
 *   |alpha| is clamped to alpha_max in CL, CD and Cm (support for large angles at low speed, outside the paper).
 *   Reversed flow (|alpha| > alpha_rev, alpha wrapped to (-pi, pi]; only with tail wind at low speed, S3): the
 *   coefficients fade linearly in |alpha| to CL = 0, CD = CD0, Cm = Cm0 + Cmd delta_e at |alpha| = pi, so that
 *   the force is continuous through the flow reversal (with the clamp alone the lift flips sign at |alpha| = pi).
 *   S1 and S2 reach |alpha| <= 1.78 rad (ULogs of 2026-10-22), below alpha_rev = 2.0 rad: unchanged there.
 * Lateral-directional (support, not in the paper): standard FRD stability derivatives CYb, Clb, Clp, Cla, Cnb,
 *   Cnr (CYb, Clb, Clp, Cnr < 0, Cnb > 0), delta_a = aileron_sign * (right elevon - left elevon) / 2, positive
 *   delta_a with Cla > 0 rolls the right wing down.
 *
 * Published every step on /model/<model>/tiltrotor_aero (gz.msgs.Double_V):
 *   [t, Fx, Fy, Fz (world ENU, N), Mx, My, Mz (body FLU, N m), alpha, qbar, V, CL, CD, Cm, delta_e, delta_a,
 *    wind_x, wind_y, wind_z]
 *
 * SDF parameters (all optional): link_name, rho, S, cbar, span, i_w, CL0, CLa, CD0, CDa, Cm0, Cma, Cmd,
 *   alpha_max, alpha_rev, v_min, CYb, Clb, Clp, Cla, Cnb, Cnr, elevator_joint, left_elevon_joint, right_elevon_joint,
 *   elevator_sign, aileron_sign, wind (world ENU, m/s).
 *
 * Wind of scenario S3 (environment variables, read at start; the wind field is uniform):
 *   w = w0 + (g(t_p) + u) e,
 *   TILTROTOR_WIND       "wx,wy,wz"  steady wind w0, world ENU [m/s] (overrides the SDF value),
 *   TILTROTOR_GUST_DIR   "ex,ey,ez"  unit direction e of gusts and turbulence, world ENU,
 *   TILTROTOR_GUST       "A,T,t1,t2,..."  discrete 1-cos gusts g = A/2 (1 - cos(2 pi (t_p - ti)/T)) for
 *                        ti <= t_p <= ti + T, with t_p the profile time of tiltrotor_ctrl (7th element of
 *                        /model/<model>/trc_wrench, 0 outside the profile, so the gusts only act in the profile),
 *   TILTROTOR_TURB       "sigma,tau,seed"  first-order Gauss-Markov turbulence u (standard deviation sigma [m/s],
 *                        correlation time tau [s]), seeded, active in every phase.
 * The wind actually applied is published in the last three elements of tiltrotor_aero (and logged by PX4).
 *
 * Pitot (replaces the gz air_speed sensor, which ignores this wind): differential pressure
 *   dp = rho u |u| / 2 + n, u = x component (body) of v_a, n white Gaussian [Pa], at pitot_rate of simulation time,
 *   published as gz.msgs.AirSpeed on /world/<world>/model/<model>/link/airspeed_link/sensor/air_speed/air_speed
 *   (the topic gz_bridge forwards to differential_pressure). SDF: pitot (1/0), pitot_rate [Hz], pitot_noise [Pa],
 *   pitot_seed (own generator, so the turbulence realization does not change).
 */

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <random>
#include <sstream>
#include <vector>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/air_speed.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class TiltrotorAeroSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) final
	{
		_model = gz::sim::Model(entity);
		auto get = [&](const char *key, double &val) { val = sdf->Get<double>(key, val).first; };
		_link_name = sdf->Get<std::string>("link_name", _link_name).first;
		get("rho", _rho); get("S", _S); get("cbar", _cbar); get("span", _span); get("i_w", _i_w);
		get("CL0", _CL0); get("CLa", _CLa); get("CD0", _CD0); get("CDa", _CDa);
		get("Cm0", _Cm0); get("Cma", _Cma); get("Cmd", _Cmd); get("alpha_max", _alpha_max); get("v_min", _v_min);
		get("alpha_rev", _alpha_rev);
		get("CYb", _CYb); get("Clb", _Clb); get("Clp", _Clp); get("Cla", _Cla); get("Cnb", _Cnb); get("Cnr", _Cnr);
		get("elevator_sign", _elevator_sign); get("aileron_sign", _aileron_sign);
		_wind = sdf->Get<gz::math::Vector3d>("wind", _wind).first;
		_elevator_name = sdf->Get<std::string>("elevator_joint", _elevator_name).first;
		_elevon_l_name = sdf->Get<std::string>("left_elevon_joint", _elevon_l_name).first;
		_elevon_r_name = sdf->Get<std::string>("right_elevon_joint", _elevon_r_name).first;

		const std::string model_name = _model.Name(ecm);
		_pub = _node.Advertise<gz::msgs::Double_V>("/model/" + model_name + "/tiltrotor_aero");
		configureWind(model_name);
		_pitot = sdf->Get<bool>("pitot", _pitot).first;
		get("pitot_rate", _pitot_rate); get("pitot_noise", _pitot_noise);
		_pitot_rng.seed(sdf->Get<unsigned int>("pitot_seed", 7u).first);

		if (_pitot) {
			const auto world = gz::sim::World(gz::sim::worldEntity(ecm)).Name(ecm);
			const std::string topic = "/world/" + world.value_or("default") + "/model/" + model_name +
						  "/link/airspeed_link/sensor/air_speed/air_speed";
			_pitot_pub = _node.Advertise<gz::msgs::AirSpeed>(topic);
			gzmsg << "[TiltrotorAeroSystem] pitot " << _pitot_rate << " Hz, noise " << _pitot_noise << " Pa on " << topic
			      << std::endl;
		}
		gzmsg << "[TiltrotorAeroSystem] " << model_name << ": S " << _S << ", cbar " << _cbar << ", i_w " << _i_w
		      << ", CL (" << _CL0 << ", " << _CLa << "), CD (" << _CD0 << ", " << _CDa << "), Cm (" << _Cm0 << ", "
		      << _Cma << ", " << _Cmd << ")" << std::endl;
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) final
	{
		if (info.paused) {
			return;
		}

		if (_link == gz::sim::kNullEntity) {
			_link = _model.LinkByName(ecm, _link_name);

			if (_link == gz::sim::kNullEntity) {
				return;
			}

			gz::sim::Link(_link).EnableVelocityChecks(ecm, true);
			_elevator = joint(ecm, _elevator_name);
			_elevon_l = joint(ecm, _elevon_l_name);
			_elevon_r = joint(ecm, _elevon_r_name);
			return;
		}

		const gz::sim::Link link(_link);
		const auto pose = link.WorldPose(ecm);
		const auto v_world = link.WorldLinearVelocity(ecm);
		const auto w_world = link.WorldAngularVelocity(ecm);

		if (!pose || !v_world || !w_world) {
			return;
		}

		const gz::math::Quaterniond &R = pose->Rot();
		const double t_sim = std::chrono::duration<double>(info.simTime).count();
		const gz::math::Vector3d wind = windAt(t_sim);
		const gz::math::Vector3d va = R.RotateVectorReverse(*v_world - wind);    // air-relative, body FLU
		const gz::math::Vector3d om = R.RotateVectorReverse(*w_world);             // body rates, FLU
		const double d_e = _elevator_sign * position(ecm, _elevator);
		const double d_a = _aileron_sign * 0.5 * (position(ecm, _elevon_r) - position(ecm, _elevon_l));

		const double V = std::hypot(va.X(), va.Z());
		const double Vt = va.Length();
		double alpha = 0.0, qbar = 0.0, CL = 0.0, CD = 0.0, Cm = 0.0;
		gz::math::Vector3d F_b, M_b;   // body FLU, about the center of mass

		if (V > 1e-3) {
			alpha = std::remainder(std::atan2(-va.Z(), va.X()) + _i_w, 2.0 * M_PI);
			const double al = std::clamp(alpha, -_alpha_max, _alpha_max);
			qbar = 0.5 * _rho * V * V;
			CL = _CL0 + _CLa * al;
			CD = _CD0 + _CDa * al * al;
			Cm = _Cm0 + _Cma * al + _Cmd * d_e;

			if (std::fabs(alpha) > _alpha_rev) {
				const double k = (M_PI - std::fabs(alpha)) / (M_PI - _alpha_rev);
				CL *= k;
				CD = _CD0 + k * (CD - _CD0);
				Cm = _Cm0 + _Cmd * d_e + k * (Cm - _Cm0 - _Cmd * d_e);
			}
			const double ex = va.X() / V, ez = va.Z() / V;   // direction of v_a in the x-z plane
			const double L = qbar * _S * CL, D = qbar * _S * CD;
			// lift along (-ez, ex) (normal to v_a, toward body up for forward flight), drag along -v_a
			F_b.X(-L * ez - D * ex);
			F_b.Z(L * ex - D * ez);
			// nose-up moment is negative about the FLU y axis
			M_b.Y(-qbar * _S * _cbar * Cm);
		}

		if (Vt > _v_min) {
			// lateral-directional support model (not part of the paper), standard FRD stability axes:
			// beta > 0 for wind from the right, Y = qS CYb beta, l = qSb (Clb beta + Clp p b/2V + Cla delta_a),
			// n = qSb (Cnb beta + Cnr r b/2V); FRD -> FLU flips y and z
			const double qt = 0.5 * _rho * Vt * Vt;
			const double beta = std::asin(std::clamp(-va.Y() / Vt, -1.0, 1.0));
			const double k = _span / (2.0 * Vt);
			const double p = om.X(), r = -om.Z();
			F_b.Y(F_b.Y() - qt * _S * _CYb * beta);
			M_b.X(M_b.X() + qt * _S * _span * (_Clb * beta + _Clp * p * k + _Cla * d_a));
			M_b.Z(M_b.Z() - qt * _S * _span * (_Cnb * beta + _Cnr * r * k));
		}

		const gz::math::Vector3d F_w = R.RotateVector(F_b);
		link.AddWorldWrench(ecm, F_w, R.RotateVector(M_b));   // applied at the center of mass

		gz::msgs::Double_V msg;

		for (double x : {t_sim, F_w.X(), F_w.Y(), F_w.Z(), M_b.X(), M_b.Y(), M_b.Z(), alpha, qbar, V, CL, CD, Cm, d_e,
				 d_a, wind.X(), wind.Y(), wind.Z()}) {
			msg.add_data(x);
		}

		_pub.Publish(msg);

		if (_pitot && t_sim >= _t_pitot + 1.0 / _pitot_rate - 1e-6) {
			_t_pitot = t_sim;
			gz::msgs::AirSpeed a;
			a.mutable_header()->mutable_stamp()->set_sec(static_cast<int64_t>(t_sim));
			a.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>((t_sim - std::floor(t_sim)) * 1e9));
			a.set_diff_pressure(0.5 * _rho * va.X() * std::fabs(va.X()) + _pitot_noise * _pitot_normal(_pitot_rng));
			a.set_temperature(288.15);
			_pitot_pub.Publish(a);
		}
	}

private:
	static std::vector<double> envList(const char *name)
	{
		std::vector<double> v;
		const char *e = std::getenv(name);

		if (e) {
			std::stringstream ss(e);
			std::string item;

			while (std::getline(ss, item, ',')) { v.push_back(std::stod(item)); }
		}

		return v;
	}

	void configureWind(const std::string &model_name)
	{
		const auto w0 = envList("TILTROTOR_WIND");

		if (w0.size() == 3) { _wind.Set(w0[0], w0[1], w0[2]); }

		const auto e = envList("TILTROTOR_GUST_DIR");

		if (e.size() == 3) { _gust_dir = gz::math::Vector3d(e[0], e[1], e[2]).Normalized(); }

		const auto g = envList("TILTROTOR_GUST");

		if (g.size() >= 3) {
			_gust_amp = g[0];
			_gust_dur = g[1];
			_gust_times.assign(g.begin() + 2, g.end());
		}

		const auto u = envList("TILTROTOR_TURB");

		if (u.size() == 3) {
			_turb_sigma = u[0];
			_turb_tau = u[1];
			_rng.seed(static_cast<uint32_t>(u[2]));
		}

		if (!_gust_times.empty()) {
			_node.Subscribe("/model/" + model_name + "/trc_wrench", &TiltrotorAeroSystem::onTrcWrench, this);
		}

		gzmsg << "[TiltrotorAeroSystem] wind " << _wind << ", gust/turbulence direction " << _gust_dir << ", "
		      << _gust_times.size() << " gusts of " << _gust_amp << " m/s and " << _gust_dur << " s, turbulence sigma "
		      << _turb_sigma << " m/s tau " << _turb_tau << " s" << std::endl;
	}

	void onTrcWrench(const gz::msgs::Double_V &msg)
	{
		if (msg.data_size() >= 7) { _t_profile.store(msg.data(6)); }
	}

	gz::math::Vector3d windAt(double t_sim)
	{
		double g = 0.0;
		const double tp = _t_profile.load();

		if (tp > 0.0) {
			for (double ti : _gust_times) {
				if (tp >= ti && tp <= ti + _gust_dur) { g += 0.5 * _gust_amp * (1.0 - std::cos(2.0 * M_PI * (tp - ti) / _gust_dur)); }
			}
		}

		if (_turb_sigma > 0.0 && t_sim > _t_turb) {
			const double dt = (_t_turb > 0.0) ? t_sim - _t_turb : 0.0;
			const double a = std::exp(-dt / _turb_tau);
			_turb = a * _turb + _turb_sigma * std::sqrt(1.0 - a * a) * _normal(_rng);
			_t_turb = t_sim;
		}

		return _wind + (g + _turb) * _gust_dir;
	}

	gz::sim::Entity joint(gz::sim::EntityComponentManager &ecm, const std::string &name)
	{
		if (name.empty()) {
			return gz::sim::kNullEntity;
		}

		const auto j = _model.JointByName(ecm, name);

		if (j != gz::sim::kNullEntity && !ecm.Component<gz::sim::components::JointPosition>(j)) {
			ecm.CreateComponent(j, gz::sim::components::JointPosition());
		}

		if (j == gz::sim::kNullEntity) {
			gzerr << "[TiltrotorAeroSystem] joint not found: " << name << std::endl;
		}

		return j;
	}

	static double position(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity j)
	{
		if (j == gz::sim::kNullEntity) {
			return 0.0;
		}

		const auto c = ecm.Component<gz::sim::components::JointPosition>(j);
		return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
	}

	gz::sim::Model _model{gz::sim::kNullEntity};
	std::string _link_name{"base_link"};
	std::string _elevator_name{"elevator_joint"}, _elevon_l_name{"left_elevon_joint"}, _elevon_r_name{"right_elevon_joint"};
	gz::sim::Entity _link{gz::sim::kNullEntity};
	gz::sim::Entity _elevator{gz::sim::kNullEntity}, _elevon_l{gz::sim::kNullEntity}, _elevon_r{gz::sim::kNullEntity};
	// paper, Table I (plant coefficients), and lateral support coefficients
	double _rho{1.225}, _S{0.30}, _cbar{0.25}, _span{1.2}, _i_w{0.0};
	double _CL0{0.25}, _CLa{4.8}, _CD0{0.06}, _CDa{0.60}, _Cm0{0.02}, _Cma{-0.40}, _Cmd{0.80};
	double _alpha_max{0.6}, _alpha_rev{2.0}, _v_min{1.0};
	double _CYb{-0.3}, _Clb{-0.05}, _Clp{-0.4}, _Cla{0.3}, _Cnb{0.06}, _Cnr{-0.1};
	double _elevator_sign{1.0}, _aileron_sign{1.0};
	gz::math::Vector3d _wind{0, 0, 0};
	gz::math::Vector3d _gust_dir{0, 1, 0};
	double _gust_amp{0.0}, _gust_dur{1.0};
	std::vector<double> _gust_times;
	double _turb_sigma{0.0}, _turb_tau{1.0}, _turb{0.0}, _t_turb{0.0};
	std::mt19937 _rng{1};
	std::normal_distribution<double> _normal{0.0, 1.0};
	std::atomic<double> _t_profile{0.0};
	gz::transport::Node _node;
	gz::transport::Node::Publisher _pub;
	bool _pitot{true};
	double _pitot_rate{100.0}, _pitot_noise{1.0}, _t_pitot{-1.0};
	std::mt19937 _pitot_rng{7};
	std::normal_distribution<double> _pitot_normal{0.0, 1.0};   // own object: the pair cache of _normal
	gz::transport::Node::Publisher _pitot_pub;
};
} // namespace custom

GZ_ADD_PLUGIN(custom::TiltrotorAeroSystem, gz::sim::System, custom::TiltrotorAeroSystem::ISystemConfigure,
	      custom::TiltrotorAeroSystem::ISystemPreUpdate)
