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
 * @file TiltrotorServoSystem.cpp
 *
 * Geared position servo for the tilt and control-surface joints of tiltrotor_t1 (support model, not in the paper).
 *
 * The command response is the identified second order (wn, zeta): a reference model
 *   y'' = wn^2 (r - y) - 2 zeta wn y'
 * is integrated at every physics step from the commanded angle r (gz topic /model/<model>/<sub_topic>, Double, as
 * the JointPositionController it replaces), and the joint is driven to it with a velocity command
 *   v_cmd = y' + k_c (y - q)        (physics velocity servo, effort limit of the joint)
 * so that the joint follows the model rigidly relative to the fuselage, as a geared servo whose gear train is not
 * back-driven by the motion of the fuselage. With the JointPositionController PD the tilt assembly lagged the
 * fuselage pitch (relative response -theta_ddot / (s^2 + 2 zeta wn s + wn^2)), which a real geared servo does not do.
 */

#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class TiltrotorServoSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) final
	{
		_model = gz::sim::Model(entity);
		_joint_name = sdf->Get<std::string>("joint_name", _joint_name).first;
		_wn = sdf->Get<double>("wn", _wn).first;
		_zeta = sdf->Get<double>("zeta", _zeta).first;
		_kc = sdf->Get<double>("k_c", _kc).first;
		_lo = sdf->Get<double>("lower", _lo).first;
		_hi = sdf->Get<double>("upper", _hi).first;
		const std::string sub = sdf->Get<std::string>("sub_topic", "servo").first;
		const std::string topic = "/model/" + _model.Name(ecm) + "/" + sub;
		_node.Subscribe(topic, &TiltrotorServoSystem::onCommand, this);

		// optional disturbance acceleration of scenario S2 (Delta_gamma acts on the joint as in the reference)
		if (sdf->HasElement("dist_topic")) {
			_node.Subscribe("/model/" + _model.Name(ecm) + "/" + sdf->Get<std::string>("dist_topic"),
					&TiltrotorServoSystem::onDist, this);
		}
		gzmsg << "[TiltrotorServoSystem] " << _joint_name << " <- " << topic << ": wn " << _wn << ", zeta " << _zeta
		      << ", k_c " << _kc << std::endl;
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) final
	{
		if (info.paused) {
			return;
		}

		if (_joint == gz::sim::kNullEntity) {
			_joint = _model.JointByName(ecm, _joint_name);

			if (_joint == gz::sim::kNullEntity) {
				return;
			}

			gz::sim::Joint(_joint).EnablePositionCheck(ecm, true);
			gz::sim::Joint(_joint).EnableVelocityCheck(ecm, true);
			return;
		}

		const auto pos = ecm.Component<gz::sim::components::JointPosition>(_joint);

		if (!pos || pos->Data().empty()) {
			return;
		}

		const double q = pos->Data()[0];

		if (!_init) {   // reference model at rest at the current joint angle until the first command
			_y = q;
			_yd = 0.0;
			_init = true;
		}

		double r, dist;
		{
			std::lock_guard<std::mutex> lock(_mutex);
			r = _have_cmd ? _cmd : _y;
			dist = _dist;
		}

		r = std::clamp(r, _lo, _hi);
		const double dt = std::chrono::duration<double>(info.dt).count();
		// reference model: RK4 with 10 substeps per physics step (the command is held over the step)
		const int n = 10;
		const double h = dt / n;
		auto f = [&](double y, double yd) { return _wn * _wn * (r - y) - 2.0 * _zeta * _wn * yd + dist; };

		for (int i = 0; i < n; i++) {
			const double k1y = _yd, k1v = f(_y, _yd);
			const double k2y = _yd + 0.5 * h * k1v, k2v = f(_y + 0.5 * h * k1y, _yd + 0.5 * h * k1v);
			const double k3y = _yd + 0.5 * h * k2v, k3v = f(_y + 0.5 * h * k2y, _yd + 0.5 * h * k2v);
			const double k4y = _yd + h * k3v, k4v = f(_y + h * k3y, _yd + h * k3v);
			_y += h / 6.0 * (k1y + 2 * k2y + 2 * k3y + k4y);
			_yd += h / 6.0 * (k1v + 2 * k2v + 2 * k3v + k4v);
		}
		const double v = _yd + _kc * (_y - q);
		gz::sim::Joint(_joint).SetVelocity(ecm, {v});
	}

private:
	void onCommand(const gz::msgs::Double &msg)
	{
		std::lock_guard<std::mutex> lock(_mutex);
		_cmd = msg.data();
		_have_cmd = true;
	}

	void onDist(const gz::msgs::Double &msg)
	{
		std::lock_guard<std::mutex> lock(_mutex);
		_dist = msg.data();
	}

	double _dist{0.0};
	gz::sim::Model _model{gz::sim::kNullEntity};
	gz::sim::Entity _joint{gz::sim::kNullEntity};
	std::string _joint_name;
	gz::transport::Node _node;
	std::mutex _mutex;
	double _cmd{0.0};
	bool _have_cmd{false};
	bool _init{false};
	double _y{0.0}, _yd{0.0};
	double _wn{30.0}, _zeta{0.85}, _kc{200.0};
	double _lo{-1e9}, _hi{1e9};
};
} // namespace custom

GZ_ADD_PLUGIN(custom::TiltrotorServoSystem, gz::sim::System, custom::TiltrotorServoSystem::ISystemConfigure,
	      custom::TiltrotorServoSystem::ISystemPreUpdate)
