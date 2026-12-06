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
 * @file TiltrotorWrenchSystem.cpp
 *
 * External wrench of scenario S2 on tiltrotor_t1: the last message on /model/<model>/trc_wrench (Double_V:
 * force in world ENU [N], torque in body FLU [N m], from gz_bridge) is applied at the centre of mass of the link at
 * every physics step. The applied wrench is published back on /model/<model>/trc_wrench_applied (sim time, force
 * ENU, torque FLU) for the log.
 */

#include <mutex>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class TiltrotorWrenchSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) final
	{
		_model = gz::sim::Model(entity);
		_link_name = sdf->Get<std::string>("link_name", _link_name).first;
		const std::string base = "/model/" + _model.Name(ecm);
		_node.Subscribe(base + "/trc_wrench", &TiltrotorWrenchSystem::onWrench, this);
		_pub = _node.Advertise<gz::msgs::Double_V>(base + "/trc_wrench_applied");
		gzmsg << "[TiltrotorWrenchSystem] " << base << "/trc_wrench -> " << _link_name << std::endl;
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) final
	{
		if (info.paused) {
			return;
		}

		if (_link == gz::sim::kNullEntity) {
			_link = _model.LinkByName(ecm, _link_name);
			return;
		}

		gz::math::Vector3d F, Tb;
		{
			std::lock_guard<std::mutex> lock(_mutex);
			F = _force;
			Tb = _torque;
		}

		if (F == gz::math::Vector3d::Zero && Tb == gz::math::Vector3d::Zero) {
			return;
		}

		const gz::sim::Link link(_link);
		const auto pose = link.WorldPose(ecm);

		if (!pose) {
			return;
		}

		link.AddWorldWrench(ecm, F, pose->Rot().RotateVector(Tb));

		if (++_count % 10 == 0) {   // 100 Hz echo for the log
			gz::msgs::Double_V msg;
			msg.add_data(std::chrono::duration<double>(info.simTime).count());

			for (int i = 0; i < 3; i++) { msg.add_data(F[i]); }

			for (int i = 0; i < 3; i++) { msg.add_data(Tb[i]); }

			_pub.Publish(msg);
		}
	}

private:
	void onWrench(const gz::msgs::Double_V &msg)
	{
		if (msg.data_size() < 6) {
			return;
		}

		std::lock_guard<std::mutex> lock(_mutex);
		_force.Set(msg.data(0), msg.data(1), msg.data(2));
		_torque.Set(msg.data(3), msg.data(4), msg.data(5));
	}

	gz::sim::Model _model{gz::sim::kNullEntity};
	gz::sim::Entity _link{gz::sim::kNullEntity};
	std::string _link_name{"base_link"};
	gz::transport::Node _node;
	gz::transport::Node::Publisher _pub;
	std::mutex _mutex;
	gz::math::Vector3d _force, _torque;
	unsigned _count{0};
};
} // namespace custom

GZ_ADD_PLUGIN(custom::TiltrotorWrenchSystem, gz::sim::System, custom::TiltrotorWrenchSystem::ISystemConfigure,
	      custom::TiltrotorWrenchSystem::ISystemPreUpdate)
