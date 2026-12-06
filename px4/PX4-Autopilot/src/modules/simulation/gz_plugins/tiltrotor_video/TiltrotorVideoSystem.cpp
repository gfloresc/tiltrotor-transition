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
 * @file TiltrotorVideoSystem.cpp
 *
 * Gazebo world system of the video world of tiltrotor_t1 (scripts/make_video_world.py, scripts/record_videos.sh),
 * after BlfVideoSystem of the multi-rotor project:
 *  - follow camera: the static camera model is placed at the vehicle position plus camera_offset (ENU), looking at
 *    the vehicle; follow_tc is the time constant of a low-pass on the position (0: rigid, the vehicle stays in the
 *    same place of the image and the ground moves); optional far follow camera far_camera_model with
 *    far_camera_offset (rigid), for a view of the vehicle on the path from farther away;
 *  - reference marker: sphere at the reference position of tiltrotor_ctrl, drawn at vehicle position - e, with
 *    e = e_x u + e_z up + y r from /model/<model>/trc_viz of gz_bridge ([t, state, e_x, e_z, y] in the paper frame),
 *    u the path direction (path_yaw, ENU) and r the right of the path, so that no frame origin is needed;
 *  - reference path: when the profile starts (state PROFILE), the path_count spheres path_prefix<i> are placed on the
 *    straight path of the profile, path_length along u at the altitude of the reference, or, with path_radius > 0
 *    (tiltrotor_ctrl TRC_PATH 1), on the circle of that radius tangent to u at the start, turning to the left for
 *    path_dir 1 and to the right for -1; on the circle, u and r are the tangent and its right at the vehicle and the
 *    camera offset (given for the start, where u = path_yaw) turns with the tangent;
 *  - vehicle trail: the trail_count spheres trail_prefix<i> hold the last positions of the vehicle, one every
 *    trail_period (ring buffer), cleared when the profile starts;
 *  - wide view (optional, circle world): models seen only by a fixed wide camera (visibility flags in the world): a
 *    beacon on the vehicle and a trail of the whole profile, both colored by the flight phase (hover, transition,
 *    cruise; phase_times = t1 t2 t3 t4 of the profile, the profile time from trc_viz), and the circle drawn with
 *    wide_path_count boxes along the tangent at the altitude of the path (wide_path_prefix<i>) and, for the far
 *    camera, as thin boxes at the same altitude, hidden within ground_path_gap of the vehicle so that they do not
 *    cover it (ground_path_prefix<i>; a track on the ground was seen beside the vehicle by parallax). Beacons:
 *    wide_beacon_prefix<phase>; trail:
 *    wide_trail_prefix<phase>_<i>, wide_trail_count per phase, one every wide_trail_period (no ring).
 * Hidden models are parked 50 m below the ground.
 */

#include <algorithm>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class TiltrotorVideoSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &, gz::sim::EventManager &) final
	{
		_model_prefix = sdf->Get<std::string>("model_prefix", _model_prefix).first;
		_link_name = sdf->Get<std::string>("link_name", _link_name).first;
		_camera_model = sdf->Get<std::string>("camera_model", _camera_model).first;
		_camera_offset = sdf->Get<gz::math::Vector3d>("camera_offset", _camera_offset).first;
		_follow_tc = sdf->Get<double>("follow_tc", _follow_tc).first;
		_far_camera_model = sdf->Get<std::string>("far_camera_model", "").first;
		_far_camera_offset = sdf->Get<gz::math::Vector3d>("far_camera_offset", _far_camera_offset).first;
		_reference_model = sdf->Get<std::string>("reference_model", _reference_model).first;
		_path_prefix = sdf->Get<std::string>("path_prefix", "").first;
		_path_count = sdf->Get<int>("path_count", 0).first;
		_path_length = sdf->Get<double>("path_length", 630.0).first;
		_trail_prefix = sdf->Get<std::string>("trail_prefix", "").first;
		_trail_count = sdf->Get<int>("trail_count", 0).first;
		_trail_period = sdf->Get<double>("trail_period", 0.1).first;
		_path_radius = sdf->Get<double>("path_radius", 0.0).first;
		_path_dir = (sdf->Get<int>("path_dir", 1).first < 0) ? -1.0 : 1.0;
		_wide_beacon_prefix = sdf->Get<std::string>("wide_beacon_prefix", "").first;
		_wide_trail_prefix = sdf->Get<std::string>("wide_trail_prefix", "").first;
		_wide_trail_count = sdf->Get<int>("wide_trail_count", 0).first;
		_wide_trail_period = sdf->Get<double>("wide_trail_period", 0.25).first;
		_wide_path_prefix = sdf->Get<std::string>("wide_path_prefix", "").first;
		_wide_path_count = sdf->Get<int>("wide_path_count", 0).first;
		_ground_path_prefix = sdf->Get<std::string>("ground_path_prefix", "").first;
		_ground_path_gap = sdf->Get<double>("ground_path_gap", _ground_path_gap).first;
		{
			std::istringstream ss(sdf->Get<std::string>("phase_times", "5 25 40 80").first);
			ss >> _phase_times[0] >> _phase_times[1] >> _phase_times[2] >> _phase_times[3];
		}
		const double yaw = sdf->Get<double>("path_yaw", M_PI / 2).first;
		_yaw0 = yaw;
		_u = gz::math::Vector3d(std::cos(yaw), std::sin(yaw), 0.0);
		_r = gz::math::Vector3d(std::sin(yaw), -std::cos(yaw), 0.0);

	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) final
	{
		if (_link == gz::sim::kNullEntity) {
			resolve(ecm);
			return;
		}

		const auto pose = gz::sim::Link(_link).WorldPose(ecm);

		if (!pose) {
			return;
		}

		const gz::math::Vector3d p = pose->Pos();
		const double t = std::chrono::duration<double>(info.simTime).count();

		// path frame at the vehicle: tangent u and its right r (horizontal, ENU)
		gz::math::Vector3d u = _u, r = _r;

		if (_circle) {
			gz::math::Vector3d d = p - _center;
			d.Z(0.0);
			const double rho = std::max(d.Length(), 1e-3);
			r = _path_dir * d / rho;
			u = gz::math::Vector3d(-r.Y(), r.X(), 0.0);
		}

		const double turn = std::atan2(u.Y(), u.X()) - _yaw0;
		const gz::math::Quaterniond q_turn(0.0, 0.0, turn);
		const double dt = (_t_last < 0.0) ? 0.0 : t - _t_last;
		_t_last = t;

		// follow camera
		if (_camera != gz::sim::kNullEntity) {
			if (!_cam_init || _follow_tc <= 0.0) {
				_p_cam = p;
				_cam_init = true;

			} else if (dt > 0.0) {
				_p_cam += (p - _p_cam) * std::min(1.0, dt / _follow_tc);
			}

			// offset and view direction turn with the path tangent
			const gz::math::Vector3d off = q_turn.RotateVector(_camera_offset);
			const gz::math::Vector3d d = -off;
			const gz::math::Quaterniond rot(0.0, std::atan2(-d.Z(), std::hypot(d.X(), d.Y())), std::atan2(d.Y(), d.X()));
			setPose(ecm, _camera, gz::math::Pose3d(_p_cam + off, rot));
		}

		if (_far_camera != gz::sim::kNullEntity) {
			setPose(ecm, _far_camera, lookAt(p, q_turn.RotateVector(_far_camera_offset)));
		}

		double state = 0.0, ex = 0.0, ez = 0.0, ey = 0.0, tp = 0.0;
		bool fresh = false;
		{
			std::lock_guard<std::mutex> lock(_mutex);
			fresh = _new_viz;
			_new_viz = false;
			state = _state;
			tp = _tp;
			ex = _ex;
			ez = _ez;
			ey = _ey;
		}

		const bool profile = static_cast<int>(state) == kStateProfile;

		if (fresh) {
			const gz::math::Vector3d pd = p - (ex * u + ez * gz::math::Vector3d::UnitZ + ey * r);

			if (_reference != gz::sim::kNullEntity) {
				setPose(ecm, _reference, gz::math::Pose3d(state > 0.5 ? pd : kHidden, gz::math::Quaterniond::Identity));
			}

			if (profile && !_prev_profile) {
				// whole reference path and a fresh trail at the profile start
				if (_path_radius > 0.0) {
					const gz::math::Vector3d left(-_u.Y(), _u.X(), 0.0);
					_center = pd + _path_dir * _path_radius * left;
					_circle = true;
				}

				for (size_t i = 0; i < _path.size(); i++) {
					const double s = _path_length * i / std::max<size_t>(1, _path.size() - 1);
					gz::math::Vector3d q = pd + s * _u;

					if (_circle) {
						const double a = std::atan2(pd.Y() - _center.Y(), pd.X() - _center.X()) + _path_dir * s / _path_radius;
						q = _center + _path_radius * gz::math::Vector3d(std::cos(a), std::sin(a), 0.0);
						q.Z(pd.Z());
					}

					setPose(ecm, _path[i], gz::math::Pose3d(q, gz::math::Quaterniond::Identity));
				}

				for (const auto &e : _trail) {
					setPose(ecm, e, gz::math::Pose3d(kHidden, gz::math::Quaterniond::Identity));
				}

				_trail_next = 0;

				// wide view: the circle as boxes along the tangent, a fresh phase trail
				if (_circle) {
					const double a0 = std::atan2(pd.Y() - _center.Y(), pd.X() - _center.X());

					for (size_t i = 0; i < _wide_path.size(); i++) {
						const double a = a0 + 2.0 * M_PI * i / _wide_path.size();
						gz::math::Vector3d q = _center + _path_radius * gz::math::Vector3d(std::cos(a), std::sin(a), 0.0);
						q.Z(pd.Z());
						setPose(ecm, _wide_path[i], gz::math::Pose3d(q, gz::math::Quaterniond(0.0, 0.0, a + M_PI / 2)));
					}

					for (size_t i = 0; i < _ground_path.size(); i++) {
						const double a = a0 + 2.0 * M_PI * i / _ground_path.size();
						gz::math::Vector3d q = _center + _path_radius * gz::math::Vector3d(std::cos(a), std::sin(a), 0.0);
						q.Z(pd.Z());
						_ground_pose[i] = gz::math::Pose3d(q, gz::math::Quaterniond(0.0, 0.0, a + M_PI / 2));
						_ground_shown[i] = false;
					}
				}

				for (auto &pool : _wide_trail) {
					for (const auto &e : pool) { setPose(ecm, e, gz::math::Pose3d(kHidden, gz::math::Quaterniond::Identity)); }
				}

				for (auto &n : _wide_next) { n = 0; }
			}

			_prev_profile = profile;
		}

		// wide view: beacon of the current phase on the vehicle, phase trail during the profile
		const int ph = phase(profile, tp);

		for (int k = 0; k < 3; k++) {
			if (_beacon[k] != gz::sim::kNullEntity) {
				setPose(ecm, _beacon[k], gz::math::Pose3d(k == ph ? p : kHidden, gz::math::Quaterniond::Identity));
			}
		}

		// far view: the circle segments near the vehicle are hidden
		for (size_t i = 0; i < _ground_path.size(); i++) {
			if (_ground_pose[i].Pos() == gz::math::Vector3d::Zero) { continue; }

			const gz::math::Vector3d dq = _ground_pose[i].Pos() - p;
			const bool show = std::hypot(dq.X(), dq.Y()) > _ground_path_gap;

			if (show != _ground_shown[i]) {
				setPose(ecm, _ground_path[i], show ? _ground_pose[i] : gz::math::Pose3d(kHidden, gz::math::Quaterniond::Identity));
				_ground_shown[i] = show;
			}
		}

		if (profile && !_wide_trail[ph].empty() && t - _last_wide_trail >= _wide_trail_period) {
			_last_wide_trail = t;

			if (_wide_next[ph] < _wide_trail[ph].size()) {
				setPose(ecm, _wide_trail[ph][_wide_next[ph]++], gz::math::Pose3d(p, gz::math::Quaterniond::Identity));
			}
		}

		// vehicle trail (ring: every trail_period the oldest sphere moves to the current position)
		if (!_trail.empty() && t - _last_trail >= _trail_period) {
			_last_trail = t;
			setPose(ecm, _trail[_trail_next], gz::math::Pose3d(p, gz::math::Quaterniond::Identity));
			_trail_next = (_trail_next + 1) % _trail.size();
		}
	}

private:
	static constexpr int kStateProfile = 3;   // trc_debug STATE_PROFILE
	inline static const gz::math::Vector3d kHidden{0.0, 0.0, -50.0};

	// camera at p + off looking at p
	static gz::math::Pose3d lookAt(const gz::math::Vector3d &p, const gz::math::Vector3d &off)
	{
		const gz::math::Vector3d d = -off;
		return gz::math::Pose3d(p + off, gz::math::Quaterniond(0.0, std::atan2(-d.Z(), std::hypot(d.X(), d.Y())),
					std::atan2(d.Y(), d.X())));
	}

	// 0 hover, 1 transition (forward or back), 2 cruise
	int phase(bool profile, double tp) const
	{
		if (!profile || tp < _phase_times[0] || tp >= _phase_times[3]) { return 0; }

		return (tp >= _phase_times[1] && tp < _phase_times[2]) ? 2 : 1;
	}

	void onViz(const gz::msgs::Double_V &msg)
	{
		if (msg.data_size() < 5) {
			return;
		}

		std::lock_guard<std::mutex> lock(_mutex);
		_tp = msg.data(0);
		_state = msg.data(1);
		_ex = msg.data(2);
		_ez = msg.data(3);
		_ey = msg.data(4);
		_new_viz = true;
	}

	void resolve(gz::sim::EntityComponentManager &ecm)
	{
		// the vehicle: first model whose name starts with model_prefix
		std::string model_name;
		ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
			[&](const gz::sim::Entity & e, const gz::sim::components::Model *, const gz::sim::components::Name * n) -> bool {
				if (n->Data().rfind(_model_prefix, 0) == 0)
				{
					const auto link = gz::sim::Model(e).LinkByName(ecm, _link_name);

					if (link != gz::sim::kNullEntity) {
						_link = link;
						model_name = n->Data();
						return false;
					}
				}

				return true;
			});

		if (_link == gz::sim::kNullEntity) {
			return;
		}

		_node.Subscribe("/model/" + model_name + "/trc_viz", &TiltrotorVideoSystem::onViz, this);
		_camera = find(ecm, _camera_model);
		_far_camera = find(ecm, _far_camera_model);
		_reference = find(ecm, _reference_model);

		for (int i = 0; i < _path_count; i++) {
			_path.push_back(find(ecm, _path_prefix + std::to_string(i)));
		}

		for (int i = 0; i < _trail_count; i++) {
			_trail.push_back(find(ecm, _trail_prefix + std::to_string(i)));
		}

		for (int k = 0; k < 3; k++) {
			_beacon[k] = _wide_beacon_prefix.empty() ? gz::sim::kNullEntity : find(ecm, _wide_beacon_prefix + std::to_string(k));

			for (int i = 0; i < _wide_trail_count && !_wide_trail_prefix.empty(); i++) {
				_wide_trail[k].push_back(find(ecm, _wide_trail_prefix + std::to_string(k) + "_" + std::to_string(i)));
			}
		}

		for (int i = 0; i < _wide_path_count && !_wide_path_prefix.empty(); i++) {
			_wide_path.push_back(find(ecm, _wide_path_prefix + std::to_string(i)));
		}

		for (int i = 0; i < _wide_path_count && !_ground_path_prefix.empty(); i++) {
			_ground_path.push_back(find(ecm, _ground_path_prefix + std::to_string(i)));
			_ground_pose.emplace_back(gz::math::Vector3d::Zero, gz::math::Quaterniond::Identity);
			_ground_shown.push_back(true);
		}
	}

	static gz::sim::Entity find(gz::sim::EntityComponentManager &ecm, const std::string &name)
	{
		if (name.empty()) {
			return gz::sim::kNullEntity;
		}

		return ecm.EntityByComponents(gz::sim::components::Name(name), gz::sim::components::Model());
	}

	static void setPose(gz::sim::EntityComponentManager &ecm, gz::sim::Entity e, const gz::math::Pose3d &pose)
	{
		// static models: update the Pose component (read by the rendering and sensors systems)
		if (e == gz::sim::kNullEntity) {
			return;
		}

		auto comp = ecm.Component<gz::sim::components::Pose>(e);

		if (comp) {
			*comp = gz::sim::components::Pose(pose);
			ecm.SetChanged(e, gz::sim::components::Pose::typeId, gz::sim::ComponentState::OneTimeChange);
		}
	}

	gz::transport::Node _node;
	std::mutex _mutex;
	std::string _model_prefix{"tiltrotor_t1"};
	std::string _link_name{"base_link"};
	std::string _camera_model{"trc_cam"};
	gz::math::Vector3d _camera_offset{3.2, -1.6, 0.9};
	double _path_radius{0.0}, _path_dir{1.0}, _yaw0{M_PI / 2};
	gz::math::Vector3d _center;
	bool _circle{false};
	double _follow_tc{0.0};
	std::string _far_camera_model;
	gz::math::Vector3d _far_camera_offset{20.0, -12.0, 9.0};
	gz::sim::Entity _far_camera{gz::sim::kNullEntity};
	std::string _reference_model{"trc_ref"};
	std::string _path_prefix, _trail_prefix;
	int _path_count{0}, _trail_count{0};
	double _path_length{630.0}, _trail_period{0.1};
	gz::math::Vector3d _u{0, 1, 0}, _r{1, 0, 0};
	gz::sim::Entity _link{gz::sim::kNullEntity}, _camera{gz::sim::kNullEntity}, _reference{gz::sim::kNullEntity};
	std::vector<gz::sim::Entity> _path, _trail;
	size_t _trail_next{0};
	gz::math::Vector3d _p_cam;
	bool _cam_init{false}, _new_viz{false}, _prev_profile{false};
	double _state{0.0}, _ex{0.0}, _ez{0.0}, _ey{0.0}, _tp{0.0};
	std::string _wide_beacon_prefix, _wide_trail_prefix, _wide_path_prefix, _ground_path_prefix;
	int _wide_trail_count{0}, _wide_path_count{0};
	double _wide_trail_period{0.25}, _last_wide_trail{-1e9};
	double _phase_times[4] {5.0, 25.0, 40.0, 80.0};
	gz::sim::Entity _beacon[3] {gz::sim::kNullEntity, gz::sim::kNullEntity, gz::sim::kNullEntity};
	std::vector<gz::sim::Entity> _wide_trail[3], _wide_path, _ground_path;
	std::vector<gz::math::Pose3d> _ground_pose;
	std::vector<bool> _ground_shown;
	double _ground_path_gap{6.0};
	size_t _wide_next[3] {0, 0, 0};
	double _t_last{-1.0}, _last_trail{-1e9};
};
} // namespace custom

GZ_ADD_PLUGIN(custom::TiltrotorVideoSystem, gz::sim::System, custom::TiltrotorVideoSystem::ISystemConfigure,
	      custom::TiltrotorVideoSystem::ISystemPreUpdate)
