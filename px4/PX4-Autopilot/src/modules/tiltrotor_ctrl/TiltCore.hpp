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
 * @file TiltCore.hpp
 *
 * Longitudinal transition law of the tilt-rotor paper (pack v17), independent of uORB so that the same code runs in
 * PX4 and in the host simulator. Line by line port of spec/tiltrotor_pack/sim_python/sim_tiltrotor.py
 * (reference(), gamma_star(), tilt_schedule(), required_force(), hfun(), allocate(), controller()), same evaluation
 * order of every expression so that the host simulator reproduces reference.csv to round-off:
 *
 *  - reference x_d(t) (C^3 smoothstep of the airspeed), z_d, theta_ref(t); conversion schedule gamma*(t) (eq. 10),
 *  - translational backstepping (eqs. 12-14) -> required specific force u,
 *  - allocation h(theta_d) = 0 with the measured tilt, Newton warm-started (eqs. 15-18) -> theta_d, T,
 *  - composite adaptive lift (eqs. 19-21): tracking term, prediction error, concurrent-learning memory,
 *  - directional derivative of theta_d along the measured motion,
 *  - generalized super-twisting pitch and tilt loops (eqs. 22-24),
 *  - realization (support functions): torque split eq. (44) and the tilt servo command as the double integral of
 *    u_gamma.
 *
 * Paper frame: x forward, z up, theta nose up, gamma tilt from the body vertical toward the nose, phi = gamma - theta,
 * alpha = theta + i_w - vartheta. SI units, radians. The call sequence per control step is
 *   allocate(meas) -> (accelerations available) -> finish(meas, ax, az, record) -> integrate(h) (sampled data).
 * The split lets the host simulator feed the ideal accelerometer of the reference, which depends on the thrust T
 * computed in the same step.
 */

#pragma once

#include <cmath>

namespace tiltrotor
{

static constexpr double kPi = 3.14159265358979323846;
static constexpr int kMemMax = 32;
static constexpr int kOutMax = 64;   // samples leaving the memory (smooth weights), at most TAU_MEM / 10 ms

// std::min / std::max with the same semantics; <algorithm> is not available in the NuttX (flight controller) build
template<typename T> constexpr const T &min(const T &a, const T &b) { return (b < a) ? b : a; }
template<typename T> constexpr const T &max(const T &a, const T &b) { return (a < b) ? b : a; }

inline double deg2rad(double d) { return d * (kPi / 180.0); }   // numpy.deg2rad

struct Params {
	// vehicle (Table I); nominal lift used by the schedule and as the initial estimate
	double m{2.0}, g{9.81}, rho{1.225}, S{0.30}, cbar{0.25};
	double CL0{0.20}, CLa{4.0};
	double CD0{0.06}, CDa{0.60};
	double Cm0{0.02}, Cma{-0.40}, Cmd{0.80};
	double J{0.05}, Tmax{40.0}, l1{0.40};
	double eps_tilt{deg2rad(15.0)};   // tilt range [-eps, pi/2 + eps]
	double th_max{deg2rad(25.0)};     // admissible pitch reference
	double i_w{0.0};                  // wing incidence; set by setTrimIncidence() (geometric, independent of g)

	// reference profile
	double Vc{14.0}, zd0{20.0}, t1{5.0}, t2{25.0}, t3{40.0}, t4{80.0};
	double theta_b{deg2rad(7.0)}, tp_unload{15.0}, C_rho{0.03};

	// translational gains
	double k1{1.0}, k1p{0.05}, k2{2.0}, k2p{0.05}, k3{1.0}, k3p{0.05}, k4{2.0}, k4p{0.10};
	// pitch and tilt loops (v17)
	double lam_th{3.0}, b_th[4] {4.0, 3.0, 5.0, 2.0};
	double lam_ga{3.0}, b_ga[4] {2.0, 1.5, 1.0, 0.5};

	// adaptation
	bool adapt{true};
	double Gamma[2] {0.5, 20.0};
	double kappa{0.2}, kappa_c{0.2};
	int nmem{15};
	double pi_lo[2] {0.1, 3.0}, pi_hi[2] {0.35, 6.0};
	double qbar_rec{5.0};      // memory records only above this dynamic pressure [Pa]
	double mem_novelty{0.05};  // relative distance to the last stored regressor to record (memory not full)

	// regularizations of the controller (paper v23): the aerodynamic model of the law is faded out below V_chi1
	// (chi = 0 for V <= V_chi0, C^3 smoothstep up to 1 at V_chi1); smooth projection onto the box with a boundary
	// layer of width proj_eps (fraction of the box width) and psi(s) = (s + sqrt(s^2 + mu^2)) / 2; memory samples
	// enter and leave with a C^3 weight over tau_mem
	double V_chi0{0.5}, V_chi1{1.0};
	double proj_eps{0.02}, proj_mu{1e-3};
	double tau_mem{0.2};

	// numerics of the reference
	int newton_iter{30};
	double newton_h{1e-7}, newton_tol{1e-13};
	double dir_h{1e-5};        // directional derivative of theta_d
	double sched_h{1e-3};      // central differences of the schedule

	// realization (support functions)
	double qbar0{20.0};        // torque split eq. (44) [Pa]
	double delta_max{0.5};     // elevator command limit [rad]

	// wing incidence from the cruise trim with the nominal lift: 0.5 rho Vc^2 S C_L(i_w) = m g_trim
	void setTrimIncidence(double g_trim = 9.81) { i_w = (2 * m * g_trim / (rho * Vc * Vc * S) - CL0) / CLa; }
	Params() { setTrimIncidence(); }
};

struct Ref {
	double xd, vx, ax, jx, zd, vz, az, th, th1, th2;
};

struct Aero {
	double fx, fz, Ma, al;
};

// measurements in the paper frame
struct Meas {
	double t;                       // time from the start of the profile [s]
	double x, vx, z, vz;            // position and velocity
	double th, q;                   // pitch and pitch rate
	double ga, gad;                 // tilt angle and rate (measured joint)
};

// every signal of the law (columns of REF_COLUMNS)
struct Out {
	double ux, uz, xi[4];
	double th_d_raw, th_d, th_d_dot, hprime;
	double T, tau, Ma;
	double e_t, st, I_th, dIth;
	double gam_d, gam_d_dot, gam_d_ddot, e_g, sg, I_ga, dIga, u_g;
	double p[2], dp[2], lam, zeta[2];
	bool th_d_sat;
};

class TiltCore
{
public:
	void setParams(const Params &P) { _P = P; _a = 1.0 / P.m; }
	const Params &params() const { return _P; }

	// estimates at the nominal lift, integrators and memory cleared, Newton guess theta = 0
	void reset();
	// estimates at the nominal lift, memory cleared (start of the profile after the support phases)
	void resetAdaptation() { p[0] = _P.CL0; p[1] = _P.CLa; lam = 0.0; _nmem = 0; _nout = 0; }

	Ref reference(double t) const;

	// support phases (takeoff, hover before the profile, landing; not part of the law): the reference is given by the
	// caller at time t0 (propagated with constant acceleration for the steps of the numerical derivatives), the tilt
	// schedule is gamma_d = 0 and the aerodynamic model of the law is off (the paper model does not hold in vertical
	// flight), which also stops the adaptation. clearOverride() returns to the profile of the paper.
	void setOverride(double t0, double x, double vx, double ax, double z, double vz, double az);
	void clearOverride() { _ovr.active = false; }
	// wind estimate in the paper frame (measurement processing of the wrapper, not part of the law): the aerodynamic
	// model of the law (allocation, adaptation, nominal moment) takes the air-relative velocity v - w; with w = 0
	// (the reference) the arithmetic is unchanged
	void setWind(double wx, double wz) { _wx = wx; _wz = wz; }
	bool overrideActive() const { return _ovr.active; }
	Aero aero(double vx, double vz, double th, double cl0, double cla) const;
	// aerodynamic model of the law: chi(V) times aero()
	Aero aeroC(double vx, double vz, double th, double cl0, double cla) const;
	double chi(double V2) const;
	double gammaStar(double t) const;
	void tiltSchedule(double t, double &g0, double &g1, double &g2) const;

	// stage 1: translational loop and allocation with the current estimates
	void allocate(const Meas &y);
	// stage 2: adaptation, directional derivative of theta_d, pitch and tilt loops; (ax, az) inertial
	// accelerations (gravity removed); Tz: thrust subtracted in the lift measurement zeta (eq. 19): the commanded
	// T (pass out().T) or its motor-model estimate T_hat (pack 5c); record: memory sample instant (every 10 ms)
	void finish(const Meas &y, double ax, double az, double Tz, bool record);
	// sampled-data integrators of the law (Euler at the control period), estimates clipped to the box
	void integrate(double h);

	const Out &out() const { return _o; }

	// law states (the continuous-time host simulator integrates them itself)
	double I_th{0.0}, I_ga{0.0}, p[2] {0.0, 0.0};
	double th_guess{0.0};
	double lam{0.0};
	int memSize() const { return _nmem; }

	// realization: torque split eq. (44) into the front/rear pair thrusts and the elevator
	struct Split {
		double Tf, Tr, delta, den;
	};
	Split split(double T, double tau, double qbar, double gamma) const;

private:
	struct Mem {
		double Y[2][2];
		double y[2];
		double t_in, t_out;   // entry time; exit time (samples leaving the memory)
	};

	void requiredForce(double t, double x, double vx, double z, double vz, double &ux, double &uz, double xi[4]) const;
	void hfun(double th, double ux, double uz, double vx, double vz, double ga, double p0, double pa,
		  double &h, double &aT) const;
	// returns theta_d (unsaturated) and T (unsaturated); hprime of the last Newton iteration
	double allocateAt(double t, double x, double vx, double z, double vz, double ga, double p0, double pa,
			  double guess, double &T, double &hprime, double &ux, double &uz, double xi[4]) const;
	double lamMin(const Mem *mem, int n) const;
	double memWeight(double t, const Mem &M, bool leaving) const;
	void proj(double w[2]) const;

	struct Override {
		bool active{false};
		double t0, x, vx, ax, z, vz, az;
	};

	Params _P{};
	Override _ovr{};
	double _a{0.5};
	double _wx{0.0}, _wz{0.0};
	Out _o{};
	Mem _mem[kMemMax] {};
	int _nmem{0};
	Mem _out[kOutMax] {};
	int _nout{0};
	Mem _trial[kMemMax] {};   // scratch of the memory replacement
};

} // namespace tiltrotor
