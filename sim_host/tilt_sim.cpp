// Host simulator of tiltrotor_ctrl: the controller is the PX4 module's own TiltCore.cpp, the plant and the loop are
// a C++ copy of run_reference() of spec/tiltrotor_pack/sim_python/sim_tiltrotor.py (pack v19), so that the output
// matches the reference CSVs column by column.
//
//   tilt_sim mode=continuous|sampled|measured [nominal=1] [v18=1] [tau_motor=0.02] [csv=out.csv]
//
// continuous : controller at every RK4 step (dt 0.5 ms), integrators of the law in the RK4 state -> reference.csv
// sampled    : controller at 1 kHz with zero-order hold, position/velocity held at 100 Hz, first-order lag tau_motor
//              on T and tau, Euler integrators -> reference_sampled.csv
// measured   : sampled + identified actuators (pack 5b): torque split (44), motor delay and asymmetric lag per pair,
//              tilt and elevator as second-order servos with delay, tilt command = double integral of u_gamma;
//              v18=1 adds the module measurement processing of pack 5c (v19: filtered derivative of the held velocity) -> reference_measured*.csv
// Rows at 1 kHz with the REF_COLUMNS of the reference.

#include "TiltCore.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

using namespace tiltrotor;

namespace
{

const char *kColumns =
	"t,x,vx,z,vz,theta,q,gamma,gamma_dot,x_d,vx_d,ax_d,z_d,theta_ref,u_x,u_z,xi1,xi2,xi3,xi4,theta_d,theta_d_dot,"
	"hprime,T,tau,Ma_nom,sigma_th,I_th,gamma_d,gamma_d_dot,gamma_d_ddot,sigma_ga,I_ga,u_gamma,CL0_hat,CLa_hat,"
	"dCL0_hat,dCLa_hat,lambda_min,zeta_x,zeta_z,ax_meas,az_meas,Delta_x,Delta_z,Delta_theta,Delta_gamma,T_applied,"
	"tau_applied,gamma_cmd,T_f_applied,T_r_applied,delta_applied";

struct Cfg {
	std::string mode{"continuous"};
	bool dist{true};
	bool v18{false};
	double tau_motor{0.0};
	double dt{5e-4}, ctrl_hz{1000.0}, pos_hz{100.0}, Tend{90.0};
	// plant lift (unknown to the controller)
	double CL0_true{0.25}, CLa_true{4.8};
	// measured actuator model (ACT)
	double motor_delay{0.002}, tau_up{0.0125}, tau_down{0.025};
	double servo_delay{0.002}, servo_wn{30.0}, servo_zeta{0.85};
	std::string csv;
};

using Vec = std::array<double, 12>;

struct Dist {
	double x, z, th, ga;
};

Dist dist(const Cfg &c, double t)
{
	if (!c.dist) { return {0.0, 0.0, 0.0, 0.0}; }

	return {0.25 * std::sin(0.7 * t) + 0.15, 0.10 * std::cos(0.5 * t) - 0.05, 0.5 * std::sin(2.0 * t),
		0.3 * std::sin(1.5 * t) + 0.2};
}

} // namespace

int main(int argc, char **argv)
{
	Cfg cfg;

	for (int k = 1; k < argc; k++) {
		const char *eq = strchr(argv[k], '=');

		if (!eq) { fprintf(stderr, "bad argument %s\n", argv[k]); return 2; }

		const std::string key(argv[k], eq - argv[k]), val(eq + 1);

		if (key == "mode") { cfg.mode = val; }

		else if (key == "nominal") { cfg.dist = val != "1"; }

		else if (key == "v18") { cfg.v18 = val == "1"; }

		else if (key == "tau_motor") { cfg.tau_motor = atof(val.c_str()); }

		else if (key == "servo_delay") { cfg.servo_delay = atof(val.c_str()); }

		else if (key == "csv") { cfg.csv = val; }

		else { fprintf(stderr, "unknown key %s\n", key.c_str()); return 2; }
	}

	const bool measured = cfg.mode == "measured";
	const bool sampled = measured || cfg.mode == "sampled";
	const bool v18 = measured && cfg.v18;

	Params P;   // pack defaults, g = 9.81 as in the reference
	TiltCore core;
	core.setParams(P);
	core.reset();
	const double m = P.m, g = P.g, a = 1.0 / m, dt = cfg.dt;

	auto plantAcc = [&](const Vec & X, double t, double T, double tau, double u_g, double out[4]) {
		const Aero f = core.aero(X[1], X[3], X[4], cfg.CL0_true, cfg.CLa_true);
		const Dist d = dist(cfg, t);
		const double ph = X[6] - X[4];
		out[0] = a * T * std::sin(ph) + f.fx + d.x;
		out[1] = a * T * std::cos(ph) + f.fz - g + d.z;
		out[2] = (tau + f.Ma) / P.J + d.th;
		out[3] = u_g + d.ga;
	};

	const int nmd = (int)std::lround(cfg.motor_delay / dt);
	const int nsd = (int)std::lround(cfg.servo_delay / dt);
	double Tf_a = 0.5 * m * g, Tr_a = 0.5 * m * g, dl = 0.0, dl_dot = 0.0, g_cmd = 0.0, g_cmd_dot = 0.0;
	double T_hat = m * g;
	std::deque<std::pair<double, double>> qT(nmd + 1, {Tf_a, Tr_a});   // (Tf_cmd, Tr_cmd)
	std::deque<std::pair<double, double>> qS(nsd + 1, {0.0, 0.0});     // (gamma_cmd, delta_cmd)
	double cmd[4] {Tf_a, Tr_a, 0.0, 0.0};                                // Tf, Tr, delta, gamma
	double servo_ref = 0.0;

	const long N = std::lround(cfg.Tend / dt);
	const int nctrl = std::max(1, (int)std::lround(1.0 / (cfg.ctrl_hz * dt)));
	const int npos = std::max(1, (int)std::lround(1.0 / (cfg.pos_hz * dt)));
	Vec X{-1.0, 0.0, P.zd0 - 0.8, 0.0, 0.10, 0.0, 0.0, 0.0, 0.0, 0.0, P.CL0, P.CLa};
	double acc_meas[2] {0.0, 0.0};
	double pos_hold[4] {X[0], X[1], X[2], X[3]}, t_hold = 0.0;
	// v19: accelerations for (19) and dot theta_d = filtered derivative s/(tau s + 1) of the held velocity, at the
	// control rate
	const double acc_tau = 0.010;
	double v_prev[2] {0.0, 0.0}, acc_f[2] {0.0, 0.0};
	bool have_v_prev = false;
	double T_app = 0.0, tau_app = 0.0;
	Out c{};

	FILE *fo = cfg.csv.empty() ? nullptr : fopen(cfg.csv.c_str(), "w");

	if (fo) { fprintf(fo, "%s\n", kColumns); }

	for (long i = 0; i < N; i++) {
		const double t = i * dt;

		if (i % npos == 0) {
			for (int k = 0; k < 4; k++) { pos_hold[k] = X[k]; }

			t_hold = t;
		}

		if (!sampled || i % nctrl == 0) {
			Vec Xm = X;

			if (sampled) {
				for (int k = 0; k < 4; k++) { Xm[k] = pos_hold[k]; }

				if (v18) {   // position extrapolated with the held velocity between samples (module side)
					Xm[0] = pos_hold[0] + pos_hold[1] * (t - t_hold);
					Xm[2] = pos_hold[2] + pos_hold[3] * (t - t_hold);
				}
			}

			Meas y{t, Xm[0], Xm[1], Xm[2], Xm[3], Xm[4], Xm[5], Xm[6], Xm[7]};
			core.I_th = Xm[8];
			core.I_ga = Xm[9];
			core.p[0] = Xm[10];
			core.p[1] = Xm[11];
			core.allocate(y);
			// accelerations: v19 measured = dirty derivative of the held velocity; otherwise the ideal accelerometer of
			// the reference (commanded thrust, true aerodynamics and disturbance)
			const double T = core.out().T;
			double ax = 0.0, az = 0.0;

			if (v18) {
				const double hc = nctrl * dt;
				const double vnow[2] {pos_hold[1], pos_hold[3]};

				if (!have_v_prev) { v_prev[0] = vnow[0]; v_prev[1] = vnow[1]; have_v_prev = true; }

				for (int j = 0; j < 2; j++) {
					acc_f[j] = acc_f[j] + hc / (acc_tau + hc) * ((vnow[j] - v_prev[j]) / hc - acc_f[j]);
					v_prev[j] = vnow[j];
				}

				ax = acc_f[0];
				az = acc_f[1];

			} else {
				const Aero f = core.aero(y.vx, y.vz, y.th, cfg.CL0_true, cfg.CLa_true);
				const Dist d = dist(cfg, t);
				ax = a * T * std::sin(y.ga - y.th) + f.fx + d.x;
				az = a * T * std::cos(y.ga - y.th) + f.fz - g + d.z;
			}
			core.finish(y, ax, az, v18 ? T_hat : T, i % 20 == 0);
			c = core.out();

			if (sampled) {   // discrete-time integrators of the law (Euler at the control period)
				core.integrate(nctrl * dt);
				X[8] = core.I_th;
				X[9] = core.I_ga;
				X[10] = core.p[0];
				X[11] = core.p[1];
			}
		}

		if (measured) {
			if (i % nctrl == 0) {   // module side: torque split (44) and tilt command integration
				const double hc = nctrl * dt;
				const double qb = 0.5 * P.rho * (std::pow(X[1], 2) + std::pow(X[3], 2));
				const TiltCore::Split s = core.split(c.T, c.tau, qb, X[6]);
				g_cmd_dot += hc * c.u_g;
				g_cmd += hc * g_cmd_dot;
				g_cmd = std::min(std::max(g_cmd, -P.eps_tilt), kPi / 2 + P.eps_tilt);
				cmd[0] = s.Tf;
				cmd[1] = s.Tr;
				cmd[2] = s.delta;
				cmd[3] = g_cmd;
			}

			qT.push_back({cmd[0], cmd[1]});
			qT.pop_front();
			qS.push_back({cmd[3], cmd[2]});
			qS.pop_front();
			const double Tf_d = qT.front().first, Tr_d = qT.front().second;
			const double gc_d = qS.front().first, dc_d = qS.front().second;
			const double tu = cfg.tau_up, td = cfg.tau_down;

			if (v18) {   // module-side estimate of the applied thrust for the lift measurement
				T_hat += dt * (c.T - T_hat) / (c.T > T_hat ? tu : td);
			}

			Tf_a += dt * (Tf_d - Tf_a) / (Tf_d > Tf_a ? tu : td);
			Tr_a += dt * (Tr_d - Tr_a) / (Tr_d > Tr_a ? tu : td);
			const double wn = cfg.servo_wn, ze = cfg.servo_zeta;
			const double dl_dd = wn * wn * (dc_d - dl) - 2 * ze * wn * dl_dot;
			dl_dot += dt * dl_dd;
			dl += dt * dl_dot;
			const double qb = 0.5 * P.rho * (std::pow(X[1], 2) + std::pow(X[3], 2));
			T_app = Tf_a + Tr_a;
			tau_app = P.l1 * (Tf_a - Tr_a) * std::cos(X[6]) + qb * P.S * P.cbar * P.Cmd * dl;
			servo_ref = gc_d;

		} else if (cfg.tau_motor > 0) {
			T_app += dt * (c.T - T_app) / cfg.tau_motor;
			tau_app += dt * (c.tau - tau_app) / cfg.tau_motor;

		} else {
			T_app = c.T;
			tau_app = c.tau;
		}

		if (fo && i % nctrl == 0) {
			const Ref r = core.reference(t);
			const Dist d = dist(cfg, t);
			const double v[] = {t, X[0], X[1], X[2], X[3], X[4], X[5], X[6], X[7], r.xd, r.vx, r.ax, r.zd, r.th,
					    c.ux, c.uz, c.xi[0], c.xi[1], c.xi[2], c.xi[3], c.th_d, c.th_d_dot, c.hprime,
					    c.T, c.tau, c.Ma, c.st, c.I_th, c.gam_d, c.gam_d_dot, c.gam_d_ddot, c.sg, c.I_ga, c.u_g,
					    c.p[0], c.p[1], c.dp[0], c.dp[1], c.lam, c.zeta[0], c.zeta[1], acc_meas[0], acc_meas[1],
					    d.x, d.z, d.th, d.ga, T_app, tau_app,
					    measured ? g_cmd : NAN, measured ? Tf_a : NAN, measured ? Tr_a : NAN, measured ? dl : NAN
					   };
			const int n = sizeof(v) / sizeof(v[0]);

			for (int k = 0; k < n; k++) { fprintf(fo, k ? ",%.17g" : "%.17g", v[k]); }

			fputc('\n', fo);
		}

		// plant: RK4 with the inputs held over the step
		auto fplant = [&](const Vec & Xk, double tk, Vec & dX, double acc[2]) {
			double pa[4];
			plantAcc(Xk, tk, T_app, tau_app, c.u_g, pa);

			if (measured) {   // tilt joint driven by the position servo; Delta_gamma acts on the joint
				const double wn = cfg.servo_wn, ze = cfg.servo_zeta;
				pa[3] = wn * wn * (servo_ref - Xk[6]) - 2 * ze * wn * Xk[7] + dist(cfg, tk).ga;
			}

			dX = Vec{Xk[1], pa[0], Xk[3], pa[1], Xk[5], pa[2], Xk[7], pa[3], 0.0, 0.0, 0.0, 0.0};

			if (!sampled) {
				dX[8] = c.dIth;
				dX[9] = c.dIga;
				dX[10] = c.dp[0];
				dX[11] = c.dp[1];
			}

			acc[0] = pa[0];
			acc[1] = pa[1];
		};
		Vec k1, k2, k3, k4, Xs;
		double acc[2], dummy[2];
		fplant(X, t, k1, acc);

		for (int k = 0; k < 12; k++) { Xs[k] = X[k] + 0.5 * dt * k1[k]; }

		fplant(Xs, t + 0.5 * dt, k2, dummy);

		for (int k = 0; k < 12; k++) { Xs[k] = X[k] + 0.5 * dt * k2[k]; }

		fplant(Xs, t + 0.5 * dt, k3, dummy);

		for (int k = 0; k < 12; k++) { Xs[k] = X[k] + dt * k3[k]; }

		fplant(Xs, t + dt, k4, dummy);

		for (int k = 0; k < 12; k++) { X[k] = X[k] + dt / 6.0 * (k1[k] + 2 * k2[k] + 2 * k3[k] + k4[k]); }

		acc_meas[0] = acc[0];
		acc_meas[1] = acc[1];
	}

	if (fo) { fclose(fo); }

	fprintf(stderr, "tilt_sim mode=%s dist=%d v18=%d: final x %.6f z %.6f theta %.6f gamma %.6f CL (%.6f, %.6f)\n",
		cfg.mode.c_str(), cfg.dist, v18, X[0], X[2], X[4], X[6], X[10], X[11]);
	return 0;
}
