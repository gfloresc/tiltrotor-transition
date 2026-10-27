// Step-by-step replay of a reference CSV through TiltCore: at every row (1 kHz) the core gets the measurements the
// Python controller got (state of the row; in sampled modes the held, optionally extrapolated, position), the law
// states logged in the row (I_th, I_ga, CL0_hat, CLa_hat) and the previous theta_d as Newton guess; the memory and
// lambda_min evolve inside the core (same record instants). Outputs are written with the REF_COLUMNS so that
// scripts/compare_ref.py checks the algorithm without the closed-loop amplification of round-off by the
// super-twisting terms.
//
//   replay_ref mode=continuous|sampled|measured [v18=1] [nominal=1] in=<reference.csv> out=<replay.csv>

#include "TiltCore.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace tiltrotor;

int main(int argc, char **argv)
{
	std::string mode{"continuous"}, in, out;
	bool v18 = false, dist_on = true;

	for (int k = 1; k < argc; k++) {
		const char *eq = strchr(argv[k], '=');

		if (!eq) { fprintf(stderr, "bad argument %s\n", argv[k]); return 2; }

		const std::string key(argv[k], eq - argv[k]), val(eq + 1);

		if (key == "mode") { mode = val; }

		else if (key == "v18") { v18 = val == "1"; }

		else if (key == "nominal") { dist_on = val != "1"; }

		else if (key == "in") { in = val; }

		else if (key == "out") { out = val; }

		else { fprintf(stderr, "unknown key %s\n", key.c_str()); return 2; }
	}

	const bool sampled = mode != "continuous";
	v18 = v18 && mode == "measured";
	std::ifstream f(in);
	std::string line;

	if (!std::getline(f, line)) { fprintf(stderr, "cannot read %s\n", in.c_str()); return 2; }

	const std::string header = line;
	std::map<std::string, int> col;
	{
		std::stringstream ss(line);
		std::string c;
		int k = 0;

		while (std::getline(ss, c, ',')) { col[c] = k++; }
	}
	std::vector<std::vector<double>> R;

	while (std::getline(f, line)) {
		std::vector<double> v;
		std::stringstream ss(line);
		std::string c;

		while (std::getline(ss, c, ',')) { v.push_back(strtod(c.c_str(), nullptr)); }

		R.push_back(v);
	}

	auto V = [&](size_t k, const char *name) { return R[k][col.at(name)]; };

	Params P;
	TiltCore core;
	core.setParams(P);
	core.reset();
	const double a = 1.0 / P.m, dt = 5e-4;
	double T_hat = P.m * P.g;
	double hold[4] {0, 0, 0, 0}, t_hold = 0.0;
	double v_prev[2] {0.0, 0.0}, acc_f[2] {0.0, 0.0};   // v19: filtered derivative of the held velocity
	bool have_v_prev = false;
	FILE *fo = fopen(out.c_str(), "w");
	fprintf(fo, "%s\n", header.c_str());

	for (size_t k = 0; k < R.size(); k++) {
		const double t = V(k, "t");
		Meas y{t, V(k, "x"), V(k, "vx"), V(k, "z"), V(k, "vz"), V(k, "theta"), V(k, "q"), V(k, "gamma"), V(k, "gamma_dot")};

		if (sampled) {
			if (k % 10 == 0) {   // 100 Hz position samples
				hold[0] = y.x; hold[1] = y.vx; hold[2] = y.z; hold[3] = y.vz;
				t_hold = t;
			}

			y.x = hold[0]; y.vx = hold[1]; y.z = hold[2]; y.vz = hold[3];

			if (v18) {
				y.x = hold[0] + hold[1] * (t - t_hold);
				y.z = hold[2] + hold[3] * (t - t_hold);
			}
		}

		core.I_th = V(k, "I_th");
		core.I_ga = V(k, "I_ga");
		core.p[0] = V(k, "CL0_hat");
		core.p[1] = V(k, "CLa_hat");

		if (k > 0) { core.th_guess = V(k - 1, "theta_d"); }

		core.allocate(y);
		const double T = core.out().T;
		const Aero fa = core.aero(y.vx, y.vz, y.th, 0.25, 4.8);
		const double Dx = dist_on ? 0.25 * std::sin(0.7 * t) + 0.15 : 0.0;
		const double Dz = dist_on ? 0.10 * std::cos(0.5 * t) - 0.05 : 0.0;
		if (v18) {
			const double hc = 2 * dt;
			const double vnow[2] {hold[1], hold[3]};

			if (!have_v_prev) { v_prev[0] = vnow[0]; v_prev[1] = vnow[1]; have_v_prev = true; }

			for (int j = 0; j < 2; j++) {
				acc_f[j] = acc_f[j] + hc / (0.010 + hc) * ((vnow[j] - v_prev[j]) / hc - acc_f[j]);
				v_prev[j] = vnow[j];
			}
		}

		const double ax = v18 ? acc_f[0] : a * T * std::sin(y.ga - y.th) + fa.fx + Dx;
		const double az = v18 ? acc_f[1] : a * T * std::cos(y.ga - y.th) + fa.fz - P.g + Dz;
		core.finish(y, ax, az, v18 ? T_hat : T, k % 10 == 0);
		const Out &c = core.out();

		if (v18) {   // two integration steps of 0.5 ms per control period
			for (int s = 0; s < 2; s++) { T_hat += dt * (c.T - T_hat) / (c.T > T_hat ? 0.0125 : 0.025); }
		}

		std::vector<double> v = R[k];
		auto S = [&](const char *name, double x) { v[col.at(name)] = x; };
		S("u_x", c.ux); S("u_z", c.uz); S("xi1", c.xi[0]); S("xi2", c.xi[1]); S("xi3", c.xi[2]); S("xi4", c.xi[3]);
		S("theta_d", c.th_d); S("theta_d_dot", c.th_d_dot); S("hprime", c.hprime); S("T", c.T); S("tau", c.tau);
		S("Ma_nom", c.Ma); S("sigma_th", c.st); S("gamma_d", c.gam_d); S("gamma_d_dot", c.gam_d_dot);
		S("gamma_d_ddot", c.gam_d_ddot); S("sigma_ga", c.sg); S("u_gamma", c.u_g); S("dCL0_hat", c.dp[0]);
		S("dCLa_hat", c.dp[1]); S("lambda_min", c.lam); S("zeta_x", c.zeta[0]); S("zeta_z", c.zeta[1]);

		for (size_t j = 0; j < v.size(); j++) { fprintf(fo, j ? ",%.17g" : "%.17g", v[j]); }

		fputc('\n', fo);
	}

	fclose(fo);
	fprintf(stderr, "replayed %zu rows (%s%s)\n", R.size(), mode.c_str(), v18 ? ", v18" : "");
	return 0;
}
