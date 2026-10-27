// Replay of the profile segment of a tiltrotor_ctrl ULog through the host TiltCore (SPEC 3.2): every logged step
// (scripts/ulog_to_ref.py table) gives the measurements the module used (paper frame, float32 in the log), the law
// states it had (I_th, I_ga, CL0_hat, CLa_hat), T_hat and the previous theta_d as Newton guess; the adaptation
// memory evolves inside the core with the record rule of the module (every >= 9.5 ms of timestamp_sample). The module
// sets the phase of the records at takeoff, so the first record of the profile is at row rec0 (0..10, not logged:
// the one with the smallest difference). The wind estimate is applied with the tail-wind limit of the module. The
// outputs are written with the same columns for scripts/compare_ref.py.
//
//   replay_ulog in=<results/sitl/run.csv> out=<replay.csv> [g=9.80665] [t_hat=1] [rec0=0]

#include "TiltCore.hpp"

#include <algorithm>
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
	std::string in, out;
	double g = 9.80665;
	bool t_hat = true;
	int rec0 = 0;

	for (int k = 1; k < argc; k++) {
		const char *eq = strchr(argv[k], '=');

		if (!eq) { fprintf(stderr, "bad argument %s\n", argv[k]); return 2; }

		const std::string key(argv[k], eq - argv[k]), val(eq + 1);

		if (key == "in") { in = val; }

		else if (key == "out") { out = val; }

		else if (key == "g") { g = atof(val.c_str()); }

		else if (key == "t_hat") { t_hat = val == "1"; }

		else if (key == "rec0") { rec0 = atoi(val.c_str()); }

		else { fprintf(stderr, "unknown key %s\n", key.c_str()); return 2; }
	}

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
	P.g = g;
	TiltCore core;
	core.setParams(P);
	core.reset();
	double last_record = -1.0;
	int mem_mismatch = 0;
	FILE *fo = fopen(out.c_str(), "w");
	fprintf(fo, "%s\n", header.c_str());

	for (size_t k = 0; k < R.size(); k++) {
		// paper time in double as the module computes it, from the integer microseconds of timestamp_sample (the t
		// column is float32: its rounding moves the instants of the memory replacement rule t - t_in >= tau_mem)
		const double t = std::round((V(k, "ts") - V(0, "ts")) * 1e6 + std::round(V(0, "t") * 1e6)) * 1e-6;
		const Meas y{t, V(k, "x"), V(k, "vx"), V(k, "z"), V(k, "vz"), V(k, "theta"), V(k, "q"), V(k, "gamma"),
			     V(k, "gamma_dot")};
		core.I_th = V(k, "I_th");
		core.I_ga = V(k, "I_ga");
		core.p[0] = V(k, "CL0_hat");
		core.p[1] = V(k, "CLa_hat");

		if (k > 0) { core.th_guess = V(k - 1, "theta_d"); }

		// wind estimate of the module with its tail-wind limit (tables without wind_hat: w = 0)
		double w = 0.0;

		if (col.count("wind_hat") && V(k, "wind_est") == 1.0) {
			const double wh = V(k, "wind_hat");
			w = wh > 0.0 ? std::max(0.0, std::min(wh, y.vx - V(k, "wind_vmin"))) : wh;
		}

		core.setWind(w, 0.0);

		const double ts = V(k, "ts");
		const bool record = (int)k >= rec0 && (last_record < 0.0 || ts - last_record > 0.01 - 5e-4);

		if (record) { last_record = ts; }

		core.allocate(y);
		// trc_debug logs T_hat after its update in the step: the step used the value of the previous row
		const double Tz = t_hat ? V(k > 0 ? k - 1 : 0, "thrust_hat") : core.out().T;
		core.finish(y, V(k, "ax_meas"), V(k, "az_meas"), Tz, record);
		const Out &c = core.out();
		mem_mismatch += core.memSize() != (int)V(k, "mem_size");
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
	fprintf(stderr, "replayed %zu steps, memory size mismatches %d\n", R.size(), mem_mismatch);
	return 0;
}
