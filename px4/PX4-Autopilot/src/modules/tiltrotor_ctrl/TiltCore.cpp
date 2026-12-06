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
 * @file TiltCore.cpp
 *
 * Port of sim_tiltrotor.py (pack v17). Expressions keep the Python evaluation order (left to right, ** -> std::pow)
 * so that the host simulator matches the reference to round-off.
 */

#include "TiltCore.hpp"


// exact comparisons are intended (theta_d == clip(theta_d), as in the reference)
#pragma GCC diagnostic ignored "-Wfloat-equal"

namespace tiltrotor
{

namespace
{

// 7th-order smoothstep s(tau) = -20 tau^7 + 70 tau^6 - 84 tau^5 + 35 tau^4 and its derivatives / integral
// (numpy.polynomial coefficients, lowest degree first)
const double s7[] = {0, 0, 0, 0, 35.0, -84.0, 70.0, -20.0};
const double s7_d[] = {0, 0, 0, 140.0, -420.0, 420.0, -140.0};
const double s7_dd[] = {0, 0, 420.0, -1680.0, 2100.0, -840.0};
const double s7_ddd[] = {0, 840.0, -5040.0, 8400.0, -4200.0};
const double s7_int[] = {0, 0, 0, 0, 0, 7.0, -14.0, 10.0, -2.5};

// numpy.polynomial.polynomial.polyval (Horner from the highest degree)
template<int N>
double polyval(double x, const double (&c)[N])
{
	double c0 = c[N - 1] + x * 0;

	for (int i = 2; i <= N; i++) {
		c0 = c[N - i] + c0 * x;
	}

	return c0;
}

struct Smooth {
	double s, s1, s2, s3, I;
};

Smooth smooth(double t, double ta, double tb)
{
	const double T = tb - ta;

	if (t <= ta) {
		return {0.0, 0.0, 0.0, 0.0, 0.0};
	}

	if (t >= tb) {
		return {1.0, 0.0, 0.0, 0.0, (t - tb) + T * polyval(1.0, s7_int)};
	}

	const double tau = (t - ta) / T;
	return {polyval(tau, s7), polyval(tau, s7_d) / T, polyval(tau, s7_dd) / std::pow(T, 2),
		polyval(tau, s7_ddd) / std::pow(T, 3), T * polyval(tau, s7_int)};
}

// C^3 smoothstep: 0 for x <= 0, 1 for x >= 1
double step7(double x)
{
	if (x <= 0.0) { return 0.0; }

	if (x >= 1.0) { return 1.0; }

	return polyval(x, s7);
}

inline double phi(double s, double k, double kp) { return k * s + kp * std::pow(s, 3); }
inline double dphi(double s, double k, double kp) { return k + 3 * kp * std::pow(s, 2); }
inline double sgn(double s) { return s > 0.0 ? 1.0 : (s < 0.0 ? -1.0 : 0.0); }   // numpy.sign
inline double ceil12(double s) { return std::sqrt(std::fabs(s)) * sgn(s); }
inline double clip(double v, double lo, double hi) { return tiltrotor::min(tiltrotor::max(v, lo), hi); }

// smaller eigenvalue of the symmetric 2x2 [[a, b], [b, c]] as LAPACK dlae2 (numpy.linalg.eigvalsh path)
double eigMin2(double a, double b, double c)
{
	const double sm = a + c;
	const double df = a - c;
	const double adf = std::fabs(df);
	const double tb = b + b;
	const double ab = std::fabs(tb);
	double acmx, acmn, rt;

	if (std::fabs(a) > std::fabs(c)) { acmx = a; acmn = c; }

	else { acmx = c; acmn = a; }

	if (adf > ab) { rt = adf * std::sqrt(1.0 + (ab / adf) * (ab / adf)); }

	else if (adf < ab) { rt = ab * std::sqrt(1.0 + (adf / ab) * (adf / ab)); }

	else { rt = ab * std::sqrt(2.0); }

	double rt1, rt2;

	if (sm < 0.0) {
		rt1 = 0.5 * (sm - rt);
		rt2 = (acmx / rt1) * acmn - (b / rt1) * b;

	} else if (sm > 0.0) {
		rt1 = 0.5 * (sm + rt);
		rt2 = (acmx / rt1) * acmn - (b / rt1) * b;

	} else {
		rt1 = 0.5 * rt;
		rt2 = -0.5 * rt;
	}

	return tiltrotor::min(rt1, rt2);
}

} // namespace

void TiltCore::reset()
{
	_a = 1.0 / _P.m;
	I_th = I_ga = 0.0;
	p[0] = _P.CL0;
	p[1] = _P.CLa;
	th_guess = 0.0;
	lam = 0.0;
	_nmem = 0;
	_nout = 0;
	_o = Out{};
	_ovr.active = false;
}

void TiltCore::setOverride(double t0, double x, double vx, double ax, double z, double vz, double az)
{
	_ovr = Override{true, t0, x, vx, ax, z, vz, az};
}

Ref TiltCore::reference(double t) const
{
	if (_ovr.active) {
		const double d = t - _ovr.t0;
		Ref r{};
		r.xd = _ovr.x + _ovr.vx * d + 0.5 * _ovr.ax * d * d;
		r.vx = _ovr.vx + _ovr.ax * d;
		r.ax = _ovr.ax;
		r.zd = _ovr.z + _ovr.vz * d + 0.5 * _ovr.az * d * d;
		r.vz = _ovr.vz + _ovr.az * d;
		r.az = _ovr.az;
		return r;
	}

	const Smooth f = smooth(t, _P.t1, _P.t2);
	const Smooth b = smooth(t, _P.t3, _P.t4);
	Ref r{};
	r.vx = _P.Vc * (f.s - b.s);
	r.xd = _P.Vc * (f.I - b.I);
	r.ax = _P.Vc * (f.s1 - b.s1);
	r.jx = _P.Vc * (f.s2 - b.s2);
	// back transition: the wing is unloaded by a nose-down pitch profile before the rotors are raised
	const Smooth r1 = smooth(t, _P.t3, _P.t3 + _P.tp_unload);
	const Smooth r2 = smooth(t, _P.t4 - _P.tp_unload, _P.t4);
	r.th = -_P.theta_b * (r1.s - r2.s);
	r.th1 = -_P.theta_b * (r1.s1 - r2.s1);
	r.th2 = -_P.theta_b * (r1.s2 - r2.s2);
	r.zd = _P.zd0;
	r.vz = 0.0;
	r.az = 0.0;
	return r;
}

Aero TiltCore::aero(double vx, double vz, double th, double cl0, double cla) const
{
	const double V2 = vx * vx + vz * vz;

	if (V2 < 1e-9) {
		return {0.0, 0.0, 0.0, 0.0};
	}

	const double vt = std::atan2(vz, vx);
	const double al = th + _P.i_w - vt;
	const double qb = 0.5 * _P.rho * V2;
	const double L = qb * _P.S * (cl0 + cla * al);
	const double D = qb * _P.S * (_P.CD0 + _P.CDa * al * al);
	const double Ma = qb * _P.S * _P.cbar * (_P.Cm0 + _P.Cma * al);
	const double fx = -_a * (D * std::cos(vt) + L * std::sin(vt));
	const double fz = _a * (L * std::cos(vt) - D * std::sin(vt));
	return {fx, fz, Ma, al};
}

double TiltCore::chi(double V2) const
{
	return step7((std::sqrt(V2) - _P.V_chi0) / (_P.V_chi1 - _P.V_chi0));
}

Aero TiltCore::aeroC(double vx, double vz, double th, double cl0, double cla) const
{
	const Aero f = aero(vx, vz, th, cl0, cla);
	const double c = chi(vx * vx + vz * vz);
	return {c * f.fx, c * f.fz, c * f.Ma, f.al};
}

double TiltCore::gammaStar(double t) const
{
	const Ref r = reference(t);
	const Aero f = aero(r.vx, r.vz, r.th, _P.CL0, _P.CLa);
	const double qb = 0.5 * _P.rho * (r.vx * r.vx + r.vz * r.vz);
	// horizontal reserve biases the rotors to the braking side
	const double rx = r.ax - f.fx - _a * qb * _P.S * _P.C_rho;
	const double rz = r.az + _P.g - f.fz;
	return std::atan2(rx, rz) + r.th;     // phi* + theta_ref (phi = gamma - theta)
}

void TiltCore::tiltSchedule(double t, double &g0, double &g1, double &g2) const
{
	if (_ovr.active) {
		g0 = g1 = g2 = 0.0;
		return;
	}

	const double h = _P.sched_h;
	g0 = gammaStar(t);
	const double gp = gammaStar(t + h);
	const double gm = gammaStar(t - h);
	g1 = (gp - gm) / (2 * h);
	g2 = (gp - 2 * g0 + gm) / std::pow(h, 2);
}

void TiltCore::requiredForce(double t, double x, double vx, double z, double vz, double &ux, double &uz,
			     double xi[4]) const
{
	const Ref r = reference(t);
	const double xi1 = x - r.xd;
	const double edx = vx - r.vx;
	const double xi2 = edx + phi(xi1, _P.k1, _P.k1p);
	const double xi3 = z - r.zd;
	const double edz = vz - r.vz;
	const double xi4 = edz + phi(xi3, _P.k3, _P.k3p);
	ux = r.ax - dphi(xi1, _P.k1, _P.k1p) * edx - xi1 - phi(xi2, _P.k2, _P.k2p);
	uz = r.az + _P.g - dphi(xi3, _P.k3, _P.k3p) * edz - xi3 - phi(xi4, _P.k4, _P.k4p);
	xi[0] = xi1;
	xi[1] = xi2;
	xi[2] = xi3;
	xi[3] = xi4;
}

void TiltCore::hfun(double th, double ux, double uz, double vx, double vz, double ga, double p0, double pa,
		    double &h, double &aT) const
{
	const Aero f = _ovr.active ? Aero{0.0, 0.0, 0.0, 0.0} : aeroC(vx - _wx, vz - _wz, th, p0, pa);
	const double rx = ux - f.fx;
	const double rz = uz - f.fz;
	const double ph = ga - th;
	h = rx * std::cos(ph) - rz * std::sin(ph);
	aT = rx * std::sin(ph) + rz * std::cos(ph);
}

double TiltCore::allocateAt(double t, double x, double vx, double z, double vz, double ga, double p0, double pa,
			    double guess, double &T, double &hprime, double &ux, double &uz, double xi[4]) const
{
	requiredForce(t, x, vx, z, vz, ux, uz, xi);
	double th = guess;
	double dh = 0.0;

	for (int it = 0; it < _P.newton_iter; it++) {
		double h0, hp, hm, aT;
		hfun(th, ux, uz, vx, vz, ga, p0, pa, h0, aT);
		hfun(th + _P.newton_h, ux, uz, vx, vz, ga, p0, pa, hp, aT);
		hfun(th - _P.newton_h, ux, uz, vx, vz, ga, p0, pa, hm, aT);
		dh = (hp - hm) / (2 * _P.newton_h);
		const double step = h0 / dh;
		th -= step;

		if (std::fabs(step) < _P.newton_tol) {
			break;
		}
	}

	double h0, aT;
	hfun(th, ux, uz, vx, vz, ga, p0, pa, h0, aT);
	hprime = dh;
	T = aT / _a;
	return th;
}

double TiltCore::lamMin(const Mem *mem, int n) const
{
	// Omega = sum_j Y_j^T Y_j (Python sum order), smallest eigenvalue
	double o00 = 0.0, o01 = 0.0, o11 = 0.0;

	for (int j = 0; j < n; j++) {
		const double (&Y)[2][2] = mem[j].Y;
		o00 = o00 + (Y[0][0] * Y[0][0] + Y[1][0] * Y[1][0]);
		o01 = o01 + (Y[0][0] * Y[0][1] + Y[1][0] * Y[1][1]);
		o11 = o11 + (Y[0][1] * Y[0][1] + Y[1][1] * Y[1][1]);
	}

	return eigMin2(o00, o01, o11);
}

double TiltCore::memWeight(double t, const Mem &M, bool leaving) const
{
	double w = step7((t - M.t_in) / _P.tau_mem);

	if (leaving) { w = w * (1.0 - step7((t - M.t_out) / _P.tau_mem)); }

	return w;
}

void TiltCore::proj(double w[2]) const
{
	// smooth projection onto the box (diagonal Gamma): w is Gamma times the bracket of the adaptive law
	double out[2] {w[0], w[1]};

	for (int j = 0; j < 2; j++) {
		const double e = _P.proj_eps * (_P.pi_hi[j] - _P.pi_lo[j]);
		const double cu = step7((p[j] - (_P.pi_hi[j] - e)) / e);
		const double cl = step7(((_P.pi_lo[j] + e) - p[j]) / e);

		if (cu > 0.0) { out[j] = out[j] - cu * (0.5 * (w[j] + std::sqrt(w[j] * w[j] + _P.proj_mu * _P.proj_mu))); }

		if (cl > 0.0) { out[j] = out[j] + cl * (0.5 * (-w[j] + std::sqrt(w[j] * w[j] + _P.proj_mu * _P.proj_mu))); }
	}

	w[0] = out[0];
	w[1] = out[1];
}

void TiltCore::allocate(const Meas &y)
{
	double T, hprime;
	const double th_d = allocateAt(y.t, y.x, y.vx, y.z, y.vz, y.ga, p[0], p[1], th_guess, T, hprime, _o.ux, _o.uz,
				       _o.xi);
	_o.th_d_raw = th_d;
	_o.hprime = hprime;
	_o.th_d = clip(th_d, -_P.th_max, _P.th_max);
	_o.th_d_sat = !(th_d == _o.th_d);
	_o.T = tiltrotor::min(tiltrotor::max(T, 0.0), _P.Tmax);
}

void TiltCore::finish(const Meas &y, double ax, double az, double Tz, bool record)
{
	const double vx = y.vx, vz = y.vz, th = y.th, ga = y.ga;
	const double vax = vx - _wx, vaz = vz - _wz;        // air-relative velocity of the aerodynamic model
	const double th_d = _o.th_d_raw;
	const double V2 = vax * vax + vaz * vaz;
	double dp[2] {0.0, 0.0};
	_o.zeta[0] = _o.zeta[1] = 0.0;
	_o.p[0] = p[0];
	_o.p[1] = p[1];

	// ---- adaptive law (composite: tracking error + prediction error + concurrent learning)
	if (V2 > 1e-9 && _P.adapt && !_ovr.active) {
		const double vt = std::atan2(vaz, vax);
		const double qb = 0.5 * _P.rho * V2;
		const double ch = chi(V2);
		const double c = _a * qb * _P.S * ch;
		const double lv[2] {-std::sin(vt), std::cos(vt)};
		const double wd[2] {1.0, th_d + _P.i_w - vt};      // regressor at the commanded pitch
		double Yd[2][2];

		for (int i = 0; i < 2; i++) { for (int j = 0; j < 2; j++) { Yd[i][j] = c * (lv[i] * wd[j]); } }

		// Lyapunov (tracking-error) term
		for (int j = 0; j < 2; j++) { dp[j] = Yd[0][j] * _o.xi[1] + Yd[1][j] * _o.xi[3]; }

		const double al = th + _P.i_w - vt;
		const double wa[2] {1.0, al};                      // regressor at the actual pitch
		double Ya[2][2];

		for (int i = 0; i < 2; i++) { for (int j = 0; j < 2; j++) { Ya[i][j] = c * (lv[i] * wa[j]); } }

		const double dv[2] {std::cos(vt), std::sin(vt)};
		const double sD = -_a * qb * _P.S * ch * (_P.CD0 + _P.CDa * std::pow(al, 2));
		const double n[2] {std::sin(ga - th), std::cos(ga - th)};
		const double acc[2] {ax, az + _P.g};
		double ym[2], ep[2];

		for (int i = 0; i < 2; i++) { ym[i] = (acc[i] - (_a * Tz) * n[i]) - sD * dv[i]; }

		for (int i = 0; i < 2; i++) { ep[i] = ym[i] - (Ya[i][0] * p[0] + Ya[i][1] * p[1]); }

		for (int j = 0; j < 2; j++) { dp[j] = dp[j] + _P.kappa * (Ya[0][j] * ep[0] + Ya[1][j] * ep[1]) / 1.0; }

		if (record && qb > _P.qbar_rec) {
			Mem cand;

			for (int i = 0; i < 2; i++) {
				cand.y[i] = ym[i];

				for (int j = 0; j < 2; j++) { cand.Y[i][j] = Ya[i][j]; }
			}

			cand.t_in = y.t;
			cand.t_out = 0.0;

			const int N = tiltrotor::min(_P.nmem, kMemMax);

			if (_nmem < N) {
				bool add = (_nmem == 0);

				if (!add) {
					const Mem &l = _mem[_nmem - 1];
					double d2 = 0.0, n2 = 0.0;

					for (int i = 0; i < 2; i++) {
						for (int j = 0; j < 2; j++) {
							const double d = cand.Y[i][j] - l.Y[i][j];
							d2 += d * d;
							n2 += cand.Y[i][j] * cand.Y[i][j];
						}
					}

					add = std::sqrt(d2) / std::sqrt(n2) > _P.mem_novelty;
				}

				if (add) { _mem[_nmem++] = cand; }

			} else {
				// replace the stored sample whose removal (with the candidate appended) maximizes lambda_min
				double best = lamMin(_mem, _nmem);
				int bj = -1;
				Mem *trial = _trial;   // scratch buffer, a member: 2 KB on the stack exceed the flight controller limit

				for (int j = 0; j < N; j++) {
					// a sample still entering is not replaced, so that the weights of each slot sum to at most 1
					if (y.t - _mem[j].t_in < _P.tau_mem) { continue; }

					int k = 0;

					for (int i = 0; i < N; i++) { if (i != j) { trial[k++] = _mem[i]; } }

					trial[k++] = cand;
					const double lj = lamMin(trial, k);

					if (lj > best) { best = lj; bj = j; }
				}

				if (bj >= 0) {
					// the replaced sample leaves the memory with a smooth weight
					if (_nout == kOutMax) {
						for (int i = 1; i < _nout; i++) { _out[i - 1] = _out[i]; }

						_nout--;
					}

					_out[_nout] = _mem[bj];
					_out[_nout].t_out = y.t;
					_nout++;
					_mem[bj] = cand;
				}
			}

			int k = 0;

			for (int i = 0; i < _nout; i++) { if (y.t - _out[i].t_out < _P.tau_mem) { _out[k++] = _out[i]; } }

			_nout = k;
			// lambda_min of Omega = (1/N) sum w_j Y_j^T Y_j
			double o00 = 0.0, o01 = 0.0, o11 = 0.0;

			for (int i = 0; i < _nmem + _nout; i++) {
				const bool lv_ = i >= _nmem;
				const Mem &M = lv_ ? _out[i - _nmem] : _mem[i];
				const double (&Y)[2][2] = M.Y;
				const double w = memWeight(y.t, M, lv_);
				o00 = o00 + w * (Y[0][0] * Y[0][0] + Y[1][0] * Y[1][0]);
				o01 = o01 + w * (Y[0][0] * Y[0][1] + Y[1][0] * Y[1][1]);
				o11 = o11 + w * (Y[0][1] * Y[0][1] + Y[1][1] * Y[1][1]);
			}

			lam = eigMin2(o00, o01, o11) / _P.nmem;
		}

		if (_nmem > 0 || _nout > 0) {
			double s[2] {0.0, 0.0};

			for (int i = 0; i < _nmem + _nout; i++) {
				const bool lv_ = i >= _nmem;
				const Mem &M = lv_ ? _out[i - _nmem] : _mem[i];
				const double w = memWeight(y.t, M, lv_);
				double r[2];

				for (int q = 0; q < 2; q++) { r[q] = M.y[q] - (M.Y[q][0] * p[0] + M.Y[q][1] * p[1]); }

				for (int j = 0; j < 2; j++) { s[j] = s[j] + w * (M.Y[0][j] * r[0] + M.Y[1][j] * r[1]); }
			}

			const double kc = _P.kappa_c / _P.nmem;

			for (int j = 0; j < 2; j++) { dp[j] = dp[j] + kc * s[j]; }
		}

		for (int j = 0; j < 2; j++) { dp[j] = _P.Gamma[j] * dp[j]; }

		proj(dp);

		_o.zeta[0] = ym[0];
		_o.zeta[1] = ym[1];
	}

	_o.dp[0] = dp[0];
	_o.dp[1] = dp[1];
	_o.lam = lam;

	// ---- derivative of theta_d along the measured motion (directional derivative, measured accelerations)
	const double h = _P.dir_h;
	double T2, hp2, ux2, uz2, xi2[4];
	const double th_d2 = allocateAt(y.t + h, y.x + h * vx, vx + h * ax, y.z + h * vz, vz + h * az, ga + h * y.gad,
					p[0] + h * dp[0], p[1] + h * dp[1], th_d, T2, hp2, ux2, uz2, xi2);
	_o.th_d_dot = (th_d == _o.th_d) ? (th_d2 - th_d) / h : 0.0;

	// ---- pitch loop (theta_d state dependent; ddot(theta_d) absorbed by the integral term)
	_o.Ma = _ovr.active ? 0.0 : aeroC(vax, vaz, th, _P.CL0, _P.CLa).Ma;   // nominal pitching moment
	_o.e_t = th - _o.th_d;
	const double ed_t = y.q - _o.th_d_dot;
	_o.st = ed_t + _P.lam_th * _o.e_t;
	_o.I_th = I_th;
	_o.tau = _P.J * (-_P.lam_th * ed_t - _P.b_th[0] * ceil12(_o.st) - _P.b_th[1] * _o.st - I_th) - _o.Ma;
	_o.dIth = _P.b_th[2] * sgn(_o.st) + _P.b_th[3] * _o.st;

	// ---- tilt loop (exogenous schedule with known derivatives)
	tiltSchedule(y.t, _o.gam_d, _o.gam_d_dot, _o.gam_d_ddot);
	_o.e_g = ga - _o.gam_d;
	const double ed_g = y.gad - _o.gam_d_dot;
	_o.sg = ed_g + _P.lam_ga * _o.e_g;
	_o.I_ga = I_ga;
	_o.u_g = _o.gam_d_ddot - _P.lam_ga * ed_g - _P.b_ga[0] * ceil12(_o.sg) - _P.b_ga[1] * _o.sg - I_ga;
	_o.dIga = _P.b_ga[2] * sgn(_o.sg) + _P.b_ga[3] * _o.sg;

	th_guess = _o.th_d;
}

void TiltCore::integrate(double h)
{
	I_th += h * _o.dIth;
	I_ga += h * _o.dIga;
	p[0] = tiltrotor::min(tiltrotor::max(p[0] + h * _o.dp[0], _P.pi_lo[0]), _P.pi_hi[0]);
	p[1] = tiltrotor::min(tiltrotor::max(p[1] + h * _o.dp[1], _P.pi_lo[1]), _P.pi_hi[1]);
}

TiltCore::Split TiltCore::split(double T, double tau, double qbar, double gamma) const
{
	Split s{};
	s.den = tiltrotor::max(qbar + _P.qbar0 * std::pow(std::cos(gamma), 2), 1e-3);
	const double dT = _P.qbar0 * std::cos(gamma) * tau / (_P.l1 * s.den);     // T_f - T_r
	const double d = qbar > 1e-6 ? tau / (s.den * _P.S * _P.cbar * _P.Cmd) : 0.0;
	s.Tf = tiltrotor::max(0.5 * T + 0.5 * dT, 0.0);
	s.Tr = tiltrotor::max(0.5 * T - 0.5 * dT, 0.0);
	s.delta = tiltrotor::min(tiltrotor::max(d, -_P.delta_max), _P.delta_max);
	return s;
}

} // namespace tiltrotor
