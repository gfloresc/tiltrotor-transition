"""
Closed-loop simulation of the longitudinal tilt-rotor VTOL.
Architecture (v2):
  - translational loop: linear + cubic backstepping -> required specific force u (gravity included)
  - allocation: tilt follows a conversion schedule gamma_d(t) derived from the reference
                (0 in hover, exactly pi/2 in cruise); thrust T and pitch reference theta_d solve
                a T n(gamma - theta_d) + f(v, theta_d) = u   (scalar equation in theta_d, Newton)
  - pitch loop: sliding variable + generalized super-twisting (theta_d state dependent, dot(theta_d) from IMU)
  - tilt loop : sliding variable + generalized super-twisting (gamma_d exogenous, derivatives known)
Thrust direction angle from the inertial vertical: phi = gamma - theta  (theta positive nose up).
Angle of attack alpha = theta + i_w - vartheta, with i_w the wing incidence.
Fixed-step RK4.  Results saved to results.npz
"""
import os
SIMDIR = os.path.dirname(os.path.abspath(__file__)) + "/"
import numpy as np
from numpy.polynomial import polynomial as P

# ---------------- vehicle parameters ----------------
m, g = 2.0, 9.81
a = 1.0 / m
rho, S, cbar = 1.225, 0.30, 0.25
CL0, CLa = 0.20, 4.0          # nominal lift coefficients (used for the schedule and as initial estimate)
CL0_true, CLa_true = 0.25, 4.8  # actual plant (unknown to the controller): 20%-25% larger lift
PI_LO, PI_HI = np.array([0.1, 3.0]), np.array([0.35, 6.0])   # projection box for (C_L0, C_La)
GAMMA_AD = np.array([0.5, 20.0])   # adaptation gains (diagonal)
ADAPT_ON = True
ADAPT_MODE = 'composite'   # 'composite' (tracking error + prediction error + concurrent learning, paper) or 'grad' (tracking-error term only)
KAPPA, KAPPA_C, NMEM = 0.2, 0.2, 15
NORMALIZE, DEADZONE = False, 0.0  # optional regressor normalization and dead zone (m/s^2) for the prediction terms (not used in the paper)
MEM = []                   # recorded (Y_j, y_j, t_in) samples for concurrent learning
OUT = []                   # replaced samples leaving the memory (Y_j, y_j, t_in, t_out)
LAM = 0.0
CD0, CDa = 0.06, 0.60         # C_D = CD0 + CDa*alpha^2
Cm0, Cma, Cmd = 0.02, -0.40, 0.80
J = 0.05
Tmax = 40.0
eps_tilt = np.deg2rad(15.0)   # mechanical tilt range [-eps, pi/2 + eps]
th_max = np.deg2rad(25.0)     # admissible pitch reference

# ---------------- reference ----------------
Vc = 14.0
zd0 = 20.0
t1, t2, t3, t4 = 5.0, 25.0, 40.0, 80.0
Tend = 90.0

# cruise trim with level fuselage (theta_c = 0): the wing incidence i_w is chosen so that
#   qbar S C_L(i_w) = m g   at V_c   ->  gamma* = pi/2 exactly and phi = pi/2 in cruise
i_w = (2 * m * g / (rho * Vc**2 * S) - CL0) / CLa
theta_c = 0.0
theta_b, tp_unload = np.deg2rad(7.0), 15.0   # wing-unloading pitch in the back transition
C_rho = 0.03                                  # braking reserve of the schedule (drag-coefficient units)

# 7th-order smoothstep s(tau) = -20 tau^7 + 70 tau^6 - 84 tau^5 + 35 tau^4  (C^3)
s7 = np.array([0, 0, 0, 0, 35.0, -84.0, 70.0, -20.0])
s7_d = P.polyder(s7); s7_dd = P.polyder(s7, 2); s7_ddd = P.polyder(s7, 3)
s7_int = P.polyint(s7)

def smooth(t, ta, tb):
    T = tb - ta
    if t <= ta:
        return 0.0, 0.0, 0.0, 0.0, 0.0
    if t >= tb:
        return 1.0, 0.0, 0.0, 0.0, (t - tb) + T * P.polyval(1.0, s7_int)
    tau = (t - ta) / T
    return (P.polyval(tau, s7), P.polyval(tau, s7_d) / T, P.polyval(tau, s7_dd) / T**2,
            P.polyval(tau, s7_ddd) / T**3, T * P.polyval(tau, s7_int))

def reference(t):
    """x_d (0..3rd derivative), z_d (0..2nd), nominal pitch theta_ref (0..2nd)."""
    sf, sf1, sf2, sf3, If = smooth(t, t1, t2)
    sb, sb1, sb2, sb3, Ib = smooth(t, t3, t4)
    vx = Vc * (sf - sb); xd = Vc * (If - Ib); ax = Vc * (sf1 - sb1); jx = Vc * (sf2 - sb2)
    # back transition: the wing is unloaded by a nose-down pitch profile before the rotors are raised
    r1 = smooth(t, t3, t3 + tp_unload); r2 = smooth(t, t4 - tp_unload, t4)
    th = -theta_b * (r1[0] - r2[0]); th1 = -theta_b * (r1[1] - r2[1]); th2 = -theta_b * (r1[2] - r2[2])
    return xd, vx, ax, jx, zd0, 0.0, 0.0, th, th1, th2

# ---------------- aerodynamics ----------------
def aero(vx, vz, th, cl0=CL0, cla=CLa):
    V2 = vx * vx + vz * vz
    if V2 < 1e-9:
        return 0.0, 0.0, 0.0, 0.0
    vt = np.arctan2(vz, vx)
    al = th + i_w - vt
    qb = 0.5 * rho * V2
    L = qb * S * (cl0 + cla * al)
    D = qb * S * (CD0 + CDa * al * al)
    Ma = qb * S * cbar * (Cm0 + Cma * al)
    fx = -a * (D * np.cos(vt) + L * np.sin(vt))
    fz = a * (L * np.cos(vt) - D * np.sin(vt))
    return fx, fz, Ma, al

# ---------------- regularizations of the controller ----------------
# The aerodynamic model used by the controller is faded out at low airspeed, where the wing model does not hold:
# chi(V) = 0 for V <= V_CHI0, 1 for V >= V_CHI1, C^3 smoothstep in between (allocation, regressors, nominal moment).
# The projection onto the box Pi is smooth: the correction acts in a boundary layer of width PROJ_EPS (fraction of
# the box width) inside Pi, through psi(s) = (s + sqrt(s^2 + mu^2)) / 2 >= max(0, s).
# Samples enter and leave the memory with the C^3 weight step7((t - t_in) / TAU_MEM) (1 - step7((t - t_out) / TAU_MEM)).
V_CHI0, V_CHI1 = 0.5, 1.0
PROJ_EPS, PROJ_MU = 0.02, 1e-3
TAU_MEM = 0.2

def step7(x):
    """C^3 smoothstep: 0 for x <= 0, 1 for x >= 1."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    return P.polyval(x, s7)

def chi(V2):
    return step7((np.sqrt(V2) - V_CHI0) / (V_CHI1 - V_CHI0))

def aero_c(vx, vz, th, cl0=CL0, cla=CLa):
    """aerodynamic model of the controller: chi(V) times the model (3)"""
    fx, fz, Ma, al = aero(vx, vz, th, cl0, cla)
    c = chi(vx * vx + vz * vz)
    return c * fx, c * fz, c * Ma, al

def proj(p, w):
    """smooth projection onto the box Pi; w = Gamma times the bracket of the adaptive law (Gamma diagonal)"""
    out = np.array([w[0], w[1]])
    for j in range(2):
        e = PROJ_EPS * (PI_HI[j] - PI_LO[j])
        cu = step7((p[j] - (PI_HI[j] - e)) / e)
        cl = step7(((PI_LO[j] + e) - p[j]) / e)
        if cu > 0.0:
            out[j] = out[j] - cu * (0.5 * (w[j] + np.sqrt(w[j] * w[j] + PROJ_MU * PROJ_MU)))
        if cl > 0.0:
            out[j] = out[j] + cl * (0.5 * (-w[j] + np.sqrt(w[j] * w[j] + PROJ_MU * PROJ_MU)))
    return out

def mem_items(t):
    """(Y_j, y_j, w_j(t)) of the samples in the memory and of those leaving it"""
    return [(Yj, yj, mem_weight(t, ti)) for Yj, yj, ti in MEM] + [(Yj, yj, mem_weight(t, ti, to)) for Yj, yj, ti, to in OUT]

def mem_weight(t, t_in, t_out=None):
    w = step7((t - t_in) / TAU_MEM)
    if t_out is not None:
        w = w * (1.0 - step7((t - t_out) / TAU_MEM))
    return w

# ---------------- conversion schedule gamma_d(t) from the reference ----------------
def gamma_star(t):
    xd, vx, ax, jx, zd, vz, az, th, th1, th2 = reference(t)
    fx, fz, _, _ = aero(vx, vz, th)
    qb = 0.5 * rho * (vx * vx + vz * vz)
    rx = ax - fx - a * qb * S * C_rho; rz = az + g - fz   # horizontal reserve biases the rotors to the braking side
    return np.arctan2(rx, rz) + th          # phi* + theta_ref  (phi = gamma - theta)

def tilt_schedule(t, h=1e-3):
    g0 = gamma_star(t)
    gp = gamma_star(t + h); gm = gamma_star(t - h)
    return g0, (gp - gm) / (2 * h), (gp - 2 * g0 + gm) / h**2

# ---------------- disturbances (unknown to the controller) ----------------
DIST_ON = True
def dist(t):
    if not DIST_ON:
        return 0.0, 0.0, 0.0, 0.0
    Dx = 0.25 * np.sin(0.7 * t) + 0.15
    Dz = 0.10 * np.cos(0.5 * t) - 0.05
    Dth = 0.5 * np.sin(2.0 * t)
    Dga = 0.3 * np.sin(1.5 * t) + 0.2
    return Dx, Dz, Dth, Dga

# ---------------- controller gains ----------------
k = dict(k1=1.0, k1p=0.05, k2=2.0, k2p=0.05, k3=1.0, k3p=0.05, k4=2.0, k4p=0.10)
lam_th, b_th = 3.0, (4.0, 3.0, 5.0, 2.0)
lam_ga, b_ga = 3.0, (2.0, 1.5, 1.0, 0.5)

def phi(s, kk, kp): return kk * s + kp * s**3
def dphi(s, kk, kp): return kk + 3 * kp * s**2
def ceil12(s): return np.sqrt(abs(s)) * np.sign(s)

def required_force(xs, t):
    x, vx, z, vz = xs[0], xs[1], xs[2], xs[3]
    xd, vxd, axd, _, zd, vzd, azd, _, _, _ = reference(t)
    xi1 = x - xd; edx = vx - vxd; xi2 = edx + phi(xi1, k['k1'], k['k1p'])
    xi3 = z - zd; edz = vz - vzd; xi4 = edz + phi(xi3, k['k3'], k['k3p'])
    ux = axd - dphi(xi1, k['k1'], k['k1p']) * edx - xi1 - phi(xi2, k['k2'], k['k2p'])
    uz = azd + g - dphi(xi3, k['k3'], k['k3p']) * edz - xi3 - phi(xi4, k['k4'], k['k4p'])
    return ux, uz, (xi1, xi2, xi3, xi4)

def hfun(th, ux, uz, vx, vz, ga, p0=CL0, pa=CLa):
    fx, fz, _, _ = aero_c(vx, vz, th, p0, pa)
    rx, rz = ux - fx, uz - fz
    ph = ga - th
    return rx * np.cos(ph) - rz * np.sin(ph), rx * np.sin(ph) + rz * np.cos(ph)   # h, a*T

def allocate(xs, t, th_guess):
    """returns theta_d, T, u, xi  solving  a T n(gamma - theta_d) + f(v, theta_d) = u."""
    vx, vz, ga, p0, pa = xs[1], xs[3], xs[6], xs[7], xs[8]
    ux, uz, xi = required_force(xs, t)
    th = th_guess
    for _ in range(30):
        h0, _ = hfun(th, ux, uz, vx, vz, ga, p0, pa)
        dh = (hfun(th + 1e-7, ux, uz, vx, vz, ga, p0, pa)[0] - hfun(th - 1e-7, ux, uz, vx, vz, ga, p0, pa)[0]) / 2e-7
        step = h0 / dh
        th -= step
        if abs(step) < 1e-13:
            break
    _, aT = hfun(th, ux, uz, vx, vz, ga, p0, pa)
    return th, aT / a, (ux, uz), xi

def controller(X, t, acc_meas, th_guess, record=False):
    """X = [x,vx,z,vz,th,thd,ga,gad, Ith, Iga, p0, pa]; p = (C_L0, C_La) estimates."""
    x, vx, z, vz, th, thd, ga, gad_, Ith, Iga, p0, pa = X
    xs = np.array([x, vx, z, vz, th, thd, ga, p0, pa])
    th_d, T, u, xi = allocate(xs, t, th_guess)
    th_d_sat = np.clip(th_d, -th_max, th_max)
    T = min(max(T, 0.0), Tmax)
    # IMU measurement of the current linear acceleration (specific force + gravity); the true
    # disturbance enters here only because the accelerometer measures it, not because it is known
    fx_, fz_, _, _ = aero(vx, vz, th, CL0_true, CLa_true); Dx_, Dz_, _, _ = dist(t)
    acc_meas = (a * T * np.sin(ga - th) + fx_ + Dx_, a * T * np.cos(ga - th) + fz_ - g + Dz_)
    # ---- adaptive law
    global LAM
    V2 = vx * vx + vz * vz
    p = np.array([p0, pa])
    if V2 > 1e-9 and ADAPT_ON:
        vt = np.arctan2(vz, vx); qb = 0.5 * rho * V2; ch = chi(V2)
        lvec = np.array([-np.sin(vt), np.cos(vt)])
        Yd = a * qb * S * ch * np.outer(lvec, np.array([1.0, th_d + i_w - vt]))   # regressor at the commanded pitch
        dp = Yd.T @ np.array([xi[1], xi[3]])                                   # Lyapunov (tracking-error) term
        if ADAPT_MODE == 'composite':
            Ya = a * qb * S * ch * np.outer(lvec, np.array([1.0, th + i_w - vt]))  # regressor at the actual pitch
            dvec = np.array([np.cos(vt), np.sin(vt)])
            fD = -a * qb * S * ch * (CD0 + CDa * (th + i_w - vt) ** 2) * dvec
            y_meas = np.array([acc_meas[0], acc_meas[1] + g]) - a * T * np.array([np.sin(ga - th), np.cos(ga - th)]) - fD
            e_p = y_meas - Ya @ p                                              # = Ya * (pi - p) + Delta
            nY = 1.0 + np.sum(Ya ** 2) if NORMALIZE else 1.0
            active = np.linalg.norm(e_p) > DEADZONE
            if active:
                dp = dp + KAPPA * (Ya.T @ e_p) / nY
            if record and qb > 5.0:
                cand = (Ya / np.sqrt(nY), y_meas / np.sqrt(nY), t)
                def lam_min(mem):
                    Om = sum(Yj.T @ Yj for Yj, *_ in mem) if mem else np.zeros((2, 2))
                    return np.linalg.eigvalsh(Om)[0]
                if len(MEM) < NMEM:
                    if not MEM or np.linalg.norm(cand[0] - MEM[-1][0]) / np.linalg.norm(cand[0]) > 0.05:
                        MEM.append(cand)
                else:
                    cur = lam_min(MEM); best, bj = cur, -1
                    for j in range(NMEM):
                        if t - MEM[j][2] < TAU_MEM:   # a sample still entering is not replaced: weights per slot sum to 1
                            continue
                        trial = MEM[:j] + MEM[j + 1:] + [cand]
                        lj = lam_min(trial)
                        if lj > best: best, bj = lj, j
                    if bj >= 0:
                        OUT.append(MEM[bj] + (t,))      # leaves the memory with a smooth weight
                        MEM[bj] = cand
                OUT[:] = [o for o in OUT if t - o[3] < TAU_MEM]
                Om = np.zeros((2, 2))
                for Yj, yj, w in mem_items(t):
                    Om = Om + w * (Yj.T @ Yj)
                LAM = np.linalg.eigvalsh(Om)[0] / NMEM   # lambda_min of Omega = (1/N) sum w_j Y_j^T Y_j
            if MEM or OUT:
                sm = np.zeros(2)
                for Yj, yj, w in mem_items(t):
                    sm = sm + w * (Yj.T @ (yj - Yj @ p))
                dp = dp + (KAPPA_C / NMEM) * sm
        dp = proj(p, GAMMA_AD * dp)
    else:
        dp = np.zeros(2)
    # derivative of theta_d along the measured motion (directional derivative, IMU accelerations)
    h = 1e-5
    xs2 = np.array([x + h * vx, vx + h * acc_meas[0], z + h * vz, vz + h * acc_meas[1], 0, 0, ga + h * gad_,
                    p0 + h * dp[0], pa + h * dp[1]])
    th_d2 = allocate(xs2, t + h, th_d)[0]
    th_d_dot = (th_d2 - th_d) / h if th_d == th_d_sat else 0.0
    # pitch loop (theta_d state dependent; ddot(theta_d) absorbed by the integral term)
    _, _, Ma, _ = aero_c(vx, vz, th)        # nominal pitching moment (mismatch goes into the STA)
    e_t = th - th_d_sat; ed_t = thd - th_d_dot; st = ed_t + lam_th * e_t
    tau = J * (-lam_th * ed_t - b_th[0] * ceil12(st) - b_th[1] * st - Ith) - Ma
    dIth = b_th[2] * np.sign(st) + b_th[3] * st
    # tilt loop (exogenous schedule with known derivatives)
    gam_d, gam_d_dot, gam_d_ddot = tilt_schedule(t)
    e_g = ga - gam_d; ed_g = gad_ - gam_d_dot; sg = ed_g + lam_ga * e_g
    u_g = gam_d_ddot - lam_ga * ed_g - b_ga[0] * ceil12(sg) - b_ga[1] * sg - Iga
    dIga = b_ga[2] * np.sign(sg) + b_ga[3] * sg
    return dict(T=T, tau=tau, u_g=u_g, dIth=dIth, dIga=dIga, th_d=th_d_sat, th_d_dot=th_d_dot,
                gam_d=gam_d, ux=u[0], uz=u[1], sg=sg, st=st, e_g=e_g, e_t=e_t, xi=xi, dp=dp, p=np.array([p0, pa]), lam=LAM)

def plant_acc(X, t, T, tau, u_g):
    x, vx, z, vz, th, thd, ga, gad_ = X[:8]
    fx, fz, Ma, _ = aero(vx, vz, th, CL0_true, CLa_true)
    Dx, Dz, Dth, Dga = dist(t)
    ph = ga - th
    ax = a * T * np.sin(ph) + fx + Dx
    az = a * T * np.cos(ph) + fz - g + Dz
    thdd = (tau + Ma) / J + Dth
    gadd = u_g + Dga
    return ax, az, thdd, gadd

def f(X, t, acc_meas, th_guess, record=False):
    c = controller(X, t, acc_meas, th_guess, record)
    ax, az, thdd, gadd = plant_acc(X, t, c['T'], c['tau'], c['u_g'])
    dX = np.array([X[1], ax, X[3], az, X[5], thdd, X[7], gadd, c['dIth'], c['dIga'], c['dp'][0], c['dp'][1]])
    return dX, c, (ax, az)

def run(dt=5e-4, outfile=SIMDIR + 'results.npz'):
    global MEM, OUT, LAM
    MEM = []; OUT = []; LAM = 0.0
    N = int(Tend / dt)
    X = np.array([-1.0, 0.0, zd0 - 0.8, 0.0, 0.10, 0.0, 0.0, 0.0, 0.0, 0.0, CL0, CLa])
    acc_meas = (0.0, 0.0)
    th_guess = 0.0
    nsave = 10
    keys = ['T', 'tau', 'u_g', 'th_d', 'gam_d', 'sg', 'st', 'e_g', 'e_t', 'xi', 'ux', 'uz', 'p', 'lam']
    log = {kk: [] for kk in ['t', 'X', 'ref'] + keys}
    for i in range(N):
        t = i * dt
        k1_, c, acc = f(X, t, acc_meas, th_guess, record=(i % 20 == 0))
        th_guess = c['th_d']
        if i % nsave == 0:
            log['t'].append(t); log['X'].append(X.copy()); log['ref'].append(reference(t))
            for kk in keys:
                log[kk].append(c[kk])
        k2_, _, _ = f(X + 0.5 * dt * k1_, t + 0.5 * dt, acc_meas, th_guess)
        k3_, _, _ = f(X + 0.5 * dt * k2_, t + 0.5 * dt, acc_meas, th_guess)
        k4_, _, _ = f(X + dt * k3_, t + dt, acc_meas, th_guess)
        X = X + dt / 6.0 * (k1_ + 2 * k2_ + 2 * k3_ + k4_)
        acc_meas = acc
    out = {kk: np.array(v) for kk, v in log.items()}
    np.savez(outfile, **out)
    return out

if __name__ == '__main__':
    import time, sys
    if '--composite' in sys.argv:
        ADAPT_MODE = 'composite'
        for arg in sys.argv:
            if arg.startswith('--kc='): KAPPA_C = float(arg[5:])
            if arg.startswith('--k='): KAPPA = float(arg[4:])
            if arg.startswith('--tag='): TAG = arg[6:]
            if arg.startswith('--raw'): NORMALIZE = False
            if arg.startswith('--dz='): DEADZONE = float(arg[5:])
        TAG = globals().get('TAG', '')
        if '--nominal' in sys.argv:
            DIST_ON = False
            run(outfile=SIMDIR + 'results_comp_nominal%s.npz' % TAG); print('composite nominal done'); sys.exit()
        run(outfile=SIMDIR + 'results_comp%s.npz' % TAG); print('composite done'); sys.exit()
    if '--grad' in sys.argv:
        ADAPT_MODE = 'grad'
        if '--nominal' in sys.argv:
            DIST_ON = False
            run(outfile=SIMDIR + 'results_grad_nominal.npz'); print('gradient nominal done'); sys.exit()
        run(outfile=SIMDIR + 'results_grad.npz'); print('gradient done'); sys.exit()
    if '--nominal' in sys.argv:
        DIST_ON = False
        run(outfile=SIMDIR + 'results_nominal.npz'); print('nominal done'); sys.exit()
    if '--noadapt' in sys.argv:
        ADAPT_ON = False
        run(outfile=SIMDIR + 'results_noadapt.npz'); print('no-adaptation done'); sys.exit()
    t0 = time.time()
    print('i_w [deg] = %.2f, theta_c = %.1f' % (np.rad2deg(i_w), theta_c))
    tt = np.linspace(0, Tend, 801)
    gs = np.array([gamma_star(s) for s in tt])
    print('schedule gamma*: min %.2f deg, max %.2f deg, cruise value %.6f rad (pi/2=%.6f)' % (
        np.rad2deg(gs.min()), np.rad2deg(gs.max()), gamma_star(32.0), np.pi / 2))
    out = run()
    print('done in %.1f s' % (time.time() - t0))
    X = out['X']; ref = out['ref']; t = out['t']
    ex = X[:, 0] - ref[:, 0]; ez = X[:, 2] - ref[:, 4]
    print('max |e_x| after 10 s: %.4f  max |e_z|: %.4f' % (np.max(np.abs(ex[t > 10])), np.max(np.abs(ez[t > 10]))))
    print('final errors: ex=%.4f ez=%.4f e_th=%.5f e_g=%.5f' % (ex[-1], ez[-1], out['e_t'][-1], out['e_g'][-1]))
    print('gamma range [deg]: %.1f .. %.1f ; theta range [deg]: %.1f .. %.1f ; theta_d range: %.1f .. %.1f' % (
        np.rad2deg(X[:, 6].min()), np.rad2deg(X[:, 6].max()), np.rad2deg(X[:, 4].min()), np.rad2deg(X[:, 4].max()),
        np.rad2deg(out['th_d'].min()), np.rad2deg(out['th_d'].max())))
    print('T range [N]: %.2f .. %.2f' % (out['T'].min(), out['T'].max()))
    for w in [(0, 2), (2, 5), (5, 25), (25, 40), (40, 70), (70, 80)]:
        mm = (t >= w[0]) & (t < w[1])
        print('window', w, ' max|sg|=%.5f  max|st|=%.5f  gamma motion [deg]=%.3f  max|e_t|=%.5f' % (
            np.abs(out['sg'][mm]).max(), np.abs(out['st'][mm]).max(),
            np.rad2deg(X[mm, 6].max() - X[mm, 6].min()), np.abs(out['e_t'][mm]).max()))
    for s in [4, 15, 24, 30, 39, 50, 60, 75]:
        i = np.searchsorted(t, s)
        print('t=%4.1f vx=%6.2f T=%6.2f gamma=%6.2f gamma_d=%6.2f th=%6.2f th_d=%6.2f ex=%7.4f ez=%7.4f' % (
            s, X[i, 1], out['T'][i], np.rad2deg(X[i, 6]), np.rad2deg(out['gam_d'][i]), np.rad2deg(X[i, 4]),
            np.rad2deg(out['th_d'][i]), ex[i], ez[i]))
