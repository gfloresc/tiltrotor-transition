#!/usr/bin/env python3
"""Wind-tunnel checks of the Gazebo vehicle without PX4 (SPEC Section 3.3): aerodynamic wrench of TiltrotorAeroSystem
against eqs. (2)-(3) of the paper, and the rotor forces of the stock MulticopterMotorModel with airspeed (thrust and
rotor drag, physics beyond the paper model that enters as Delta).

    python3 scripts/make_model.py                       # also writes the carriage variant tiltrotor_t1_tunnel
    python3 scripts/tunnel_test.py run [--out results/tunnel/tunnel_raw.npz]
    python3 scripts/tunnel_test.py fit [results/tunnel/tunnel_raw.npz] [--plot results/tunnel/tunnel.pdf]
    python3 scripts/tunnel_test.py along spec/tiltrotor_pack/sim_python/reference_measured_nominal.csv.gz
        (rotor drag of the gz motor model evaluated along a reference run, as an acceleration Delta)

The world tiltrotor_tunnel holds the vehicle on a carriage (tunnel_joint, world x, commanded speed V) through a pitch
joint (commanded fuselage pitch theta) with a force-torque sensor: F_ft = wrench of the carriage on base_link (FLU,
base_link frame). At constant V and theta the forces on everything attached to base_link balance:
    A + R = -F_ft - G,   A aerodynamics (plugin), R rotor forces, G gravity (m_ft from the rest reading).
Commands are published on the gz topics directly (rotor speeds, tilt and elevator positions); every signal is
recorded with the gz simulation time. The air-relative velocity is (V, 0, 0) in the world: vartheta = 0,
alpha = theta + i_w.
"""
import os
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4 = os.path.join(ROOT, 'PX4-Autopilot')
WORLD, MODEL = 'tiltrotor_tunnel', 'tiltrotor_t1_tunnel_0'
G0 = 9.80665
# paper model, plant coefficients (Table I) and the support values of the rotors (scripts/make_model.py)
P = dict(rho=1.225, S=0.30, cbar=0.25, CL0=0.25, CLa=4.8, CD0=0.06, CDa=0.60, Cm0=0.02, Cma=-0.40, Cmd=0.80,
         k_T=1e-5, c_drag=8.06428e-5, k_M=0.02)
SETTLE, AVG = 1.0, 1.0          # s of sim time per point: settle, then average

# test points: (label, V [m/s], theta [deg], tilt [deg], rotor speed [rad/s], elevator [deg])
POINTS = []
POINTS.append(('rest', 0.0, 0.0, 0.0, 0.0, 0.0))
for th in (-4.0, 0.0, 4.0, 8.0):
    for V in (6.0, 10.0, 14.0):
        POINTS.append(('aero', V, th, 0.0, 0.0, 0.0))
for de in (-10.0, 10.0):
    POINTS.append(('elevator', 14.0, 0.0, 0.0, 0.0, de))
for V in (0.0, 6.0, 10.0, 14.0):            # rotors vertical, hover speed: flow perpendicular to the rotor axis
    POINTS.append(('rotor_g0', V, 0.0, 0.0, 700.0, 0.0))
for V in (0.0, 6.0, 10.0, 14.0):            # rotors horizontal (cruise), cruise-like speed: axial flow
    POINTS.append(('rotor_g90', V, 0.0, 90.0, 400.0, 0.0))
for V in (0.0, 6.0, 10.0):                  # mid transition
    POINTS.append(('rotor_g45', V, 0.0, 45.0, 600.0, 0.0))
POINTS.append(('end', 0.0, 0.0, 0.0, 0.0, 0.0))


class Rig:
    def __init__(self):
        from gz.msgs10.actuators_pb2 import Actuators
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.double_v_pb2 import Double_V
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.wrench_pb2 import Wrench
        from gz.transport13 import Node
        self.Double, self.Actuators = Double, Actuators
        self.lock = threading.Lock()
        self.t = 0.0
        self.ft, self.aero, self.js = [], [], []
        self.node = Node()
        self.node.subscribe(Wrench, '/tunnel/ft', self.on_ft)
        self.node.subscribe(Double_V, f'/model/{MODEL}/tiltrotor_aero', self.on_aero)
        self.node.subscribe(Model, f'/world/{WORLD}/model/{MODEL}/joint_state', self.on_js)
        self.pub_v = self.node.advertise('/tunnel/vel', Double)
        self.pub_th = self.node.advertise('/tunnel/pitch', Double)
        self.pub_servo = [self.node.advertise(f'/model/{MODEL}/servo_{k}', Double) for k in range(7)]
        self.pub_motor = self.node.advertise(f'/{MODEL}/command/motor_speed', Actuators)

    def on_ft(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
        with self.lock:
            self.t = t
            self.ft.append([t, m.force.x, m.force.y, m.force.z, m.torque.x, m.torque.y, m.torque.z])

    def on_aero(self, m):
        with self.lock:
            self.aero.append(list(m.data))

    def on_js(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
        q = {j.name: (j.axis1.position, j.axis1.velocity) for j in m.joint}
        with self.lock:
            self.js.append([t] + [q.get(f'motor_{k}_joint', (np.nan, 0))[0] for k in range(4)]
                           + [20.0 * q.get(f'rotor_{k}_joint', (0, np.nan))[1] for k in range(4)]
                           + [q.get('elevator_joint', (np.nan, 0))[0]])

    def now(self):
        with self.lock:
            return self.t

    def wait(self, dt):
        t1 = self.now() + dt
        while self.now() < t1:
            time.sleep(0.005)

    def command(self, V, th_deg, tilt_deg, w, de_deg):
        d = self.Double
        msg = d(); msg.data = V; self.pub_v.publish(msg)
        msg = d(); msg.data = -np.deg2rad(th_deg); self.pub_th.publish(msg)   # pitch joint about +y FLU: nose down
        for k in (3, 4, 5, 6):
            msg = d(); msg.data = np.deg2rad(tilt_deg); self.pub_servo[k].publish(msg)
        msg = d(); msg.data = np.deg2rad(de_deg); self.pub_servo[2].publish(msg)
        a = self.Actuators()
        a.velocity.extend([w] * 4)
        self.pub_motor.publish(a)


def start_gz():
    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = ':'.join([os.path.join(PX4, 'Tools/simulation/gz/models'),
                                            os.path.join(PX4, 'Tools/simulation/gz/worlds')])
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.path.join(PX4, 'build/px4_sitl_default/src/modules/simulation/gz_plugins')
    env.pop('GZ_SIM_SERVER_CONFIG_PATH', None)
    log = open(os.path.join(ROOT, 'logs', 'tunnel_gz.log'), 'w')
    return subprocess.Popen(['gz', 'sim', '-s', '-r', os.path.join(PX4, 'Tools/simulation/gz/worlds/tiltrotor_tunnel.sdf')],
                            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def run(out):
    os.makedirs(os.path.join(ROOT, 'logs'), exist_ok=True)
    gz = start_gz()
    try:
        rig = Rig()
        t0 = time.time()
        while rig.now() < 2.0:
            if time.time() - t0 > 60:
                sys.exit('no force-torque data from gz (see logs/tunnel_gz.log)')
            time.sleep(0.1)
        windows = []
        for p in POINTS:
            label, V, th, tilt, w, de = p
            for _ in range(3):            # topics are not latched: repeat the command
                rig.command(V, th, tilt, w, de)
                time.sleep(0.02)
            settle = SETTLE + (1.0 if label.startswith('rotor') and V == 0.0 else 0.0)
            rig.wait(settle)
            ta = rig.now()
            rig.wait(AVG)
            windows.append([ta, rig.now(), V, th, tilt, w, de])
            print(f'{label:10s} V {V:4.1f} theta {th:5.1f} tilt {tilt:4.0f} w {w:5.0f} delta_e {de:5.1f} done', flush=True)
        with rig.lock:
            np.savez(out, ft=np.array(rig.ft), aero=np.array(rig.aero), js=np.array(rig.js),
                     windows=np.array(windows), labels=np.array([p[0] for p in POINTS]))
        print('written', out)
    finally:
        os.killpg(gz.pid, 2)
        try:
            gz.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(gz.pid, 9)


# ------------------------------------------------------------------------------------------------- analysis
def i_w():
    m, g, rho, Vc, S = 2.0, 9.81, 1.225, 14.0, 0.30
    return (2 * m * g / (rho * Vc ** 2 * S) - 0.20) / 4.0


def paper_aero(V, th, de):
    """Eqs. (2)-(3) (+ elevator term of eq. (5)) in the body FLU frame for the air velocity (V, 0, 0) in the world:
    returns force (x, z) body and pitching moment (nose up positive)."""
    al = th + i_w()
    q = 0.5 * P['rho'] * V * V
    L = q * P['S'] * (P['CL0'] + P['CLa'] * al)
    D = q * P['S'] * (P['CD0'] + P['CDa'] * al * al)
    M = q * P['S'] * P['cbar'] * (P['Cm0'] + P['Cma'] * al + P['Cmd'] * de)
    Fw = np.array([-D, L])                                    # world (x, z): drag along -x, lift up
    c, s = np.cos(th), np.sin(th)
    return np.array([c * Fw[0] + s * Fw[1], -s * Fw[0] + c * Fw[1]]), M


def fit(path, plot=''):
    import json
    d = np.load(path)
    ft, ae, js, W, labels = d['ft'], d['aero'], d['js'], d['windows'], d['labels']
    rest = (ft[:, 0] >= W[0, 0]) & (ft[:, 0] <= W[0, 1])
    F0 = ft[rest, 1:4].mean(0)
    T0 = ft[rest, 4:7].mean(0)
    m_ft = F0[2] / G0
    print(f'rest: F_ft = ({F0[0]:.4f}, {F0[1]:.4f}, {F0[2]:.4f}) N -> mass {m_ft:.4f} kg; torque y {T0[1]:.5f} N m')
    rows = []
    for (ta, tb, V, thd, tilt, w, ded), lab in zip(W, labels):
        th, de = np.deg2rad(thd), np.deg2rad(ded)
        sel = (ft[:, 0] >= ta) & (ft[:, 0] <= tb)
        F = ft[sel, 1:4].mean(0)
        Tq = ft[sel, 4:7].mean(0)
        G = m_ft * G0 * np.array([-np.sin(th), 0.0, -np.cos(th)])     # gravity in the nose-up pitched body frame (FLU)
        AR = -F - G                                                     # aerodynamics + rotors, body FLU
        sa = (ae[:, 0] >= ta) & (ae[:, 0] <= tb)
        A_w = ae[sa, 1:4].mean(0) if sa.any() else np.zeros(3)         # plugin force, world ENU
        c, s = np.cos(th), np.sin(th)
        A_pl = np.array([c * A_w[0] + s * A_w[2], A_w[1], -s * A_w[0] + c * A_w[2]])
        M_pl = -ae[sa, 5].mean() if sa.any() else 0.0                   # plugin moment about y FLU -> nose up
        V_pl = ae[sa, 9].mean() if sa.any() else 0.0
        al_pl = ae[sa, 7].mean() if sa.any() else 0.0
        A_eq, M_eq = paper_aero(V, th, de)
        sj = (js[:, 0] >= ta) & (js[:, 0] <= tb)
        wr = np.abs(js[sj, 5:9]).mean(0)
        R = AR - A_pl                                                   # rotor forces measured, body FLU
        M_meas = Tq[1] - T0[1]           # nose-up moment: M_aero_y(FLU) = -T_ft_y and nose up is -y FLU
        r = dict(label=str(lab), V=V, theta_deg=thd, tilt_deg=tilt, w_cmd=w, delta_e_deg=ded, V_plugin=V_pl,
                 alpha_plugin_deg=np.rad2deg(al_pl), alpha_eq_deg=np.rad2deg(th + i_w()),
                 A_meas=AR.tolist(), A_plugin=A_pl.tolist(), A_eq=[A_eq[0], 0.0, A_eq[1]], M_meas=M_meas, M_plugin=M_pl,
                 M_eq=M_eq, R=R.tolist(), w_meas=wr.tolist())
        if str(lab).startswith('rotor'):
            gr = np.deg2rad(tilt)
            ax_ = np.array([np.sin(gr), 0.0, np.cos(gr)])               # rotor axis, body FLU
            vp = V * (np.array([1.0, 0.0, 0.0]) - np.sin(gr) * ax_)      # air velocity perpendicular to the axis
            T_nom = 4 * P['k_T'] * wr.mean() ** 2
            r['thrust_along_axis'] = float(R @ ax_)
            r['thrust_nominal'] = T_nom
            r['drag_perp_meas'] = (R - (R @ ax_) * ax_).tolist()
            r['drag_perp_model'] = (-4 * wr.mean() * P['c_drag'] * vp).tolist()
        rows.append(r)
    print('\naero (rotors off): body FLU force [N] (x, z) and nose-up moment [N m]; measured = -F_ft - G')
    print(' V    th   de |  measured x,z      M   |  plugin x,z        M   |  eqs (2)-(3) x,z   M   | alpha pl/eq [deg]')
    for r in rows:
        if r['label'] in ('aero', 'elevator'):
            a, b, e = r['A_meas'], r['A_plugin'], r['A_eq']
            print(f"{r['V']:4.0f} {r['theta_deg']:4.0f} {r['delta_e_deg']:4.0f} | {a[0]:7.3f} {a[2]:7.3f} {r['M_meas']:6.3f} | "
                  f"{b[0]:7.3f} {b[2]:7.3f} {r['M_plugin']:6.3f} | {e[0]:7.3f} {e[2]:7.3f} {r['M_eq']:6.3f} | "
                  f"{r['alpha_plugin_deg']:5.2f} / {r['alpha_eq_deg']:5.2f}")
    print('\nrotors: measured rotor force R = -F_ft - G - A_plugin, body FLU [N]')
    for r in rows:
        if r['label'].startswith('rotor'):
            print(f"{r['label']:9s} V {r['V']:4.0f} w {np.mean(r['w_meas']):6.1f}: thrust along axis {r['thrust_along_axis']:7.3f} "
                  f"(k_T w^2 sum {r['thrust_nominal']:7.3f}), perpendicular x,z {r['drag_perp_meas'][0]:7.3f} "
                  f"{r['drag_perp_meas'][2]:7.3f} (rotor drag model {r['drag_perp_model'][0]:7.3f} {r['drag_perp_model'][2]:7.3f})")
    out = os.path.join(os.path.dirname(path), 'tunnel_summary.json')
    with open(out, 'w') as f:
        json.dump(dict(mass_ft=m_ft, rows=rows), f, indent=1)
    print('written', out)
    if plot:
        make_plot(rows, plot)


def make_plot(rows, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                         'axes.formatter.use_mathtext': True, 'pdf.fonttype': 42, 'ps.fonttype': 42,
                         'font.size': 9, 'axes.unicode_minus': False})
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.3))
    aero = [r for r in rows if r['label'] == 'aero']
    for k, (name, idx, lab) in enumerate((('lift', 2, r'$F_z$ body [N]'), ('drag', 0, r'$F_x$ body [N]'))):
        ax = axs[k]
        for th in sorted({r['theta_deg'] for r in aero}):
            rr = [r for r in aero if r['theta_deg'] == th]
            V = [r['V'] for r in rr]
            ax.plot(V, [r['A_eq'][idx] for r in rr], 'b-.', lw=1.0)
            ax.plot(V, [r['A_meas'][idx] for r in rr], 'ko', ms=3.5, mfc='none')
            ax.text(V[-1] + 0.3, rr[-1]['A_meas'][idx], f'{th:g}$^\\circ$', fontsize=7, va='center')
        ax.set_xlabel('$V$ [m/s]')
        ax.set_ylabel(lab)
        ax.set_xlim(5, 16)
    axs[0].plot([], [], 'b-.', label='eqs. (2)-(3)')
    axs[0].plot([], [], 'ko', mfc='none', ms=3.5, label='Gazebo (F/T)')
    axs[0].legend(fontsize=7, frameon=True, fancybox=False, edgecolor='k', loc='upper left')
    ax = axs[2]
    for lab, mk in (('rotor_g0', 'o'), ('rotor_g45', 's'), ('rotor_g90', '^')):
        rr = [r for r in rows if r['label'] == lab]
        ax.plot([r['V'] for r in rr], [r['drag_perp_meas'][0] for r in rr], 'k' + mk, ms=3.5, mfc='none',
                label=f"$\\gamma$ = {lab[7:]}$^\\circ$")
        ax.plot([r['V'] for r in rr], [r['drag_perp_model'][0] for r in rr], 'b-.', lw=1.0)
    ax.set_xlabel('$V$ [m/s]')
    ax.set_ylabel(r'rotor force $\perp$ axis, $x$ [N]')
    ax.legend(fontsize=7, frameon=True, fancybox=False, edgecolor='k')
    for k, ax in enumerate(axs):
        ax.text(0.5, 0.92, f'({chr(97 + k)})', transform=ax.transAxes, ha='center', fontsize=8)
        ax.tick_params(direction='in', top=True, right=True)
    fig.tight_layout(pad=0.3)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path)
    print('figure:', path)


def along(path):
    """Rotor drag F = -c_drag sum_i |w_i| v_perp (gz MulticopterMotorModel, measured above) along a reference CSV:
    w_i from the applied pair thrusts (two rotors per pair), air velocity = inertial velocity (no wind)."""
    import gzip
    op = gzip.open if path.endswith('.gz') else open
    with op(path, 'rt') as f:
        hdr = f.readline().strip().split(',')
        cols = ('t', 'vx', 'vz', 'theta', 'gamma', 'T', 'T_f_applied', 'T_r_applied')
        R = np.loadtxt(f, delimiter=',', usecols=[hdr.index(c) for c in cols])
    t, vx, vz, th, ga, T, Tf, Tr = R.T
    ph = ga - th
    a = np.stack([np.sin(ph), np.cos(ph)], 1)
    v = np.stack([vx, vz], 1)
    vp = v - np.sum(v * a, 1)[:, None] * a
    w2 = 2 * (np.sqrt(np.maximum(Tf, 0) / 2 / P['k_T']) + np.sqrt(np.maximum(Tr, 0) / 2 / P['k_T']))   # sum of |w_i|
    acc = -P['c_drag'] * w2[:, None] * vp / 2.0
    i = np.argmax(np.abs(acc[:, 0]))
    print(f'{os.path.basename(path)}: rotor drag as acceleration, max |x| {np.abs(acc[:, 0]).max():.3f} m/s^2 '
          f'(t = {t[i]:.1f} s), max |z| {np.abs(acc[:, 1]).max():.3f} m/s^2')
    for tq in (10, 15, 20, 24, 30, 45, 50, 55, 65, 75):
        k = np.searchsorted(t, tq)
        print(f'  t {tq:3d} s: V {np.hypot(vx[k], vz[k]):5.2f} m/s, gamma {np.rad2deg(ga[k]):6.1f} deg, '
              f'theta {np.rad2deg(th[k]):5.1f} deg, T {T[k]:5.2f} N -> ({acc[k, 0]:6.3f}, {acc[k, 1]:6.3f}) m/s^2')


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == 'run':
        out = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else os.path.join(ROOT, 'results', 'tunnel', 'tunnel_raw.npz')
        os.makedirs(os.path.dirname(out), exist_ok=True)
        run(out)
    elif len(sys.argv) > 1 and sys.argv[1] == 'fit':
        path = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else os.path.join(ROOT, 'results', 'tunnel', 'tunnel_raw.npz')
        fit(path, sys.argv[sys.argv.index('--plot') + 1] if '--plot' in sys.argv else '')
    elif len(sys.argv) > 2 and sys.argv[1] == 'along':
        along(sys.argv[2])
    else:
        print(__doc__)
