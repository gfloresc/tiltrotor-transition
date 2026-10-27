#!/usr/bin/env python3
"""Identification of the tilt servos and the motors of the SITL model (SPEC Section 5.3), from step tests on the
ground (disarmed) with every signal in one ULog (PX4 time = gz sim time):

    scripts/sitl.sh start tiltrotor_world 4070
    python3 scripts/actuator_id.py run                 # step tests, prints the ULog path
    python3 scripts/actuator_id.py fit <log.ulg> [--plot results/identification/actuator_steps.pdf]

Signals: actuator_outputs (what PX4 sends to gz: ESC instance with the rotor speed commands in rad/s, servo instance
in 0..1000 = [-1, 1]),
tiltrotor_joints (gz joint states forwarded by gz_bridge: tilt angles, rotor speeds). Delays are measured from the
PX4 output to the joint state as received by PX4 (timestamp) and as sampled in gz (timestamp_sample).

Tests (PX4 actuator_test; the value stays latched after the timeout, so each test ends at the rest value):
  tilt servo 4 (rotor 0): 0 -> 10 -> 0, 0 -> 30 -> 0, 0 -> 90 -> 0 deg, 2 s each;
  elevator (servo 3): 0 -> 5 -> 0, 0 -> 15 -> 0, 0 -> 28 -> 0 deg, 1 s each;
  motors 1..4 together, 40 v N < m g so the vehicle stays on the ground: 0.2 -> 0.45 -> 0.2 -> 0.
Models fitted: tilt and elevator = delay (0.25 ms grid) + second order (wn, zeta) and delay + first order (equivalent time constant);
rotor speed = delay + first order, rising and falling steps separately.
"""
import glob
import os
import subprocess
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4_BIN = os.path.join(ROOT, 'PX4-Autopilot', 'build', 'px4_sitl_default', 'bin')
ROOTFS = os.path.join(ROOT, 'PX4-Autopilot', 'build', 'px4_sitl_default', 'rootfs')
DT = 1e-3


def tilt_cmd(deg: float) -> float:
    """actuator_test value for a tilt angle (measured map: gamma = -15 + 60 (v + 1) deg)."""
    return (deg + 15.0) / 60.0 - 1.0


def px4(*args, wait=True):
    p = subprocess.Popen([os.path.join(PX4_BIN, f'px4-{args[0]}')] + list(args[1:]), cwd=ROOTFS,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if wait:
        p.wait()
    return p


def hold(kind_idx_values, seconds):
    """Sets several outputs with actuator_test and waits `seconds` (the client returns at once when a timeout is
    given; the timeout is longer than the hold so the next command takes over without a gap)."""
    ps = [px4('actuator_test', 'set', f'-{k}', str(i), '-v', f'{v:.4f}', '-t', f'{seconds + 1:g}', wait=False)
          for k, i, v in kind_idx_values]
    for p in ps:
        p.wait()
    time.sleep(seconds)


def run():
    px4('logger', 'on')
    time.sleep(1.0)
    rest = tilt_cmd(0.0)
    hold([('s', 4, rest)], 1.0)
    for deg in (10.0, 30.0, 90.0):
        hold([('s', 4, tilt_cmd(deg))], 2.0)
        hold([('s', 4, rest)], 2.0)
        print(f'tilt step {deg:g} deg done', flush=True)
    for rad in (0.0873, 0.2618, 0.4887):      # elevator (Servo3, joint = 0.5 v rad): 5, 15, 28 deg
        hold([('s', 3, rad / 0.5)], 1.0)
        hold([('s', 3, 0.0)], 1.0)
        print(f'elevator step {np.rad2deg(rad):.0f} deg done', flush=True)
    for v in (0.2, 0.45, 0.2, 0.0):
        hold([('m', k, v) for k in range(1, 5)], 1.5)
    print('motor steps done', flush=True)
    time.sleep(0.5)
    px4('logger', 'off')
    time.sleep(1.0)
    print('ULog:', max(glob.glob(os.path.join(ROOTFS, 'log', '*', '*.ulg')), key=os.path.getmtime))


# ---------------------------------------------------------------------------------------------------- fitting
def load(path):
    from pyulog import ULog
    u = ULog(path)
    out = {'_params': u.initial_parameters}
    for d in u.data_list:
        key = d.name if d.multi_id == 0 else f'{d.name}_{d.multi_id}'
        out[key] = d.data
    return out


def delay_lag1(x, dly, tau):
    from scipy.signal import lfilter
    k = int(round(dly / DT))
    y = np.concatenate([np.full(k, x[0]), x[:len(x) - k]]) if k > 0 else x.copy()
    if tau <= 0:
        return y
    c = np.exp(-DT / tau)
    return lfilter([1 - c], [1, -c], y, zi=[y[0] * c])[0]


def shift(x, dly):
    """x delayed by dly seconds (fractional delays by linear interpolation), initial value held."""
    n = np.arange(len(x)) - dly / DT
    return np.interp(n, np.arange(len(x)), x)


def delay_lag2(x, dly, wn, zeta):
    """Delay + unit-gain second order wn^2 / (s^2 + 2 zeta wn s + wn^2), exact discretization (zero-order hold)."""
    from scipy.signal import cont2discrete, lfilter, lfiltic
    y = shift(x, dly)
    b, a, _ = cont2discrete(([wn * wn], [1, 2 * zeta * wn, wn * wn]), DT, method='zoh')
    b = np.ravel(b)
    zi = lfiltic(b, a, [y[0], y[0]], [y[0], y[0]])
    return lfilter(b, a, y, zi=zi)[0]


def fit_lag1(t, u, y, sel):
    u, y, sel = u[sel], y[sel], slice(None)
    best = None
    for dly in np.arange(0.0, 0.0205, 0.001):
        for tau in np.arange(0.0, 0.2005, 0.0005):
            e = y[sel] - delay_lag1(u, dly, tau)[sel]
            j = float(np.mean(e * e))
            if best is None or j < best[0]:
                best = (j, dly, tau)
    return best


def fit_lag2(t, u, y, sel):
    from scipy.optimize import minimize
    u, y, sel = u[sel], y[sel], slice(None)
    best = None
    for dly in np.arange(0.0, 0.02025, 0.00025):
        f = lambda p: float(np.mean((y[sel] - delay_lag2(u, dly, p[0], p[1])[sel]) ** 2))
        r = minimize(f, [30.0, 0.8], method='Nelder-Mead', options=dict(xatol=1e-4, fatol=1e-12))
        if best is None or r.fun < best[0]:
            best = (r.fun, dly, r.x[0], r.x[1])
    return best


def step_metrics(t, y, y0, y1):
    """10-90 % rise time, overshoot [%], peak rate."""
    s = (y - y0) / (y1 - y0)
    i10 = np.argmax(s >= 0.1)
    i90 = np.argmax(s >= 0.9)
    return t[i90] - t[i10], 100 * max(0.0, s.max() - 1.0), np.max(np.abs(np.gradient(y, t)))


def find_steps(t, x, thr):
    i = np.where(np.abs(np.diff(x)) > thr)[0] + 1
    return [k for j, k in enumerate(i) if j == 0 or k - i[j - 1] > 50]


def fit(path, plot=''):
    d = load(path)
    js = d['tiltrotor_joints']
    tj = js['timestamp'] * 1e-6
    tjs = js['timestamp_sample'] * 1e-6
    ao = [d[k] for k in sorted(d) if k.startswith('actuator_outputs')]
    sv_max = float(d['_params'].get('SIM_GZ_SV_MAX4', 1000))   # servo output range 0..sv_max <-> [-1, 1]
    t0, t1 = tj[0], tj[-1]
    tt = np.arange(t0, t1, DT)
    rows, figs = [], []
    # servo instance: channel with the tilt command of rotor 0 (Servo4 -> index 3)
    for a in ao:
        if a['noutputs'][-1] < 4:
            continue
        ch = [np.interp(tt, a['timestamp'] * 1e-6, a[f'output[{i}]']) for i in range(int(a['noutputs'][-1]))]
        is_motor = np.all(ch[0][:100] == 0.0)    # ESC instance idles at 0, the servo instance at the centre
        if is_motor:
            for k in range(4):
                u = ch[k]
                for ts_name, tsrc in (('received', tj), ('sampled', tjs)):
                    y = np.interp(tt, tsrc, np.abs(js[f'rotor_speed[{k}]']))   # rotors 2, 3 spin cw
                    for i in find_steps(tt, u, 50.0):
                        sel = slice(i - 20, min(i + 600, len(tt)))
                        j, dly, tau = fit_lag1(tt, u, y, sel)
                        u0, u1 = u[i - 2], u[i + 10]
                        kind = 'up' if u1 > u0 else 'down'
                        if ts_name == 'received':
                            rows.append(('motor', k, f'{u0:.0f}->{u1:.0f} rad/s', dly, tau, np.sqrt(j), kind, ''))
                            if k == 0:
                                figs.append(('motor', k, tt[sel] - tt[i], u[sel], y[sel],
                                             delay_lag1(u[sel], dly, tau), f'{dly*1e3:.0f} ms + {tau*1e3:.1f} ms'))
                        else:
                            rows[-1] = rows[-1][:7] + (f'sampled: delay {dly*1e3:.0f} ms',)
        else:
            # servo instance (0..1000 <-> [-1, 1]): tilt of rotor 0 (Servo4, channel 3) and elevator (Servo3, channel 2)
            for name, chan, col, to_rad in (('tilt', 3, 'tilt[0]', lambda v: np.deg2rad(-15.0 + 60.0 * (v + 1.0))),
                                            ('elevator', 2, 'elevator', lambda v: 0.5 * v)):
                u = to_rad(ch[chan] / (0.5 * sv_max) - 1.0)
                y = np.interp(tt, tj, js[col])
                ys = np.interp(tt, tjs, js[col])
                for i in find_steps(tt, u, 0.02):
                    sel = slice(i - 20, min(i + 900, len(tt)))
                    j2, dly2, wn, z = fit_lag2(tt, u, y, sel)
                    j1, dly1, tau = fit_lag1(tt, u, y, sel)
                    u0, u1 = u[i - 2], u[i + 10]
                    tr, os_, rate = step_metrics(tt[sel] - tt[i], y[sel], u0, u1)
                    j2s, dly2s, _, _ = fit_lag2(tt, u, ys, sel)
                    step = f'{np.rad2deg(u0):.0f}->{np.rad2deg(u1):.0f} deg'
                    rows.append((name, 0, step, dly2, (wn, z), np.sqrt(j2), f'1st order: {dly1*1e3:.0f} ms + '
                                 f'{tau*1e3:.1f} ms (rms {np.rad2deg(np.sqrt(j1)):.2f} deg)',
                                 f'rise {tr*1e3:.0f} ms, overshoot {os_:.1f} %, peak rate {np.rad2deg(rate):.0f} deg/s, '
                                 f'sampled delay {dly2s*1e3:.2f} ms'))
                    if u1 > u0:
                        figs.append((name, 0, tt[sel] - tt[i], np.rad2deg(u[sel]), np.rad2deg(y[sel]),
                                     np.rad2deg(delay_lag2(u[sel], dly2, wn, z)),
                                     f'{dly2*1e3:.1f} ms + 2nd order ($\\omega_n$ {wn:.1f}, $\\zeta$ {z:.2f})'))
    for r in rows:
        if r[0] in ('tilt', 'elevator'):
            wn, z = r[4]
            print(f'{r[0]:8s} {r[2]:14s}: delay {r[3]*1e3:.2f} ms, wn {wn:.1f} rad/s, zeta {z:.3f} '
                  f'(rms {np.rad2deg(r[5]):.3f} deg); {r[6]}; {r[7]}')
        else:
            print(f'motor rotor {r[1]} {r[2]:18s} ({r[6]:4s}): delay {r[3]*1e3:.0f} ms, tau {r[4]*1e3:.1f} ms '
                  f'(rms {r[5]:.2f} rad/s); {r[7]}')
    if plot and figs:
        make_plot(figs, plot)


def make_plot(figs, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                         'axes.formatter.use_mathtext': True, 'pdf.fonttype': 42, 'ps.fonttype': 42,
                         'font.size': 9, 'axes.unicode_minus': False})
    n = len(figs)
    fig, axs = plt.subplots((n + 1) // 2, 2, figsize=(7.0, 1.7 * ((n + 1) // 2)), squeeze=False)
    for k, (kind, idx, ts, u, y, ym, lab) in enumerate(figs):
        ax = axs[k // 2][k % 2]
        ax.plot(ts * 1e3, u, 'b-.', lw=1.0, label='command')
        ax.plot(ts * 1e3, y, 'k:', lw=1.6, label='measured')
        ax.plot(ts * 1e3, ym, 'r-', lw=0.7, label=lab)
        ax.set_ylabel({'tilt': r'$\gamma_0$ [deg]', 'elevator': r'$\delta_e$ [deg]'}.get(kind, r'$\omega_0$ [rad/s]'))
        ax.legend(fontsize=6.5, loc='best', frameon=True, fancybox=False, edgecolor='k')
        ax.text(0.5, 0.5, f'({chr(97 + k)})', transform=ax.transAxes, va='center', ha='center', fontsize=8)
        ax.set_xlim(ts[0] * 1e3, 200.0 if kind == 'motor' else 400.0)
    for ax in axs[-1]:
        ax.set_xlabel('time from step [ms]')
    if n % 2:
        axs[-1][-1].axis('off')
    fig.tight_layout(pad=0.3)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path)
    print('figure:', path)


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == 'run':
        run()
    elif len(sys.argv) > 2 and sys.argv[1] == 'fit':
        fit(sys.argv[2], sys.argv[sys.argv.index('--plot') + 1] if '--plot' in sys.argv else '')
    else:
        print(__doc__)
