#!/usr/bin/env python3
"""Representative SITL figure of the paper: the tilt-rotor in Gazebo at four instants of the S1 profile (hover,
forward transition, cruise, back transition while braking), with the forward speed, the tilt and the pitch of the
same flight below and the instants marked. Style of spec/tiltrotor_pack/sim_python/make_figs.py.

    python3 scripts/sitl_snapshot_fig.py [--run s1_clean] [--crop 0.5 0.5 0.46] [--out results/paper_sitl/figs/sitl_snapshots]

Inputs: logs/video/<run>.ulg, .csv and frames_<run>/ (scripts/record_videos.sh s1_clean: world without markers,
2400 x 2025 follow camera). --crop: center (fractions of width and height) and width (fraction) of the crop of each
frame; the follow camera keeps the vehicle at a fixed place of the image. Writes <out>.pdf, <out>.png and the four
stills <out>_<k>.png.
"""
import argparse
import csv
import os

import matplotlib
import numpy as np
import pandas as pd
from PIL import Image
from pyulog import ULog

matplotlib.use('pdf')
import matplotlib.pyplot as plt  # noqa: E402

from sitl_figs import B, K, R, phase_names, shade  # noqa: E402  (also sets the rcParams)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, 'logs', 'video')


def snapshot_times(r):
    """Hover, tilt 45 deg in the forward transition, mid cruise, largest tilt past vertical while braking."""
    t, g = r.t.to_numpy(), np.rad2deg(r.gamma.to_numpy())
    fwd = (t > 5) & (t < 25)
    t45 = t[fwd][np.argmax(g[fwd] >= 45.0)]
    back = (t > 40) & (t < 80)
    tb = t[back][np.argmin(g[back])]
    return [2.0, round(float(t45), 1), 32.5, round(float(tb), 1)]


def nearest_frame(folder, ts_sim):
    with open(os.path.join(folder, 'frames.csv')) as f:
        rows = list(csv.DictReader(f))
    ts = np.array([float(r['sim_time_s']) for r in rows])
    return os.path.join(folder, rows[int(np.argmin(np.abs(ts - ts_sim)))]['file'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', default='s1_clean')
    ap.add_argument('--crop', nargs=3, type=float, default=[0.48, 0.505, 0.42])
    ap.add_argument('--times', nargs=4, type=float, default=None)
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_sitl', 'figs', 'sitl_snapshots'))
    a = ap.parse_args()
    d = ULog(os.path.join(LOGS, f'{a.run}.ulg'), ['trc_debug']).get_dataset('trc_debug').data
    i0 = int(np.argmax(d['state'] == 3))
    t_start = d['timestamp'][i0] * 1e-6 - float(d['t'][i0])     # profile time 0 in simulation time
    r = pd.read_csv(os.path.join(LOGS, f'{a.run}.csv'))
    r = r[(r.t >= 0) & (r.t <= 90)]
    times = a.times or snapshot_times(r)
    names = ('hover', 'forward transition', 'cruise', 'back transition')

    # stills: crop around the vehicle (4:3)
    cx, cy, cw = a.crop
    stills = []
    for k, tk in enumerate(times):
        im = Image.open(nearest_frame(os.path.join(LOGS, f'frames_{a.run}'), t_start + tk)).convert('RGB')
        w = cw * im.width
        h = 0.75 * w
        box = tuple(int(round(v)) for v in (cx * im.width - w / 2, cy * im.height - h / 2,
                                             cx * im.width + w / 2, cy * im.height + h / 2))
        st = im.crop(box)
        st.save(f'{a.out}_{k + 1}.png')
        stills.append(st)

    # layout in inches: four stills with their values below, then speed (left) and tilt and pitch (right)
    FW, FH = 7.16, 3.05
    L, Rm, gap = 0.42, 0.40, 0.05
    pw = (FW - L - Rm - 3 * gap) / 4
    ph = 0.75 * pw
    fig = plt.figure(figsize=(FW, FH))
    for k, (st, tk) in enumerate(zip(stills, times)):
        x0 = L + k * (pw + gap)
        ax = fig.add_axes([x0 / FW, (FH - ph) / FH, pw / FW, ph / FH])
        ax.imshow(np.asarray(st), interpolation='none')   # full resolution in the PDF (not resampled at 100 dpi)
        ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)
        i = int(np.argmin(np.abs(r.t.to_numpy() - tk)))
        ax.text(0.02, 0.97, f'({chr(97 + k)}) {names[k]}', transform=ax.transAxes, ha='left', va='top', fontsize=7,
                bbox=dict(boxstyle='square,pad=0.2', fc='w', ec='k', lw=0.5, alpha=0.85))
        txt = (f'$t$ = {tk:.1f} s, $\\dot x$ = {r.vx.iloc[i]:.1f} m/s, '
               f'$\\gamma$ = {np.rad2deg(r.gamma.iloc[i]):.1f}$^\\circ$, $\\theta$ = {np.rad2deg(r.theta.iloc[i]):.1f}$^\\circ$')
        fig.text((x0 + pw / 2) / FW, (FH - ph - 0.04) / FH, txt, ha='center', va='top', fontsize=6)

    # signals of the same flight, instants marked
    t = r.t.to_numpy()
    bot, hp, wp = 0.33, FH - ph - 0.33 - 0.42, (FW - L - Rm - 0.55) / 2
    ax1 = fig.add_axes([L / FW, bot / FH, wp / FW, hp / FH])
    ax2 = fig.add_axes([(FW - Rm - wp) / FW, bot / FH, wp / FW, hp / FH])
    for ax in (ax1, ax2):
        shade(ax); phase_names(ax)
        ax.set_xlim(0, 90); ax.set_xlabel('time [s]')
        for tk in times:
            ax.axvline(tk, color='0.35', lw=0.6, ls='-')
    ax1.plot(t, r.vx, color=B, ls='-', lw=1.0, label=r'$\dot x$')
    ax1.plot(t, r.vx_d, color=K, ls='--', lw=0.9, label=r'$\dot x_d$')
    ax1.set_ylabel('speed [m/s]'); ax1.set_ylim(-1, 17)
    ax1.legend(loc='center right')
    for k, tk in enumerate(times):
        ax1.text(tk + 0.8, 16.3, f'({chr(97 + k)})', fontsize=7, va='top', ha='left')
    ax2.plot(t, np.rad2deg(r.gamma), color=B, ls='-', lw=1.0, label=r'$\gamma$')
    ax2.plot(t, np.rad2deg(r.gamma_d), color=K, ls='--', lw=0.9, label=r'$\gamma_d$')
    ax2.set_ylabel(r'tilt $\gamma$ [deg]'); ax2.set_ylim(-20, 135)
    ax3 = ax2.twinx()
    ax3.plot(t, np.rad2deg(r.theta), color=R, ls='--', lw=1.0, label=r'$\theta$')
    ax3.set_ylabel(r'pitch $\theta$ [deg]', color=R)
    ax3.tick_params(axis='y', colors=R, direction='in')
    ax3.set_ylim(-20, 16); ax3.grid(False)
    h2, l2 = ax2.get_legend_handles_labels()
    h3, l3 = ax3.get_legend_handles_labels()
    ax2.legend(h2 + h3, l2 + l3, loc='upper right', ncol=3)
    ax2.tick_params(right=False)
    fig.savefig(a.out + '.pdf')
    fig.savefig(a.out + '.png', dpi=300)
    plt.close(fig)
    print('figure:', a.out + '.{pdf,png}', 'instants', times)


if __name__ == '__main__':
    main()
