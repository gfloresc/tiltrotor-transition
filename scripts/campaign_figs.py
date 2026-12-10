#!/usr/bin/env python3
"""Campaign figures (scripts/campaign.sh), style of spec/tiltrotor_pack/sim_python/make_figs.py:

    python3 scripts/campaign_figs.py F2 [--run 1] [--out results/sitl/figs/F2]

<out>_wind.pdf      pitot wind estimate against the applied along-track wind, head and tail wind (straight line, run --run)
<out>_cl_hat.pdf    lift estimates of every run, no disturbances, disturbances, head and tail wind, line and circle
<out>_circle.pdf    circle: e_x, e_z and radial deviation of run --run, no disturbances, disturbances, head and tail wind

The straight path heads north (vehicle spawned heading north, psi0 ~ 0), so the along-track wind is wind_ned[0] of
tiltrotor_aero (positive = tail wind, the sign of the estimate). Positions are ground truth.
"""
import argparse
import os

import matplotlib
import numpy as np
import pandas as pd
from pyulog import ULog

matplotlib.use('pdf')
import matplotlib.pyplot as plt  # noqa: E402

from sitl_figs import B, GRY, K, R, shade, tag  # noqa: E402  (also sets the rcParams)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SC = (('s1', 'No disturbances', dict(color=B, ls='-', lw=1.0)), ('s2', 'Disturbances', dict(color=R, ls='--', lw=1.0)),
      ('s3_head', 'Head wind', dict(color=K, ls='-.', lw=1.0)),
      ('s3_tail', 'Tail wind', dict(color='g', ls=':', lw=1.3)))
PI = (0.25, 4.8)


def csv(name):
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{name}.csv'))
    return s[s.t <= 90.0]


def wind(name):
    u = ULog(os.path.join(ROOT, 'logs', f'{name}.ulg'), ['trc_debug', 'tiltrotor_aero'])
    d = u.get_dataset('trc_debug').data
    i3 = np.argmax(d['state'] == 3)
    tp0 = d['timestamp'][i3] - d['t'][i3] * 1e6
    a = u.get_dataset('tiltrotor_aero').data
    td, ta = (d['timestamp'] - tp0) * 1e-6, (a['timestamp'] - tp0) * 1e-6
    m, n = (td >= 0) & (td <= 90), (ta >= 0) & (ta <= 90)
    return td[m], d['wind_hat'][m], d['tas'][m], ta[n], a['wind_ned[0]'][n]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--run', default='1')
    ap.add_argument('--runs', nargs='+', default=['1', '2', '3', '4', '5'])
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    out = a.out or os.path.join(ROOT, 'results', 'sitl', 'figs', a.tag)
    os.makedirs(os.path.dirname(out), exist_ok=True)

    # ---- wind estimate
    fig, ax = plt.subplots(1, 2, figsize=(6.9, 2.1), sharey=True)
    for k, sc in enumerate(('s3_head', 's3_tail')):
        td, wh, tas, ta, wa = wind(f'{a.tag}_{sc}_{a.run}')
        x = ax[k]; shade(x); tag(x, f'({chr(97 + k)})')
        x.plot(ta, wa, color=GRY, ls='-', lw=0.6, label='Applied (along track)')
        x.plot(td, wh, color=B, ls='-', lw=1.0, label=r'Estimate $\hat w$')
        x.set_xlabel('Time [s]'); x.set_xlim(0, 90); x.set_ylim(-5, 5)
        x.legend(loc='lower right' if sc == 's3_tail' else 'upper right')
    ax[0].set_ylabel('Wind [m/s]')
    fig.tight_layout(pad=0.3, w_pad=0.8)
    fig.savefig(out + '_wind.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)

    # ---- lift estimates of every run
    fig, ax = plt.subplots(2, 2, figsize=(6.9, 3.6), sharex=True)
    for j, suf in enumerate(('', '_circ')):
        for sc, lab, sty in SC:
            for i, k in enumerate(a.runs):
                s = csv(f'{a.tag}_{sc}{suf}_{k}')
                for r, col in enumerate(('CL0_hat', 'CLa_hat')):
                    ax[r, j].plot(s.t, s[col], **sty, label=lab if i == 0 else None)
        for r, (col, true) in enumerate(((r'$\hat C_{L0}$', PI[0]), (r'$\hat C_{L\alpha}$', PI[1]))):
            x = ax[r, j]; shade(x); tag(x, f'({chr(97 + 2 * r + j)})')
            x.axhline(true, color=K, lw=0.6, ls=':')
            x.set_xlim(0, 90)
            if j == 0:
                x.set_ylabel(col)
        ax[0, j].set_ylim(0.09, 0.36); ax[1, j].set_ylim(2.9, 6.1)
        ax[1, j].set_xlabel('Time [s]')
    ax[0, 0].set_title('Straight line', fontsize=8); ax[0, 1].set_title('Circle', fontsize=8)
    ax[1, 1].legend(loc='lower right', ncol=2)
    fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
    fig.savefig(out + '_cl_hat.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)

    # ---- circle errors and radial deviation
    fig, ax = plt.subplots(3, 1, figsize=(6.9, 4.4), sharex=True)
    for sc, lab, sty in SC:
        s = csv(f'{a.tag}_{sc}_circ_{a.run}')
        ax[0].plot(s.t, s.x_gt - s.x_d, **sty, label=lab)
        ax[1].plot(s.t, s.z_gt - s.z_d, **sty)
        ax[2].plot(s.t, s.y_gt, **sty)
    for k, (x, ylab) in enumerate(zip(ax, (r'$e_x$ [m]', r'$e_z$ [m]', 'Radial dev. [m]'))):
        shade(x); tag(x, f'({chr(97 + k)})'); x.set_ylabel(ylab); x.set_xlim(0, 90)
    ax[1].legend(*ax[0].get_legend_handles_labels(), loc='lower right', ncol=4)
    ax[2].set_xlabel('Time [s]')
    fig.tight_layout(pad=0.3, h_pad=0.4)
    fig.savefig(out + '_circle.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    print('figures:', out + '_{wind,cl_hat,circle}.pdf')


if __name__ == '__main__':
    main()
