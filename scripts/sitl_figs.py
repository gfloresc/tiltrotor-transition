#!/usr/bin/env python3
"""Figures of pack SPEC Section 8 from a SITL run (scripts/ulog_to_ref.py table) against its reference CSV, in the
style of spec/tiltrotor_pack/sim_python/make_figs.py (mathtext instead of LaTeX).

    python3 scripts/sitl_figs.py --run S1_mocap_2 --target reference_measured_nominal --out results/sitl/figs/S1

Writes <out>_translational.pdf (Fig. 2), <out>_inner.pdf (Fig. 3), <out>_trajectory.pdf (Fig. 4) and
<out>_adaptation.pdf (Fig. 6 (c)-(d)). SITL position and altitude are ground truth; the inner-loop signals are those of
the law (trc_debug).
"""
import argparse
import os

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use('pdf')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
plt.rcParams.update({
    'text.usetex': False, 'font.family': 'serif', 'font.serif': ['STIXGeneral'], 'mathtext.fontset': 'stix',
    'axes.formatter.use_mathtext': True, 'axes.unicode_minus': False,
    'font.size': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'axes.linewidth': 0.6, 'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True, 'ytick.right': True,
    'legend.frameon': True, 'legend.fancybox': True, 'legend.edgecolor': '0.7', 'legend.framealpha': 0.9,
    'legend.handlelength': 2.0, 'legend.borderpad': 0.3, 'legend.labelspacing': 0.2, 'legend.columnspacing': 1.0,
    'axes.grid': True, 'grid.color': '0.85', 'grid.linewidth': 0.5, 'lines.linewidth': 1.0, 'pdf.fonttype': 42,
})
# classic style of the paper figures (paper/tiltrotor_transition_2026/sim/make_figs.py): blue states, red second
# signals, black dashed references; gray for the host-simulator reference flown alongside
B, R, K, GRY = 'b', 'r', 'k', '0.45'
STATE = dict(color=B, ls='-', lw=1.0)
REF = dict(color=K, ls='--', lw=0.9)
CMP = dict(color=GRY, ls='-', lw=0.9)
d2 = np.rad2deg


# flight phases, each with its own light background (the colors of the paper figures)
PHASES = ((0, 5, 'hover'), (5, 25, 'transition'), (25, 40, 'cruise'), (40, 80, 'back transition'), (80, 1e3, 'hover'))
PHASE_COLOR = {'hover': '#eef5ff', 'transition': '#fff3e3', 'cruise': '#ecf9ec', 'back transition': '#f6eefb'}


def shade(ax):
    for ta, tb, ph in PHASES:
        ax.axvspan(ta, tb, color=PHASE_COLOR[ph], zorder=0, lw=0)


def phase_names(ax, tend=90.0):
    """Phase names above a top panel; the first hover is short, so its name starts at the left edge."""
    for ta, tb, ph in PHASES:
        tb = min(tb, tend)
        xm, ha = (ta + 0.3, 'left') if ta == 0 else (0.5 * (ta + tb), 'center')
        ax.text(xm, 1.015, ph.capitalize(), transform=ax.get_xaxis_transform(), ha=ha, va='bottom', fontsize=6.5)


def tag(ax, lab):
    ax.text(0.012, 0.95, lab, transform=ax.transAxes, ha='left', va='top', fontsize=8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--target', default='reference_measured_nominal')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{a.run}.csv'))
    s = s[s.t <= 90.0]
    r = pd.read_csv(os.path.join(ROOT, 'sim_host', 'out', f'{a.target}.csv'))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    t, tr = s.t.values, r.t.values

    # ---- Fig. 2: translational tracking
    fig, ax = plt.subplots(2, 2, figsize=(7.0, 3.4))
    x = ax[0, 0]; shade(x); tag(x, '(a)')
    x.plot(t, s.vx, **STATE, label=r'$\dot x$ SITL'); x.plot(t, s.vx_d, **REF, label=r'$\dot x_d$')
    x.set_ylabel('Forward speed [m/s]'); x.legend(loc='upper right')
    x = ax[0, 1]; shade(x); tag(x, '(b)')
    x.plot(t, s.z_gt, **STATE, label=r'$z$ SITL'); x.plot(tr, r.z, **CMP, label=r'$z$ reference')
    x.plot(t, s.z_d, **REF, label=r'$z_d$'); x.set_ylabel('Altitude [m]'); x.legend(loc='lower right', ncol=1)
    dz = np.abs(s.z_gt - 20.0)[s.t > 3].max()
    x.set_ylim(min(19.85, 20.0 - 1.1 * dz), max(20.15, 20.0 + 1.1 * dz))   # fixed range unless the run leaves it (wind)
    x = ax[1, 0]; shade(x); tag(x, '(c)')
    x.plot(t, s.x_gt - s.x_d, color=B, ls='-', lw=1.0, label=r'$e_x$ SITL')
    x.plot(t, s.z_gt - s.z_d, color=R, ls='--', lw=1.0, label=r'$e_z$ SITL')
    x.plot(tr, r.x - r.x_d, **CMP, label='Reference')
    x.plot(tr, r.z - r.z_d, color=GRY, ls='--', lw=0.9)
    x.set_ylabel('Position errors [m]'); x.set_xlabel('Time [s]')
    x.legend(loc='upper right', ncol=3, columnspacing=0.8, handlelength=1.6)
    em = max(np.abs(s.x_gt - s.x_d)[s.t > 3].max(), np.abs(s.z_gt - s.z_d)[s.t > 3].max())
    lim = max(0.12, 1.1 * em)
    x.set_ylim(-lim, 1.4 * lim)   # room above the data for the legend
    x = ax[1, 1]; shade(x); tag(x, '(d)')
    x.plot(t, s['T'], color=B, ls='-', lw=1.0, label=r'$T$ SITL'); x.plot(tr, r['T'], **REF, label=r'$T$ reference')
    x.set_ylabel('Total thrust [N]'); x.set_xlabel('Time [s]'); x.legend(loc='upper right'); x.set_ylim(-1, 28)
    for x in ax.flat:
        x.set_xlim(0, 90)
    fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
    for x in ax[0]:
        phase_names(x)
    fig.savefig(a.out + '_translational.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)

    # ---- Fig. 3: tilt and pitch loops
    fig, ax = plt.subplots(2, 2, figsize=(7.0, 3.4))
    x = ax[0, 0]; shade(x); tag(x, '(a)')
    x.plot(t, d2(s.gamma), **STATE, label=r'$\gamma$'); x.plot(t, d2(s.gamma_d), **REF, label=r'$\gamma_d$')
    x.plot(t, d2(s.gamma - s.theta), color=R, ls='--', lw=1.0, label=r'$\phi=\gamma-\theta$')
    x.set_ylabel('Tilt angle [deg]'); x.legend(loc='center right'); x.set_ylim(-15, 105)
    x = ax[0, 1]; shade(x); tag(x, '(b)')
    x.plot(t, d2(s.theta), **STATE, label=r'$\theta$'); x.plot(t, d2(s.theta_d), **REF, label=r'$\theta_d$')
    x.plot(t, d2(s.theta_ref), color=R, ls='--', lw=1.0, label=r'$\theta_{\rm ref}$')
    x.set_ylabel('Pitch angle [deg]'); x.legend(loc='lower center', ncol=3); x.set_ylim(-14, 6)
    x = ax[1, 0]; shade(x); tag(x, '(c)')
    x.plot(t, d2(s.theta - s.theta_d), color=B, ls='-', lw=0.6, label=r'$e_\theta$ SITL')
    x.plot(tr, d2(r.theta - r.theta_d), color=GRY, ls='-', lw=0.6, alpha=0.8, label=r'$e_\theta$ reference')
    x.set_ylabel('Pitch error [deg]'); x.set_xlabel('Time [s]'); x.legend(loc='upper right')
    x.set_ylim(-0.8, 0.8)
    x = ax[1, 1]; shade(x); tag(x, '(d)')
    x.plot(t, s.tau, color=B, ls='-', lw=0.6, label=r'$\tau$ [N m]')
    x.plot(t, s.u_gamma, color=R, ls='-', lw=0.6, alpha=0.8, label=r'$u_\gamma$ [rad/s$^2$]')
    x.set_ylabel('Inner-loop inputs'); x.set_xlabel('Time [s]'); x.legend(loc='upper right'); x.set_ylim(-3, 3)
    for x in ax.flat:
        x.set_xlim(0, 90)
    fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
    for x in ax[0]:
        phase_names(x)
    fig.savefig(a.out + '_inner.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)

    # ---- Fig. 4: x-z trajectory with thrust arrows
    fig, ax = plt.subplots(1, 1, figsize=(6.9, 2.0))
    ax.plot(s.x_gt, s.z_gt, **STATE, label='SITL'); ax.plot(r.x, r.z, **REF, label='Reference')
    for tt in np.arange(2, 90, 4.0):
        i = np.searchsorted(t, tt)
        ph = s.gamma.values[i] - s.theta.values[i]
        L = 1.2 * s['T'].values[i] / 20.0
        ax.annotate('', xy=(s.x_gt.values[i] + 6 * L * np.sin(ph), s.z_gt.values[i] + L * np.cos(ph)),
                    xytext=(s.x_gt.values[i], s.z_gt.values[i]), arrowprops=dict(arrowstyle='->', color=R, lw=0.8))
    ax.set_xlabel(r'$x$ [m]'); ax.set_ylabel(r'$z$ [m]'); ax.legend(loc='lower right'); ax.set_ylim(19.4, 21.6)
    fig.tight_layout(pad=0.3)
    fig.savefig(a.out + '_trajectory.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)

    # ---- Fig. 6 (c)-(d): parameter error and normalized estimates
    pi = np.array([0.25, 4.8])
    fig, ax = plt.subplots(1, 2, figsize=(6.9, 2.0))
    x = ax[0]; shade(x); tag(x, '(c)')
    for d, sty, lab in ((s, STATE, 'SITL'), (r, REF, 'reference')):
        e = np.hypot(d.CL0_hat - pi[0], d.CLa_hat - pi[1]) / np.linalg.norm(pi)
        x.plot(d.t, e, **sty, label=lab)
    x.set_ylabel(r'$\|\hat\pi-\pi\|/\|\pi\|$'); x.set_xlabel('Time [s]'); x.legend(loc='upper right')
    x = ax[1]; shade(x); tag(x, '(d)')
    x.plot(t, s.CL0_hat / pi[0], color=B, ls=':', lw=1.4, label=r'$\hat C_{L0}/C_{L0}$ SITL')
    x.plot(t, s.CLa_hat / pi[1], color=R, ls=':', lw=1.4, label=r'$\hat C_{L\alpha}/C_{L\alpha}$ SITL')
    x.plot(tr, r.CL0_hat / pi[0], color=B, ls='-.', lw=0.9); x.plot(tr, r.CLa_hat / pi[1], color=R, ls='-.', lw=0.9)
    x.set_ylabel('Normalized estimates'); x.set_xlabel('Time [s]'); x.legend(loc='lower right')
    for x in ax:
        x.set_xlim(0, 90)
    fig.tight_layout(pad=0.3, w_pad=0.8)
    fig.savefig(a.out + '_adaptation.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    print('figures:', a.out + '_{translational,inner,trajectory,adaptation}.pdf')


if __name__ == '__main__':
    main()
