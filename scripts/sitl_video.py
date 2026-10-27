#!/usr/bin/env python3
"""Side-view animation of a SITL run (scripts/ulog_to_ref.py table): the vehicle drawn to scale in a window that
follows it (ground-truth position, attitude and joint angles of the law's measurements), the reference vehicle at
(x_d, z_d, theta_d, gamma_d) as a dashed ghost, rotor thrust arrows, and the time histories with a moving cursor.

    python3 scripts/sitl_video.py --run S1v19ev_mocap_1 --title "S1, mocap" --speed 2

Writes results/sitl/videos/<run>.mp4 (H.264, 1280x720). The drawing is schematic (fuselage, wing, booms, rotor discs,
elevator) with the dimensions of the gz model.
"""
import argparse
import os

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use('Agg')
import imageio_ffmpeg  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['cmr10'], 'axes.formatter.use_mathtext': True, 'mathtext.fontset': 'cm',
    'font.size': 10, 'axes.labelsize': 10, 'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.unicode_minus': False, 'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True,
    'ytick.right': True, 'legend.frameon': True, 'legend.fancybox': False, 'legend.edgecolor': 'black',
    'axes.grid': True, 'grid.color': '0.85', 'grid.linewidth': 0.5,
    'animation.ffmpeg_path': imageio_ffmpeg.get_ffmpeg_exe(),
})
BLK, BLU, GRN, RED = 'k', '#1f4e9c', '#2a7f62', '#a01c1c'
L1, CBAR, I_W = 0.40, 0.25, (2 * 2.0 * 9.81 / (1.225 * 14.0 ** 2 * 0.30) - 0.20) / 4.0
R_DISC, HUB = 0.12, 0.03
PI = np.array([0.25, 4.8])


def rot(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])


def vehicle(x, z, th, ga, delta):
    """Polylines of the vehicle in the paper frame (x forward, z up, theta nose up, gamma toward the nose)."""
    R = rot(th)
    w = lambda pts: (R @ np.asarray(pts, float).T).T + [x, z]  # noqa: E731
    fus = w([[-0.55, -0.05], [0.35, -0.05], [0.40, 0.0], [0.35, 0.05], [-0.55, 0.05], [-0.55, -0.05]])
    c, s = np.cos(I_W), np.sin(I_W)
    wing = w([[0.5 * CBAR * c, 0.06 + 0.5 * CBAR * s], [-0.5 * CBAR * c, 0.06 - 0.5 * CBAR * s]])
    boom = w([[-L1, 0.0], [L1, 0.0]])
    ax_r = np.array([np.sin(ga), np.cos(ga)])     # thrust axis in the body
    n_r = np.array([np.cos(ga), -np.sin(ga)])     # disc plane
    discs, axes = [], []
    for xp in (L1, -L1):
        hub = np.array([xp, 0.0]) + HUB * ax_r
        discs.append(w([hub - R_DISC * n_r, hub + R_DISC * n_r]))
        axes.append((w([hub])[0], R @ ax_r))
    elev = w([[-0.58, 0.0], [-0.58 - 0.12 * np.cos(delta), 0.12 * np.sin(delta)]])
    return fus, wing, boom, discs, axes, elev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--title', default='')
    ap.add_argument('--speed', type=float, default=2.0, help='playback speed (video seconds = 90 / speed)')
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--tmax', type=float, default=90.0)
    a = ap.parse_args()
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{a.run}.csv'))
    s = s[s.t <= a.tmax].reset_index(drop=True)
    out = os.path.join(ROOT, 'results', 'sitl', 'videos', f'{a.run}.mp4')
    os.makedirs(os.path.dirname(out), exist_ok=True)

    t = s.t.values
    ex, ez = 100 * (s.x_gt - s.x_d).values, 100 * (s.z_gt - s.z_d).values
    eth = np.rad2deg((s.theta - s.theta_d).values)
    perr = np.hypot(s.CL0_hat - PI[0], s.CLa_hat - PI[1]).values / np.linalg.norm(PI)

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    gs = fig.add_gridspec(4, 2, width_ratios=[1.35, 1.0], left=0.05, right=0.985, bottom=0.07, top=0.93,
                          wspace=0.17, hspace=0.42)
    av = fig.add_subplot(gs[0:3, 0])
    at = fig.add_subplot(gs[3, 0])
    ae, ap_, ag, aa = (fig.add_subplot(gs[k, 1]) for k in range(4))
    fig.suptitle(a.title or a.run, fontsize=13)

    # full trajectory strip
    at.plot(s.x_d, s.z_d, color=BLU, ls='-.', lw=1.0, label='reference')
    at.plot(s.x_gt, s.z_gt, color=BLK, ls=':', lw=1.4, label='SITL (ground truth)')
    at.set_xlabel('x [m]'); at.set_ylabel('z [m]'); at.legend(loc='lower right', ncol=2)
    mk, = at.plot([], [], 'o', color=RED, ms=5)

    def hist(ax, curves, ylabel, legend_loc='upper right'):
        for y, sty in curves:
            ax.plot(t, y, **sty)
        ax.set_xlim(0, a.tmax); ax.set_ylabel(ylabel)
        ax.legend(loc=legend_loc, ncol=len(curves))
        for ta, tb in ((5, 25), (40, 80)):
            ax.axvspan(ta, tb, color='0.94', zorder=0, lw=0)
        return ax.axvline(0, color=RED, lw=1.0)

    cur = [
        hist(ae, [(ex, dict(color=BLK, lw=0.9, label=r'$e_x$')), (ez, dict(color=GRN, lw=0.9, ls='--', label=r'$e_z$'))],
             'position error [cm]'),
        hist(ap_, [(np.rad2deg(s.theta), dict(color=BLK, ls=':', lw=1.4, label=r'$\theta$')),
                   (np.rad2deg(s.theta_d), dict(color=BLU, ls='-.', lw=1.0, label=r'$\theta_d$')),
                   (eth, dict(color=GRN, lw=0.6, label=r'$e_\theta$'))], 'pitch [deg]', 'lower left'),
        hist(ag, [(np.rad2deg(s.gamma), dict(color=BLK, ls=':', lw=1.4, label=r'$\gamma$')),
                  (np.rad2deg(s.gamma_d), dict(color=BLU, ls='-.', lw=1.0, label=r'$\gamma_d$')),
                  (s.vx, dict(color=GRN, lw=0.9, label=r'$\dot x$ [m/s]'))], 'tilt [deg]', 'center right'),
        hist(aa, [(s.CL0_hat / PI[0], dict(color=BLK, lw=1.0, label=r'$\hat C_{L0}/C_{L0}$')),
                  (s.CLa_hat / PI[1], dict(color=GRN, lw=1.0, label=r'$\hat C_{L\alpha}/C_{L\alpha}$')),
                  (perr, dict(color=BLU, lw=1.0, ls='-.', label='param. error'))], 'adaptation', 'center right'),
    ]
    aa.set_xlabel('time [s]')
    lim = max(3.0, 1.15 * np.nanmax(np.abs(np.r_[ex, ez])))
    ae.set_ylim(-lim, lim)
    ap_.set_ylim(min(-14.0, np.nanmin(np.rad2deg(s.theta)) - 1), max(6.0, np.nanmax(np.rad2deg(s.theta)) + 1))

    # side view following the vehicle
    W, H = 1.0, 0.56
    av.set_aspect('equal', adjustable='datalim'); av.set_xlabel('x [m]'); av.set_ylabel('z [m]')
    av.xaxis.set_major_locator(matplotlib.ticker.MultipleLocator(0.25))
    av.yaxis.set_major_locator(matplotlib.ticker.MultipleLocator(0.25))
    ghost = dict(fus=av.plot([], [], color=BLU, ls='--', lw=1.0, label='reference vehicle')[0],
                 boom=av.plot([], [], color=BLU, ls='--', lw=1.0)[0],
                 d=[av.plot([], [], color=BLU, ls='--', lw=1.0)[0] for _ in range(2)])
    real = dict(fus=av.fill([0], [0], facecolor='0.85', edgecolor=BLK, lw=1.2, label='SITL vehicle')[0],
                wing=av.plot([], [], color='0.3', lw=3.0)[0], boom=av.plot([], [], color=BLK, lw=2.0)[0],
                d=[av.plot([], [], color=BLK, lw=3.0, solid_capstyle='round')[0] for _ in range(2)],
                elev=av.plot([], [], color=BLK, lw=2.5)[0])
    arrows = [None, None]
    av.legend(loc='upper right')
    txt = av.text(0.015, 0.975, '', transform=av.transAxes, ha='left', va='top', fontsize=10, family='monospace',
                  bbox=dict(facecolor='white', edgecolor='black', lw=0.6))

    frames = np.arange(0.0, min(a.tmax, t[-1]), a.speed / a.fps)
    idx = np.clip(np.searchsorted(t, frames), 0, len(t) - 1)
    writer = FFMpegWriter(fps=a.fps, codec='libx264', bitrate=4000, extra_args=['-pix_fmt', 'yuv420p'])
    with writer.saving(fig, out, dpi=100):
        for k, i in enumerate(idx):
            r = s.iloc[i]
            x, z = r.x_gt, r.z_gt
            fus, wing, boom, discs, axs, elev = vehicle(x, z, r.theta, r.gamma, r.delta_applied)
            real['fus'].set_xy(fus); real['wing'].set_data(*wing.T); real['boom'].set_data(*boom.T)
            real['elev'].set_data(*elev.T)
            for d, p in zip(real['d'], discs):
                d.set_data(*p.T)
            gf, _, gb, gd, _, _ = vehicle(r.x_d, r.z_d, r.theta_d, r.gamma_d, 0.0)
            ghost['fus'].set_data(*gf.T); ghost['boom'].set_data(*gb.T)
            for d, p in zip(ghost['d'], gd):
                d.set_data(*p.T)
            for j, (T, (p0, u)) in enumerate(zip((r.T_f_applied, r.T_r_applied), axs)):
                if arrows[j] is not None:
                    arrows[j].remove()
                L = 0.04 * T
                arrows[j] = av.annotate('', xy=p0 + L * u, xytext=p0,
                                        arrowprops=dict(arrowstyle='-|>', color=GRN, lw=1.6, mutation_scale=12))
            av.set_xlim(x - W, x + W); av.set_ylim(z - H, z + H)
            txt.set_text(f't = {r.t:5.1f} s   x = {x:6.1f} m   z = {z:6.2f} m\n'
                         f'V = {r.vx:5.2f} m/s  qbar = {r.qbar:5.1f} Pa  T = {r["T"]:5.1f} N\n'
                         f'theta = {np.rad2deg(r.theta):6.2f} deg  gamma = {np.rad2deg(r.gamma):6.2f} deg\n'
                         f'e_x = {100 * (x - r.x_d):6.1f} cm  e_z = {100 * (z - r.z_d):6.1f} cm')
            mk.set_data([x], [z])
            for c in cur:
                c.set_xdata([r.t, r.t])
            writer.grab_frame()
            if k % 250 == 0:
                print(f'{a.run}: frame {k}/{len(idx)}', flush=True)
    print('video:', out)


if __name__ == '__main__':
    main()
