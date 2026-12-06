#!/usr/bin/env python3
"""Video clip of one scenario (method of the multi-rotor project, compose_video_v2.py there): the Gazebo follow camera
of the video world on the left and the signals of the paper drawn live on the right.

usage: compose_video.py <scenario of record_videos.sh> [--speed 2] [--preview k]
   --speed s:   playback speed (s times real time; the camera has 30 frames per simulated second)
   --preview k: write only the title card and output frame k as PNG (results/videos/preview_<scenario>_*.png)

Inputs: logs/video/<scenario>.ulg and logs/video/frames_<scenario>/ (scripts/record_videos.sh).
Output: results/videos/<scenario>.mp4 (1920x1080, 30 fps, H.264).

  - title card of 3 s (scenario and conditions), then the profile from t = -2 s to 92 s;
  - scene: green = reference position and path, orange = vehicle trail, explained by a legend in each camera view;
  - right column, drawn up to the current time: (a) e_x, e_z (ground truth) [cm], (b) pitch theta and theta_d,
    (c) tilt gamma and gamma_d with the forward speed, (d) normalized lift estimates; transition phases shaded;
  - every frame is drawn with matplotlib in the plotting style of the paper (cmr10 + mathtext cm, full box, ticks
    inward, framed legends); no text is drawn by ffmpeg.
  - circle world (three cameras): close and far follow cameras side by side, below the plots (2 x 2) and the fixed
    camera of the whole circle (beacon and trail colored by phase); every scenario shows
    the phase of the profile under its name (hover, forward transition, cruise in airplane mode, back transition).
Synchronization: the camera frames carry the simulation time, the profile start is read from the ULog (first
trc_debug sample in the PROFILE state minus its profile time), and every output frame takes the nearest camera frame.
"""
import argparse
import csv
import os
import subprocess

import imageio_ffmpeg
import matplotlib
import numpy as np
import pandas as pd
from PIL import Image
from pyulog import ULog

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.environ.get('TRC_VIDEO_LOGS', f'{ROOT}/logs/video')
OUT = os.environ.get('TRC_VIDEO_OUT', f'{ROOT}/results/videos')
FPS = 30
W, H, DPI = 1920, 1080, 100
T0, T1 = 0.0, 92.0                 # the time axis starts at the start of the profile
TITLE_S = 3.0
IMG_W, IMG_H = 1188, 1002          # camera 1280x1080 scaled into the left column
PI_TRUE = np.array([0.25, 4.8])
plt.rcParams.update({
    'text.usetex': False, 'font.family': 'serif', 'font.serif': ['STIXGeneral'], 'axes.formatter.use_mathtext': True,
    'mathtext.fontset': 'stix', 'axes.unicode_minus': False, 'xtick.direction': 'in', 'ytick.direction': 'in',
    'xtick.top': True, 'ytick.right': True, 'legend.frameon': True, 'legend.fancybox': True,
    'legend.edgecolor': '0.7', 'legend.framealpha': 0.9, 'axes.grid': True, 'grid.color': '0.85',
    'grid.linewidth': 0.5, 'font.size': 14, 'legend.fontsize': 12, 'axes.linewidth': 0.9,
})
# Arial for the title card, from the Windows fonts when mounted (Liberation Sans otherwise);
# the plots keep the Times of the paper figures
from matplotlib import font_manager
OVL = {'family': 'Liberation Sans'}
for _f in ('arial.ttf', 'arialbd.ttf'):
    _p = os.path.join(os.environ.get('TRC_WINFONTS', '/media/gera/42BA2ACABA2AB9F5/Windows/Fonts'), _f)
    if os.path.exists(_p):
        font_manager.fontManager.addfont(_p)
        OVL = {'family': 'Arial'}
# classic style of the paper figures: blue states, red dashed second signals, black dashed references
BLUE, RED, BLACK = 'b', 'r', 'k'
PHASES = ((-5, 5, '#eef5ff'), (5, 25, '#fff3e3'), (25, 40, '#ecf9ec'), (40, 80, '#f6eefb'), (80, 95, '#eef5ff'))


def scenario_text(sc):
    vehicle = (r'Quad tilt-rotor of Table I (2 kg, all four rotors tilt), PX4 SITL + Gazebo, real time; '
               r'tiltrotor_ctrl module at 1 kHz')
    profile = r'Profile of the paper: hover, forward transition (5-25 s), cruise at 14 m/s, back transition (40-80 s), hover'
    scene = (r'Scene: green = reference position and path, orange = vehicle trail.   '
             r'Plots: ground-truth errors, pitch, tilt, lift estimates')
    mocap = r'Estimation: EKF2 with motion-capture-like position, velocity and heading (200 Hz)'
    if sc == 's1':
        return 'Scenario S1: nominal transition', [profile, mocap, vehicle, scene]
    if sc == 's2':
        return ('Scenario S2: transition with disturbances',
                [profile, r'Disturbances of the paper: $\Delta_x$, $\Delta_z$ (forces), $\Delta_\theta$ (pitch torque), '
                 r'$\Delta_\gamma$ (tilt servo)', mocap, vehicle, scene])
    if sc in ('s3_head', 's3_tail'):
        w = 'head' if sc == 's3_head' else 'tail'
        return (f'Scenario S3: {w} wind 2.5 m/s with gusts',
                [profile, rf'Steady {w} wind of 2.5 m/s, 1-cosine gusts of 1.5 m/s at $t$ = 12, 32, 60 s, '
                 r'turbulence 0.3 m/s', mocap, vehicle, scene])
    if sc == 'circle':
        return ('Circle: the transition on a circle at constant altitude',
                [r'The profile of the paper along a circle of radius $630/(2\pi) = 100.3$ m (one turn), left turn, '
                 r'altitude 20 m', r'Lateral support: heading on the tangent, yaw-rate and coordinated-turn bank '
                 r'feedforwards (11.3 deg in cruise); the law is unchanged (arc length as $x$)', mocap, vehicle,
                 r'Views: close and far follow cameras, whole circle (blue hover, orange transition, red cruise)'])
    if sc == 'circle_wind':
        return ('Circle with wind',
                [r'The profile of the paper along a circle of radius 100.3 m at constant altitude (one turn, left turn)',
                 r'Wind fixed in the world: 2.5 m/s from the north (head wind at the start, then across and from '
                 r'behind), 1-cosine gusts of 1.5 m/s, turbulence 0.3 m/s',
                 r'Along-track wind estimated from the pitot; the aerodynamic model of the law uses the airspeed',
                 mocap, vehicle, r'Views: close and far follow cameras, whole circle (blue hover, orange transition, '
                 r'red cruise)'])
    if sc == 'gps':
        return ('EKF2 with GPS (realism run)',
                [profile, r'Estimation: EKF2 with GPS (30 Hz), barometer and magnetometer; same law and measurement '
                 r'processing', vehicle, scene])
    raise ValueError(sc)


def load_run(sc, tv):
    u = ULog(f'{LOGS}/{sc}.ulg', ['trc_debug'])
    d = u.get_dataset('trc_debug').data
    i0 = int(np.argmax(d['state'] == 3))
    t_start = d['timestamp'][i0] * 1e-6 - float(d['t'][i0])
    files = frames(f'{LOGS}/frames_{sc}', t_start + tv)
    wide, far = f'{LOGS}/frames_{sc}_wide', f'{LOGS}/frames_{sc}_far'
    files_wide = frames(wide, t_start + tv) if os.path.exists(f'{wide}/frames.csv') else None
    files_far = frames(far, t_start + tv) if os.path.exists(f'{far}/frames.csv') else None
    # signals of the run table (scripts/ulog_to_ref.py: paper frame, profile time, ground-truth x_gt, z_gt)
    r = pd.read_csv(f'{LOGS}/{sc}.csv')
    s = {k: r[k].to_numpy(float) for k in ('t', 'theta', 'theta_d', 'gamma', 'gamma_d', 'vx', 'CL0_hat', 'CLa_hat')}
    s['ex'] = 100 * (r.x_gt - r.x_d).to_numpy(float)
    s['ez'] = 100 * (r.z_gt - r.z_d).to_numpy(float)
    s['x_gt'] = r.x_gt.to_numpy(float)
    s['y_gt'] = r.y_gt.to_numpy(float) if 'y_gt' in r else np.zeros(len(r))
    keep = (s['t'] >= T0 - 0.1) & (s['t'] <= T1 + 0.1)
    s = {k: v[keep][::10] for k, v in s.items()}      # 100 Hz for plotting
    print(f'{sc}: profile start at sim time {t_start:.3f} s, {len(files)} frames')
    return files, files_far, files_wide, s


def frames(folder, grid):
    # nearest camera frame (simulation time) to every output time
    with open(f'{folder}/frames.csv') as f:
        rows = list(csv.DictReader(f))
    ts = np.array([float(r['sim_time_s']) for r in rows])
    idx = np.clip(np.searchsorted(ts, grid), 1, len(ts) - 1)
    idx = np.where(np.abs(ts[idx - 1] - grid) <= np.abs(ts[idx] - grid), idx - 1, idx)
    gap = np.abs(ts[idx] - grid).max()
    if gap > 1.5 / FPS:
        print(f'warning: {folder}: nearest camera frame up to {gap * 1e3:.0f} ms away')
    return [f"{folder}/{rows[k]['file']}" for k in idx]


def phase(t):
    if 5.0 <= t < 25.0:
        return 'forward transition'
    if 25.0 <= t < 40.0:
        return 'cruise (airplane mode)'
    if 40.0 <= t < 80.0:
        return 'back transition'
    return 'hover'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--preview', type=int, default=None)
    a = ap.parse_args()
    sc = a.scenario
    n = int(round((T1 - T0) * FPS / a.speed))
    tv = T0 + a.speed * np.arange(n) / FPS
    files, files_far, files_wide, s = load_run(sc, tv)
    os.makedirs(OUT, exist_ok=True)

    ff = imageio_ffmpeg.get_ffmpeg_exe()
    out = f'{OUT}/{sc}.mp4'
    if a.preview is not None:
        shots = iter(['title', f'frame{a.preview}'])

        def emit(fig, times=1):
            fig.savefig(f'{OUT}/preview_{sc}_{next(shots)}.png', dpi=DPI, facecolor='w')
    else:
        enc = subprocess.Popen([ff, '-y', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                                '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow',
                                '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out],
                               stdin=subprocess.PIPE)

        def emit(fig, times=1):
            fig.canvas.draw()
            buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].tobytes()
            for _ in range(times):
                enc.stdin.write(buf)

    # title card
    title, lines = scenario_text(sc)
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='w')
    fig.text(0.5, 0.66, title, ha='center', va='center', fontsize=36, weight='bold', **OVL)
    fig.add_artist(plt.Line2D([0.2, 0.8], [0.605, 0.605], color='k', lw=0.8))
    for k, line in enumerate(lines):
        fig.text(0.5, 0.54 - 0.055 * k, line, ha='center', va='center', fontsize=20, **OVL)
    emit(fig, int(round(TITLE_S * FPS)))
    plt.close(fig)

    # scenario
    def image_axes(x, y, w, h):
        # x, y: top-left corner [px]
        ax = fig.add_axes([x / W, (H - y - h) / H, w / W, h / H])
        ax.set_xticks([])
        ax.set_yticks([])
        ax.grid(False)
        return ax, ax.imshow(np.zeros((h, w, 3), np.uint8), interpolation='nearest', aspect='auto')

    def label(ax, x, y, text, ha='left', fs=16):
        return ax.text(x, y, text, transform=ax.transAxes, ha=ha, va='top', fontsize=fs + 1, usetex=True,
                       bbox=dict(boxstyle='square,pad=0.3', fc='w', ec='k', lw=0.7, alpha=0.85))

    def scene_legend(ax, items, fs=14):
        # what the colored markers of the scene are (lower left of a camera view)
        from matplotlib.lines import Line2D
        h = [Line2D([], [], ls=ls, lw=3, marker=mk, ms=ms, color=c, label=t) for t, c, mk, ms, ls in items]
        lg = ax.legend(handles=h, loc='lower left', prop=dict(size=fs + 1), frameon=True, fancybox=False, edgecolor='k',
                       framealpha=0.85, borderpad=0.4, handlelength=1.6)
        for tx in lg.get_texts():
            tx.set_usetex(True)      # LaTeX (Computer Modern) for the text over the camera views

    green, orange = '#00b300', '#ff7300'
    close_items = [('reference position (inside the vehicle when on track)', '#7fd97f', 'o', 13, ''),
                   ('reference path (a dot every 1.5 m)', green, 'o', 7, ''),
                   ('vehicle trail (last 18 s)', orange, 'o', 5, '')]
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='w')
    three = files_far is not None and files_wide is not None
    views = []          # (image artist, frame files, size, crop rows of the 1280x1080 follow camera or None)
    inset = None
    if three:
        # close and far follow cameras side by side (16:9), plots and the whole circle below
        VW, VH = 942, 530
        ai, im = image_axes(12, 12, VW, VH)
        views.append((im, files, (VW, VH), (0, 180, 1280, 900)))
        af, imf = image_axes(W - 12 - VW, 12, VW, VH)
        views.append((imf, files_far, (VW, VH), None))
        label(ai, 0.015, 0.975, title.split(':')[0])
        ptxt = label(ai, 0.015, 0.895, '')
        label(af, 0.015, 0.975, 'far view')
        scene_legend(ai, close_items, fs=12)
        scene_legend(af, [('reference circle at flight altitude (hidden within 6 m)', green, '', 0, '--'),
                          ('reference path (a dot every 1.5 m)', green, 'o', 7, ''),
                          ('vehicle trail (last 18 s)', orange, 'o', 5, '')], fs=12)
        ttxt = label(af, 0.985, 0.975, '', ha='right')
        WW, WH = 740, 512            # the circle region of the 1280x720 wide frame (920x637)
        aw, imw = image_axes(W - 12 - WW, H - 12 - WH, WW, WH)
        views.append((imw, files_wide, (WW, WH), (180, 64, 1100, 701)))
        label(aw, 0.015, 0.975, 'whole circle', fs=13)
        for j, (lab, col) in enumerate((('hover', '#1a4dff'), ('transition', '#ff6b00'), ('cruise', '#e00808'))):
            aw.text(0.985, 0.975 - 0.075 * j, lab, transform=aw.transAxes, ha='right', va='top', fontsize=13, usetex=True,
                    color='w', bbox=dict(boxstyle='square,pad=0.2', fc=col, ec='k', lw=0.5))
        px0, pw2, py_top = 92, (W - 12 - WW - 92 - 40 - 92) // 2, H - 12 - VH - 26
        ph2 = (py_top - 70 - 40) // 2
        rects = [(px0 + c * (pw2 + 92), 70 + (1 - r) * (ph2 + 40), pw2, ph2) for r in range(2) for c in range(2)]
        bottom = (2, 3)
    else:
        ai, im = image_axes(12, 12, IMG_W, IMG_H)
        views.append((im, files, (IMG_W, IMG_H), None))
        label(ai, 0.015, 0.985, title.split(':')[0])
        ttxt = label(ai, 0.985, 0.985, '', ha='right')
        ptxt = label(ai, 0.015, 0.935, '')
        scene_legend(ai, close_items)
        if sc == 'circle':
            # top view of the circle (north up): reference, path flown so far, current position
            R = 630.0 / (2 * np.pi)
            ang = s['x_gt'] / R
            s['E'], s['N'] = -R + (R + s['y_gt']) * np.cos(ang), (R + s['y_gt']) * np.sin(ang)
            ax_t = fig.add_axes([(12 + IMG_W - 300) / W, (H - 12 - IMG_H + 12) / H, 288 / W, 288 / H])
            ax_t.set_facecolor((1, 1, 1, 0.85))
            aa = np.linspace(0, 2 * np.pi, 361)
            ax_t.plot(-R + R * np.cos(aa), R * np.sin(aa), color=BLACK, ls='--', lw=1.0)
            trace, = ax_t.plot([], [], color=BLUE, lw=1.4)
            dot, = ax_t.plot([], [], 'o', color=RED, ms=6)
            ax_t.set_aspect('equal')
            ax_t.set_xlim(-2.25 * R, 0.25 * R)
            ax_t.set_ylim(-1.25 * R, 1.25 * R)
            ax_t.set_xticks([])
            ax_t.set_yticks([])
            ax_t.grid(False)
            ax_t.text(0.04, 0.96, 'top view', transform=ax_t.transAxes, ha='left', va='top', fontsize=13, usetex=True)
            ax_t.annotate('N', xy=(0.9, 0.95), xytext=(0.9, 0.78), xycoords='axes fraction', ha='center',
                          fontsize=12, usetex=True, arrowprops=dict(arrowstyle='->', lw=0.9))
            inset = (trace, dot)
        x0, pw = 1288, W - 1288 - 24
        ph, gap, top = 200, 52, H - 30
        rects = [(x0 + 70, top - (k + 1) * ph - k * gap, pw - 70, ph) for k in range(4)]
        bottom = (3,)

    d2 = np.rad2deg
    panels = [
        ('(a)', r'errors [cm]', [(s['ex'], dict(color=BLUE, lw=1.2, label=r'$e_x$')),
                                 (s['ez'], dict(color=RED, lw=1.2, ls='--', label=r'$e_z$'))]),
        ('(b)', r'pitch [deg]', [(d2(s['theta']), dict(color=BLUE, ls='-', lw=1.2, label=r'$\theta$')),
                                 (d2(s['theta_d']), dict(color=BLACK, ls='--', lw=1.1, label=r'$\theta_d$'))]),
        ('(c)', r'tilt [deg], speed [m/s]', [(d2(s['gamma']), dict(color=BLUE, ls='-', lw=1.2, label=r'$\gamma$')),
                                             (d2(s['gamma_d']), dict(color=BLACK, ls='--', lw=1.1, label=r'$\gamma_d$')),
                                             (s['vx'], dict(color=RED, ls='--', lw=1.2, label=r'$\dot x$'))]),
        ('(d)', r'lift estimates', [(s['CL0_hat'] / PI_TRUE[0], dict(color=BLUE, lw=1.2, label=r'$\hat C_{L0}/C_{L0}$')),
                                    (s['CLa_hat'] / PI_TRUE[1], dict(color=RED, ls='--', lw=1.2,
                                                                      label=r'$\hat C_{L\alpha}/C_{L\alpha}$'))]),
    ]
    live = []
    for k, (tag, ylab, curves) in enumerate(panels):
        x, y, w, h = rects[k]
        ax = fig.add_axes([x / W, y / H, w / W, h / H])
        for ta, tb, col in PHASES:
            ax.axvspan(ta, tb, color=col, zorder=0, lw=0)
        lo = min(np.nanmin(c) for c, _ in curves)
        hi = max(np.nanmax(c) for c, _ in curves)
        pad = 0.12 * (hi - lo + 1e-6)
        ax.set_xlim(T0, T1)
        ax.set_ylim(lo - pad, hi + 0.45 * (hi - lo + 1e-6))     # headroom for the legend
        ax.set_ylabel(ylab, fontsize=13)
        if k in bottom:
            ax.set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=2)
        else:
            ax.set_xticklabels([])
        ax.text(0.012, 0.95, tag, transform=ax.transAxes, ha='left', va='top', fontsize=13)
        for c, sty in curves:
            ln, = ax.plot([], [], **sty)
            live.append((ln, c))
        ax.legend(loc='upper right', ncol=len(curves), handlelength=1.6, fontsize=12)
    t = s['t']
    for k in (range(n) if a.preview is None else [a.preview]):
        for art, fl, size, crop in views:
            img = Image.open(fl[k]).convert('RGB')
            if crop is not None:
                img = img.crop(crop)
            art.set_data(np.asarray(img.resize(size, Image.LANCZOS)))
        m = t <= tv[k]
        for ln, c in live:
            ln.set_data(t[m], c[m])
        ptxt.set_text(phase(tv[k]))
        if inset is not None:
            inset[0].set_data(s['E'][m], s['N'][m])
            inset[1].set_data(s['E'][m][-1:], s['N'][m][-1:])
        ttxt.set_text(rf'$t = {tv[k]:5.1f}\,\mathrm{{s}}$')
        emit(fig)
    plt.close(fig)
    if a.preview is None:
        enc.stdin.close()
        enc.wait()
        print('written', out)


if __name__ == '__main__':
    main()
