#!/usr/bin/env python3
"""Supplementary video of the tilt-rotor transition paper (results/video_supp/supplementary_video.mp4, 1920x1080 at
30 fps), with the method and style of the multi-rotor project.

Segments, each written as its own mp4 in results/video_supp/:
- 00_title: title slide (title, authors with affiliation, logos);
- 01_setup: the controller and the PX4 SITL setup;
- 02_s1, 03_s2: the nominal transition and the transition with the disturbances of the paper;
- 04_circle: the nominal profile flown on a circle at constant altitude (TRC_PATH 1);
- 05_wind_card, 06_s3_head, 07_s3_tail: head and tail wind with gusts, wind estimated from the pitot;
- 08_circle_wind: the circle with the wind fixed in the world (head, cross and tail wind in one turn);
- 09_end: title, authors and logos, as the title slide.
White slides in the style of a presentation (Arial from the Windows fonts, else its metric clone Liberation Sans); logos only on the
title and last slides (TAMIU from Wikimedia Commons via setup_media_env.sh, RAPTOR Lab media/raptorlogo.png). The
flight segments are the clips of results/videos (scripts/compose_video.py at 3x) without their title card, under a
header with the scenario and the means of the five runs of the final campaign F3 (results/sitl/F3_summary.md; the
circles: their recorded flight, logs/video/<clip>.csv). Narration:
video_narration.py (results/video_supp/audio/); a segment shorter than its narration holds its last frame.

usage: scripts/supplementary_video.py [--only 00,02] [--assemble-only]
"""
import argparse
import functools
import json
import os
import re
import subprocess

import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from paths import ROOT

OUT = os.path.join(ROOT, 'results', 'video_supp')
AUDIO = os.path.join(OUT, 'audio')
CLIPS = os.path.join(ROOT, 'results', 'videos')
LOGOS = os.path.join(ROOT, 'third_party', 'logos')
RAPTOR = os.path.join(ROOT, 'media', 'raptorlogo.png')
CLIP_T0 = 3.0         # length of the title card of the clips (compose_video.py) [s]
W, H, FPS = 1920, 1080, 30
REPO = 'github.com/gfloresc/tiltrotor-transition'
WHITE, INK, TEXT, MUTED, BLUE, RULE = ((255, 255, 255), (28, 40, 64), (45, 48, 54), (110, 116, 126),
                                       (0, 94, 184), (205, 210, 218))
# Arial from the Windows installation of this machine when it is mounted (Liberation Sans, its metric clone, otherwise)
WINFONTS = os.environ.get('TRC_WINFONTS', '/media/gera/42BA2ACABA2AB9F5/Windows/Fonts')
ARIAL = {'sans': 'arial.ttf', 'bold': 'arialbd.ttf', 'italic': 'ariali.ttf'}
LIBERATION = {k: os.path.join('/usr/share/fonts/truetype/liberation', f) for k, f in
              (('sans', 'LiberationSans-Regular.ttf'), ('bold', 'LiberationSans-Bold.ttf'),
               ('italic', 'LiberationSans-Italic.ttf'))}
FF = imageio_ffmpeg.get_ffmpeg_exe()

TITLE = 'Robust Thrust-Vectoring Control of Tilt-Rotor VTOL Vehicles Across Hover, Transition, and Cruise'
AUTHORS = [('Gerardo Flores', '1'), ('Mahmoud T. Khasawneh', '1')]
AFFILIATIONS = [('1', 'RAPTOR Lab, Texas A&M International University')]
# logos of the title and last slides, with their heights [px] for a similar visual weight
LOGO_ROW = [('raptor', 124), ('tamiu.png', 108)]

# flight segments: clip, title, means of the five runs of campaign F3 (ground truth, results/sitl/F3_summary.md):
# max |e_x|, max |e_z| [cm], max |e_theta| forward / back [deg]; None = the recorded flight itself
FLIGHTS = {
    '02_s1': ('s1', 'Scenario S1.', 'Nominal transition, hover to cruise to hover.', (4.8, 3.1, 0.54, 0.29)),
    '03_s2': ('s2', 'Scenario S2.', 'Transition with the disturbances of the paper.', (14.8, 6.0, 0.90, 0.74)),
    '04_circle': ('circle', 'Circle.', 'The same profile on a circle of 100 m radius at constant altitude.', None),
    '06_s3_head': ('s3_head', 'Scenario S3, head wind.', 'Steady wind of 2.5 m/s with gusts of 1.5 m/s.',
                   (6.9, 7.3, 0.62, 0.61)),
    '07_s3_tail': ('s3_tail', 'Scenario S3, tail wind.', 'Steady wind of 2.5 m/s with gusts of 1.5 m/s.',
                   (7.1, 26.8, 1.27, 0.62)),
    '08_circle_wind': ('circle_wind', 'Circle with wind.', 'Head, cross, and tail wind in one turn.', None),
}
ORDER = ['00_title', '01_setup', '02_s1', '03_s2', '04_circle', '05_wind_card', '06_s3_head', '07_s3_tail', '08_circle_wind', '09_end']


def flight_metrics(clip):
    """Largest errors of a recorded video flight (along track, altitude [cm], pitch forward / back [deg])."""
    import pandas as pd
    r = pd.read_csv(os.path.join(ROOT, 'logs', 'video', f'{clip}.csv'))
    r = r[r.t <= 90]
    eth = np.degrees(np.abs(r.theta - r.theta_d))
    return (100 * np.abs(r.x_gt - r.x_d).max(), 100 * np.abs(r.z_gt - r.z_d).max(), eth[r.t < 40].max(),
            eth[r.t >= 40].max())


@functools.lru_cache(maxsize=None)
def font(key, size):
    f = os.path.join(WINFONTS, ARIAL[key])
    return ImageFont.truetype(f if os.path.exists(f) else LIBERATION[key], int(size))


def wrap(d, text, key, size, width):
    """Greedy word wrap to a pixel width."""
    lines, cur = [], ''
    for w in text.split():
        cand = f'{cur} {w}'.strip()
        if cur and d.textlength(cand, font=font(key, size)) > width:
            lines.append(cur)
            cur = w
        else:
            cur = cand
    return lines + [cur]


def centered(d, y, text, key, size, fill):
    d.text(((W - d.textlength(text, font=font(key, size))) / 2, y), text, font=font(key, size), fill=fill)


def runs_width(d, runs, size):
    """Width of a line of (text, superscript) runs."""
    return sum(d.textlength(t, font=font('sans', size)) + d.textlength(s, font=font('sans', 0.6 * size)) for t, s in runs)


def draw_runs(d, x, y, runs, size, fill):
    """Text with superscripts (author affiliations) from (text, superscript) runs."""
    for t, s in runs:
        d.text((x, y), t, font=font('sans', size), fill=fill)
        x += d.textlength(t, font=font('sans', size))
        if s:
            d.text((x + 1, y - 0.12 * size), s, font=font('sans', 0.6 * size), fill=fill)
            x += d.textlength(s, font=font('sans', 0.6 * size)) + 1


@functools.lru_cache(maxsize=None)
def logo(name, height):
    """A logo scaled to a height: the institutions cropped to their visible part; RAPTOR Lab (drawn on black) as a
    dark rounded tile."""
    if name == 'raptor':
        im = Image.open(RAPTOR).convert('RGB').crop((150, 180, 1104, 1110))
        im = im.resize((int(height * im.width / im.height), height), Image.LANCZOS).convert('RGBA')
        mask = Image.new('L', im.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle((0, 0, im.width - 1, im.height - 1), radius=height // 8, fill=255)
        im.putalpha(mask)
        return im
    im = Image.open(os.path.join(LOGOS, name)).convert('RGBA')
    im = im.crop(im.getchannel('A').point(lambda a: 255 if a > 8 else 0).getbbox())
    return im.resize((int(height * im.width / im.height), height), Image.LANCZOS)


def logo_row(im, yc, gap=72):
    """The logos of RAPTOR Lab and of the four institutions, centered on one row (center height yc), under a
    thin rule."""
    tiles = [logo(n, h) for n, h in LOGO_ROW]
    total = sum(t.width for t in tiles) + gap * (len(tiles) - 1)
    d = ImageDraw.Draw(im)
    d.line((160, yc - 110, W - 160, yc - 110), fill=RULE, width=2)
    x = (W - total) // 2
    for t in tiles:
        im.alpha_composite(t, (x, yc - t.height // 2))
        x += t.width + gap


class Writer:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.proc = subprocess.Popen(
            [FF, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS),
             '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', '-crf', '18', '-preset', 'slow',
             '-movflags', '+faststart', path], stdin=subprocess.PIPE)

    def write(self, img):
        self.proc.stdin.write(np.ascontiguousarray(np.asarray(img, np.uint8)[..., :3]).tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        print(f'written {self.path}')


def narration_length(name):
    f = os.path.join(AUDIO, 'durations.json')
    return float(json.load(open(f)).get(name, 0.0)) if os.path.exists(f) else 0.0


def media_duration(path):
    err = subprocess.run([FF, '-i', path], capture_output=True, text=True).stderr
    h, m, s = re.search(r'Duration: (\d+):(\d+):([\d.]+)', err).groups()
    return 3600 * int(h) + 60 * int(m) + float(s)


def fade(img, a):
    return (255.0 + (np.asarray(img, float)[..., :3] - 255.0) * a).astype(np.uint8)


def write_still(name, im, seconds, ramp=0.5):
    """A still with fades from and to white, held as long as its narration needs."""
    base = np.asarray(im.convert('RGB'))
    wr = Writer(os.path.join(OUT, f'{name}.mp4'))
    n, nf = int(max(seconds, narration_length(name)) * FPS), int(ramp * FPS)
    for i in range(n):
        wr.write(fade(base, min(1.0, (i + 1) / nf, (n - i) / nf)))
    wr.close()


def slide(name, title, bullets, seconds=4.0, note=None):
    """Presentation slide: title at the top left, bullet points, an optional note at the bottom."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    x = 160
    d.text((x, 150), title, font=font('bold', 66), fill=INK)
    y = 310
    for b in bullets:
        lines = wrap(d, b, 'sans', 40, W - 2 * x - 60)
        d.ellipse((x + 4, y + 18, x + 16, y + 30), fill=BLUE)
        for ln in lines:
            d.text((x + 44, y), ln, font=font('sans', 40), fill=TEXT)
            y += 56
        y += 30
    if note:
        d.text((x, H - 170), note, font=font('italic', 32), fill=MUTED)
    write_still(name, im, seconds)


def title_block(d, y):
    """Title, authors with superscript affiliation marks and the affiliations, centered from y; returns the next y."""
    for ln in wrap(d, TITLE, 'bold', 60, 1500):
        centered(d, y, ln, 'bold', 60, INK)
        y += 78
    y += 50
    runs = []
    for k, (n, s) in enumerate(AUTHORS):
        runs.append((n, s))
        if k < len(AUTHORS) - 1:
            runs.append((',  ', ''))
    draw_runs(d, (W - runs_width(d, runs, 38)) / 2, y, runs, 38, TEXT)
    y += 64
    aff = []
    for k, (s, n) in enumerate(AFFILIATIONS):
        aff.append(('', s))
        aff.append((n + ('     ' if k < len(AFFILIATIONS) - 1 else ''), ''))
    draw_runs(d, (W - runs_width(d, aff, 28)) / 2, y, aff, 28, MUTED)
    return y + 90


def cover(name, seconds=6.0):
    """Title slide: title, authors with affiliations, 'Supplementary video', logos at the bottom."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    y = title_block(d, 190)
    centered(d, y, 'Supplementary video', 'italic', 32, BLUE)
    logo_row(im, H - 140)
    write_still(name, im, seconds, ramp=0.6)


def end(name, seconds=5.0):
    """Last slide: title, authors and affiliations, link to the code repository, logos."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    y = title_block(d, 240)
    centered(d, y + 10, 'Code: ' + REPO, 'sans', 34, BLUE)
    logo_row(im, H - 170, gap=96)
    write_still(name, im, seconds)


def clip_frames(path):
    """RGB frames of a clip after its title card."""
    p = subprocess.Popen([FF, '-loglevel', 'error', '-ss', f'{CLIP_T0}', '-i', path, '-f', 'rawvideo',
                          '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    n = W * H * 3
    while True:
        b = p.stdout.read(n)
        if len(b) < n:
            break
        yield np.frombuffer(b, np.uint8).reshape(H, W, 3)
    p.wait()


def flight(name):
    """A scenario clip with a caption below it, as a figure: the scenario, and the largest errors (means of the
    campaign runs, or of the recorded flight for the circles)."""
    clip, lead, text, m = FLIGHTS[name]
    label = 'Largest errors, mean of five runs:'
    if m is None:
        m, label = flight_metrics(clip), 'Largest errors of this flight:'
    ch = H - 10 - 104
    cw = int(round(ch * W / H))
    cx, cy = (W - cw) // 2, 10
    head = Image.new('RGB', (W, H), WHITE)
    d = ImageDraw.Draw(head)
    y1, y2 = H - 92, H - 54
    d.text((cx, y1), lead, font=font('bold', 28), fill=(0, 0, 0))
    d.text((cx + d.textlength(lead + ' ', font=font('bold', 28)), y1), text, font=font('sans', 28), fill=(0, 0, 0))
    d.text((cx, y2), f'{label} along track {m[0]:.1f} cm, altitude {m[1]:.1f} cm, pitch {m[2]:.2f}\u00b0 (forward) '
           f'and {m[3]:.2f}\u00b0 (back).', font=font('sans', 28), fill=(60, 60, 60))
    base = np.asarray(head).copy()
    wr = Writer(os.path.join(OUT, f'{name}.mp4'))
    nf = int(0.4 * FPS)
    for i, fr in enumerate(clip_frames(os.path.join(CLIPS, f'{clip}.mp4'))):
        img = base.copy()
        img[cy:cy + ch, cx:cx + cw] = np.asarray(Image.fromarray(fr).resize((cw, ch), Image.LANCZOS))
        wr.write(fade(img, min(1.0, (i + 1) / nf)))
    wr.close()


def assemble(names, out):
    """Concatenate the segments with their narration (silence without one); a segment shorter than its narration
    holds its last frame; the narration is loudness-normalized."""
    n = len(names)
    vin, ain, filt = [], [], []
    for i, nm in enumerate(names):
        c = os.path.join(OUT, f'{nm}.mp4')
        wav = os.path.join(AUDIO, f'{nm}.wav')
        dv = media_duration(c)
        da = media_duration(wav) if os.path.exists(wav) else 0.0
        dur = max(dv, da)
        vin += ['-i', c]
        ain += ['-i', wav] if os.path.exists(wav) else ['-f', 'lavfi', '-t', f'{dur:.3f}', '-i',
                                                        'anullsrc=r=48000:cl=stereo']
        filt.append(f'[{i}:v]fps={FPS},setsar=1,format=yuv420p,'
                    f'tpad=stop_mode=clone:stop_duration={max(0.0, da - dv):.3f}[v{i}]')
        filt.append(f'[{n + i}:a]aresample=48000,aformat=channel_layouts=stereo,apad,atrim=0:{dur:.3f},'
                    f'asetpts=PTS-STARTPTS[a{i}]')
    filt.append(''.join(f'[v{i}][a{i}]' for i in range(n)) + f'concat=n={n}:v=1:a=1[vout][acat]')
    filt.append('[acat]loudnorm=I=-16:TP=-1.5:LRA=11,aresample=48000[aout]')
    subprocess.run([FF, '-y', '-loglevel', 'error', *vin, *ain, '-filter_complex', ';'.join(filt),
                    '-map', '[vout]', '-map', '[aout]', '-vcodec', 'libx264', '-crf', '20', '-preset', 'slow',
                    '-acodec', 'aac', '-b:a', '160k', '-map_metadata', '-1', '-movflags', '+faststart', out],
                   check=True)
    print(f'written {out} ({media_duration(out):.1f} s)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--only', default='', help='comma-separated segment numbers to (re)build, e.g. 00,02')
    ap.add_argument('--assemble-only', action='store_true')
    a = ap.parse_args()
    only = set(filter(None, a.only.split(',')))
    want = lambda k: not a.assemble_only and (not only or k[:2] in only)  # noqa: E731
    if want('00'):
        cover('00_title')
    if want('01'):
        slide('01_setup', 'The transition controller inside the autopilot', [
            'Backstepping position loop with the thrust and the pitch angle as inputs; the rotors follow a conversion '
            'schedule from hover (0\u00b0) to cruise (90\u00b0)',
            'Composite adaptive law for the lift coefficients: tracking error, prediction error and concurrent learning',
            'Generalized super-twisting loops for pitch and tilt',
            'A PX4 module at 1 kHz with the PX4 estimator, on the quad tilt-rotor of Table I in Gazebo'],
            6.0, note='In the flights: green, the reference; orange, the path of the vehicle.')
    if want('05'):
        slide('05_wind_card', 'Wind from the simulator', [
            'Steady head or tail wind of 2.5 m/s along the flight path',
            'Three 1-cosine gusts of 1.5 m/s at t = 12, 32 and 60 s, and turbulence of 0.3 m/s',
            'The along-track wind is estimated from a pitot tube; the aerodynamic model of the law uses the airspeed'])
    if want('09'):
        end('09_end')
    for name in FLIGHTS:
        if want(name):
            flight(name)
    assemble(ORDER, os.path.join(OUT, 'supplementary_video.mp4'))


if __name__ == '__main__':
    main()
