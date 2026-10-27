#!/usr/bin/env python3
"""Frames of the Gazebo GUI 3D view at a fixed simulation-time rate, for scripts/gz_record.sh.

The camera follows the vehicle with no lag and looks at it (/gui/track, FOLLOW_LOOK_AT, gains 1); each frame is the
GUI's own render (/gui/screenshot), so other windows on the screen never enter the video. Runs until the file
<outdir>/STOP exists, then writes the mp4.

    python3 scripts/gz_capture.py --outdir <frames dir> --video <out.mp4> [--fps 25] [--model tiltrotor_t1_0]
"""
import argparse
import glob
import os
import subprocess
import time

import imageio_ffmpeg
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--outdir', required=True)
    ap.add_argument('--video', required=True)
    ap.add_argument('--fps', type=float, default=25.0, help='frames per second of simulation time (= video fps)')
    ap.add_argument('--model', default='tiltrotor_t1_0')
    ap.add_argument('--world', default='tiltrotor_world')
    ap.add_argument('--offset', default='-1.9,-1.5,0.6', help='camera offset in the vehicle frame (x fwd, y left) [m]')
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    out = os.path.abspath(a.outdir)

    node = Node()
    sim = {'t': None}

    def on_clock(m):
        sim['t'] = m.sim.sec + 1e-9 * m.sim.nsec

    node.subscribe(Clock, f'/world/{a.world}/clock', on_clock)
    track = node.advertise('/gui/track', CameraTrack)
    msg = CameraTrack()
    msg.track_mode = CameraTrack.FOLLOW_LOOK_AT
    msg.follow_target.name = a.model
    msg.track_target.name = a.model
    ox, oy, oz = (float(v) for v in a.offset.split(','))
    msg.follow_offset.x, msg.follow_offset.y, msg.follow_offset.z = ox, oy, oz
    msg.follow_pgain = 1.0
    msg.track_pgain = 1.0
    for _ in range(10):
        track.publish(msg)
        time.sleep(0.2)

    while sim['t'] is None:
        time.sleep(0.05)
    nxt = sim['t']
    n = 0
    while not os.path.exists(os.path.join(out, 'STOP')):
        t = sim['t']
        if t >= nxt:
            node.request('/gui/screenshot', StringMsg(data=out), StringMsg, Boolean, 30)   # the GUI saves but never replies
            n += 1
            nxt += 1.0 / a.fps
            if n % 250 == 0:
                track.publish(msg)   # keep the tracking mode if the GUI was touched
                print(f'{n} frames, sim t {t:.1f} s', flush=True)
        else:
            time.sleep(0.002)
    time.sleep(1.0)
    frames = sorted(glob.glob(os.path.join(out, '*.png')))
    print(f'{len(frames)} frames ({n} requested), writing {a.video}', flush=True)
    lst = os.path.join(out, 'frames.txt')
    with open(lst, 'w') as f:
        for p in frames:
            f.write(f"file '{p}'\nduration {1.0 / a.fps:.6f}\n")
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0',
                    '-i', lst, '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2', '-r', f'{a.fps:g}', '-c:v', 'libx264',
                    '-crf', '20', '-pix_fmt', 'yuv420p', a.video], check=True)
    print('video:', a.video)


if __name__ == '__main__':
    main()
