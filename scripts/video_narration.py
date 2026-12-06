#!/usr/bin/env python3
"""Narration of the supplementary video: one wav per segment with a neural voice (Kokoro, offline), as in the
multi-rotor project.

Each segment has a list of (start time [s], sentence). In the flight segments the time is that of the clip without
its title card, played at 3x: clip time = (profile time + 2 s) / 3, so the forward transition (5-25 s) is at 2.3-9 s,
cruise (25-40 s) at 9-14 s, the back transition (40-80 s) at 14-27 s and the final hover at 27-31 s. Writes
results/video_supp/audio/<segment>.wav (24 kHz mono) and durations.json, the length each segment needs to hold its
narration; supplementary_video.py extends the segments to it and mixes the wavs.

    .venv-media/bin/python scripts/video_narration.py [--voice af_heart] [--speed 1.0]

Needs .venv-media and the model in third_party/kokoro/ (scripts/setup_media_env.sh).
"""
import argparse
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(ROOT, 'third_party', 'kokoro')
AUDIO = os.path.join(ROOT, 'results', 'video_supp', 'audio')
RATE = 24000
TAIL = 0.8  # silence after the last sentence of a segment [s]

NARRATION = {
    '00_title': [(1.0, 'A quad tilt-rotor flies from hover to cruise and back to hover, '
                       'with the transition controller running inside the PX4 autopilot.')],
    '01_setup': [(0.3, 'The position loop uses the thrust and the pitch angle as inputs, while the rotors follow a '
                       'conversion schedule. A composite adaptive law learns the lift of the wing, and super-twisting '
                       'loops track the pitch and tilt references. '
                       'The controller runs as a PX4 module at one kilohertz, with a simulated vehicle in Gazebo.')],
    '02_s1': [(0.2, 'Scenario one, the nominal transition.'),
              (2.9, 'The rotors tilt forward, and the wing takes over the lift.'),
              (8.7, 'In cruise, the rotors point forward.'),
              (13.6, 'On the way back, the rotors tilt past the vertical to brake.'),
              (21.3, 'The position errors stay within five centimeters, '
                     'and the lift estimates converge to the true values.')],
    '03_s2': [(0.2, 'Scenario two adds the disturbances of the paper: forces, a pitching torque, '
                    'and an acceleration on the tilt servos.'),
              (11.3, 'The errors grow to about fifteen centimeters, close to the reference simulation.')],
    '04_circle': [(0.2, 'Next, the same profile on a circle at constant altitude: one full turn, with a radius of one '
                        'hundred meters.'),
                  (8.7, 'In cruise the vehicle banks about eleven degrees in a coordinated turn, while the law sees '
                        'only the distance along the circle.'),
                  (21.3, 'It returns to the starting point, with the altitude held within a few centimeters.')],
    '05_wind_card': [(0.3, 'Scenario three uses wind from the simulator: a steady head or tail wind of two and a '
                           'half meters per second, with gusts. A pitot tube measures the airspeed, and the law uses '
                           'it in its model of the wing.')],
    '06_s3_head': [(0.2, 'With a head wind, the wing produces more lift at the same ground speed.'),
                   (4.5, 'With the airspeed from the pitot, the lift estimates stay close to the true values.'),
                   (13.6, 'After the offset of the initial hover, the altitude error stays below ten centimeters, '
                          'also in the gusts.')],
    '07_s3_tail': [(0.2, 'With a tail wind, the pitot reads the airspeed only once it exceeds two meters per second.'),
                   (6.0, 'Until then the law sees no wind, and with the gust this gives the largest altitude error, '
                         'about thirty centimeters.'),
                   (16.3, 'Near hover, the tail wind is no longer passed to the model, which holds for forward flow '
                          'only.')],
    '08_circle_wind': [(0.2, 'Finally, the circle with wind. The wind is fixed in the world, so in one turn the '
                             'vehicle meets it head on, across, and from behind.'),
                       (13.6, 'The errors along the circle and in altitude stay within about twenty centimeters. '
                              'The crosswind pushes the vehicle a few meters off the circle, because the lateral '
                              'stabilizer is only a minimal support function.')],
    '09_end': [(0.5, 'Thank you for watching.')],
}


def synth(kokoro, text, voice, speed):
    audio, rate = kokoro.create(text, voice=voice, speed=speed, lang='en-us')
    assert rate == RATE, rate
    return np.asarray(audio, np.float32)


def main():
    from kokoro_onnx import Kokoro
    import soundfile as sf

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--voice', default='af_heart', help='Kokoro voice (af_heart, am_michael, bf_emma, bm_george, ...)')
    ap.add_argument('--speed', type=float, default=1.0)
    a = ap.parse_args()
    kokoro = Kokoro(os.path.join(MODEL, 'kokoro-v1.0.onnx'), os.path.join(MODEL, 'voices-v1.0.bin'))
    os.makedirs(AUDIO, exist_ok=True)
    durations = {}
    for seg, lines in NARRATION.items():
        clips = [(t, synth(kokoro, s, a.voice, a.speed)) for t, s in lines]
        for (t, x), nxt in zip(clips, [c[0] for c in clips[1:]] + [None]):
            end = t + len(x) / RATE
            if nxt is not None and end > nxt - 0.2:
                print(f'warning: {seg} sentence at {t} s ends at {end:.2f} s, next one starts at {nxt} s')
        total = max(t + len(x) / RATE for t, x in clips) + TAIL
        track = np.zeros(int(total * RATE), np.float32)
        for t, x in clips:
            i = int(t * RATE)
            track[i:i + len(x)] += x
        sf.write(os.path.join(AUDIO, f'{seg}.wav'), track, RATE)
        durations[seg] = round(total, 2)
        print(f'{seg}: {total:.2f} s')
    json.dump(durations, open(os.path.join(AUDIO, 'durations.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
