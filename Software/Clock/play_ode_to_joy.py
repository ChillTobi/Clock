"""Plays Ode to Joy on the PC as the clock firmware (sound.c) makes it.

Python 3, standard library only. Writes ode_to_joy.wav next to this script and
plays it (Windows).

    python play_ode_to_joy.py
    python play_ode_to_joy.py --volume 24 --fade
    python play_ode_to_joy.py --plain          (without the bell envelope)

The numbers are copied from sound.c: change them in both files.
The speaker and amplifier are not simulated, the clock will sound different.
"""

import argparse
import math
import os
import struct
import wave

SAMPLE_RATE = 31250
TICK_SAMPLES = 192              # Sound_Task() every 6.144 ms

EIGHTH = 40                     # ticks
BELL_STRIKE = 4
BELL_ATTACK = 2
BELL_RELEASE = 150
FADE_STEP = 160
FADE_START = 10
SINE_MIN, SINE_MAX = 3, 252     # sound_isr.h
CENTRE = 127

GAIN = [1, 1, 2, 2, 2, 3, 3, 4, 5, 6, 7, 8, 10, 11, 14, 16,
        19, 23, 27, 32, 38, 45, 54, 64, 76, 90, 108, 128, 152, 181, 215, 255]

SINE = [int((SINE_MAX + SINE_MIN) / 2 + 0.5 +
            (SINE_MAX - SINE_MIN) / 2 * math.sin(i * 2 * math.pi / 2048))
        for i in range(2048)]

G4, C5, D5, E5, F5, G5 = ((f * 2 ** 24 + SAMPLE_RATE // 2) // SAMPLE_RATE
 for f in (392, 523, 587, 659, 698, 784))

MELODY = [
    (E5, 2), (E5, 2), (F5, 2), (G5, 2), (G5, 2), (F5, 2), (E5, 2), (D5, 2),
    (C5, 2), (C5, 2), (D5, 2), (E5, 2), (E5, 3), (D5, 1), (D5, 4),
    (E5, 2), (E5, 2), (F5, 2), (G5, 2), (G5, 2), (F5, 2), (E5, 2), (D5, 2),
    (C5, 2), (C5, 2), (D5, 2), (E5, 2), (D5, 3), (C5, 1), (C5, 4),
    # B
    (D5, 2), (D5, 2), (E5, 2), (C5, 2),
    (D5, 2), (E5, 1), (F5, 1), (E5, 2), (C5, 2),
    (D5, 2), (E5, 1), (F5, 1), (E5, 2), (D5, 2),
    (C5, 2), (D5, 2), (G4, 4),
    # A'
    (E5, 2), (E5, 2), (F5, 2), (G5, 2), (G5, 2), (F5, 2), (E5, 2), (D5, 2),
    (C5, 2), (C5, 2), (D5, 2), (E5, 2), (D5, 3), (C5, 1), (C5, 4),
]


def synthesize(volume, fade, plain, seconds):
    """Returns the PWM duty (3 ... 252, around 127) of every sample."""
    position = FADE_START if fade and volume > FADE_START else volume
    fade_count = ticks = note = 0
    phase = phase_step = level = envelope = wait = 0
    attack = 1 if plain else BELL_ATTACK
    release = 1 if plain else BELL_RELEASE
    output = []

    for sample in range(int(seconds * SAMPLE_RATE)):
        if sample % TICK_SAMPLES == 0:                  # Sound_Task()
            if position < volume:
                fade_count += 1
                if fade_count >= FADE_STEP:
                    fade_count = 0
                    position += 1
            step, length = MELODY[note]
            length *= EIGHTH
            on = ticks + 5 < length if plain else ticks < BELL_STRIKE
            if on:
                phase_step = step
            level = (255 * (GAIN[position - 1] + 1)) >> 8 if on else 0
            ticks += 1
            if ticks >= length:
                ticks = 0
                note = (note + 1) % len(MELODY)

        if envelope < level:                            # Sound_Sample()
            wait += 1
            if wait >= attack:
                wait = 0
                envelope += 1
        elif envelope > level:
            wait += 1
            if wait >= release:
                wait = 0
                envelope -= 1 if plain else ((envelope - level) >> 5) + 1
        phase = (phase + phase_step) & 0xFFFFFF
        output.append(CENTRE + (((SINE[phase >> 13] - CENTRE) * envelope + 128) >> 8))

    return output


def write_wav(path, duty):
    """16 bit mono; the DC part of the PWM is removed, like by a capacitor."""
    frames = bytearray()
    last_input = CENTRE         # the clock moves there slowly before it starts
    last_output = 0.0
    for value in duty:
        last_output = value - last_input + 0.995 * last_output
        last_input = value
        frames += struct.pack('<h', max(-32768, min(32767, int(last_output * 200))))

    with wave.open(path, 'wb') as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(SAMPLE_RATE)
        file.writeframes(bytes(frames))


def main():
    parser = argparse.ArgumentParser(description='Ode to Joy as the clock plays it')
    parser.add_argument('--volume', type=int, default=32, choices=range(1, 33),
                        metavar='1..32')
    parser.add_argument('--fade', action='store_true', help='fade in like an alarm')
    parser.add_argument('--plain', action='store_true', help='without the bell envelope')
    parser.add_argument('--seconds', type=float, default=32.0)
    args = parser.parse_args()

    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ode_to_joy.wav')
    write_wav(path, synthesize(args.volume, args.fade, args.plain, args.seconds))
    print('written:', path)

    try:
        import winsound
    except ImportError:
        print('open the file with any audio player')
    else:
        winsound.PlaySound(path, winsound.SND_FILENAME)


if __name__ == '__main__':
    main()
