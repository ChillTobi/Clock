/*
 * sound_isr.h
 * The interrupt part of the sound (see sound.c), built directly into the Timer0
 * interrupt in timer.c, for the same reason as display_isr.h.
 *
 * Only for timer.c and sound.c.
 */

#ifndef SOUND_ISR_H_
#define SOUND_ISR_H_

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdbool.h>
#include <stdint.h>

#define SINE_LENGTH     2048

/* range of the PWM at full volume: away from 0 and 255, so nothing clips. Every
   volume and also a pause has the same centre */
#define SINE_MIN        3
#define SINE_MAX        252
#define SOUND_CENTRE    127

/* one period of a sine, in flash: SINE_MIN ... SINE_MAX minus SOUND_CENTRE,
   so -124 ... 125 */
extern const int8_t sound_sine[SINE_LENGTH] PROGMEM;

/* written by sound.c */
extern volatile bool sound_playing;
extern volatile bool sound_noise;
extern volatile __uint24 sound_phase_step;  /* stays during a pause, for the release */
extern volatile uint8_t sound_volume;       /* amplitude to reach, 0 = pause */
extern volatile uint8_t sound_envelope;     /* present amplitude, follows it */

/* shape of the envelope, only changed while nothing plays */
extern volatile bool sound_bell;            /* release falls like a bell */
extern volatile uint8_t sound_attack;       /* samples per step up */
extern volatile uint8_t sound_release;      /* samples per step down */

/* PWM value of silence. It moves by one per sample to its goal (4 ms), a jump
   between 0 and SOUND_CENTRE would be a loud click at the start and the end */
extern volatile uint8_t sound_centre;
extern volatile uint8_t sound_centre_goal;  /* SOUND_CENTRE, or 0 for the end */


/* one output sample. Keep it short: it runs every 256 clock cycles together
   with the display */
static inline __attribute__((always_inline)) void Sound_Sample(void)
{
    static __uint24 phase;              /* 24 bit: a type of avr-gcc */
    static uint16_t shift = 1;
    static uint8_t filtered;
    static uint8_t wait;
    uint8_t amplitude, goal, centre;
    int16_t sample;                     /* around 0, 256 = one PWM step */

    if (!sound_playing) {
        return;
    }

    centre = sound_centre;
    goal = sound_centre_goal;
    if (centre != goal) {
        centre += (centre < goal) ? 1 : -1;
        sound_centre = centre;
    }

    /* soft attack and release, without clicks */
    amplitude = sound_envelope;
    goal = sound_volume;
    if (amplitude < goal) {
        if (++wait >= sound_attack) {
            wait = 0;
            sound_envelope = ++amplitude;
        }
    } else if (amplitude > goal) {
        if (++wait >= sound_release) {
            wait = 0;
            amplitude -= sound_bell
                         ? (uint8_t)(((uint8_t)(amplitude - goal) >> 5) + 1) : 1;
            sound_envelope = amplitude;
        }
    }

    if (sound_noise) {
        /* linear feedback shift register, then a low pass */
        shift = (shift >> 1) ^ ((shift & 1) ? 0xB400 : 0);
        filtered = (uint8_t)((filtered * 3u + (uint8_t)shift) >> 2);
        sample = (int8_t)(filtered - 128) * amplitude;
    } else {
        uint16_t index;

        phase += sound_phase_step;
        /* upper 11 bit; via the upper word, a 24 bit shift by 13 is slow */
        index = (uint16_t)(phase >> 8) >> 5;
        sample = (int8_t)pgm_read_byte(&sound_sine[index]) * amplitude;
    }

    /* + 128: rounded. The sum can't leave 0 ... 255 */
    OCR0A = (uint8_t)(centre + (uint8_t)((uint16_t)(sample + 128) >> 8));
}

#endif /* SOUND_ISR_H_ */
