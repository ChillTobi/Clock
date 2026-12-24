/*
 * sound.c
 * Two levels, like the display:
 *   Sound_Sample() (31.25 kHz) makes the wave form: a sine by DDS, or
 *                  filtered noise (water). The PWM duty is the sample.
 *   Sound_Task()   (every 6 ms) plays the "score": frequency and volume.
 *
 * DDS (direct digital synthesis)
 * A 32 bit phase accumulator is increased by phase_step with every sample, one
 * overflow is one period of the tone:
 *   f = phase_step * 31250 Hz / 2^32        resolution 0.0000073 Hz
 * The upper 11 bits of the phase address the sine table with 2048 entries.
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>
#include <stdbool.h>
#include <stdint.h>
#include "board.h"
#include "sound.h"

/* phase step per sample for a frequency in Hz */
#define HZ(f)           ((uint32_t)((f) * 4294967296ULL / 31250UL))

/* one period of a sine, 1 ... 255 around 128, in flash (2 KB). The compiler
   calculates the values, no math library is linked */
#define SINE_LENGTH     2048
#define SINE(i)         ((uint8_t)(128.5 + 127.0 * \
                         __builtin_sin((i) * (6.283185307179586 / SINE_LENGTH))))
#define SINE_4(i)       SINE(i), SINE((i) + 1), SINE((i) + 2), SINE((i) + 3)
#define SINE_16(i)      SINE_4(i), SINE_4((i) + 4), SINE_4((i) + 8), SINE_4((i) + 12)
#define SINE_64(i)      SINE_16(i), SINE_16((i) + 16), SINE_16((i) + 32), \
                        SINE_16((i) + 48)
#define SINE_256(i)     SINE_64(i), SINE_64((i) + 64), SINE_64((i) + 128), \
                        SINE_64((i) + 192)
#define SINE_1024(i)    SINE_256(i), SINE_256((i) + 256), SINE_256((i) + 512), \
                        SINE_256((i) + 768)

static const uint8_t sine_table[SINE_LENGTH] PROGMEM = {
    SINE_1024(0), SINE_1024(1024)
};

/* shared with the interrupt */
static volatile bool playing;
static volatile bool noise;
static volatile uint32_t phase_step;    /* stays during a pause, for the release */
static volatile uint8_t volume;         /* amplitude to reach, 0 = pause */
static volatile uint8_t envelope;       /* present amplitude, follows volume */

/* shape of the envelope, only changed while nothing plays */
static volatile bool bell;              /* release falls like a bell */
static volatile uint8_t attack_samples = 1;     /* samples per step up */
static volatile uint8_t release_samples = 1;    /* samples per step down */

static uint8_t current;
static uint16_t ticks;                  /* time within the pattern */
static uint8_t gain;                    /* present loudness, 255 = full */
static uint8_t position;                /* present volume step 1 ... 32 */
static uint8_t target;                  /* chosen volume step */
static uint8_t fade_count;
static uint8_t note;                    /* index in the melody */

/* Ode to Joy (Beethoven): frequency and length in eighths. The whole theme,
   four phrases A A' B A' of 4 bars each, 31 s */
typedef struct {
    uint32_t step;
    uint8_t length;
} note_t;

#define G4  HZ(392)
#define C5  HZ(523)
#define D5  HZ(587)
#define E5  HZ(659)
#define F5  HZ(698)
#define G5  HZ(784)

static const note_t melody[] PROGMEM = {
    /* A */
    {E5, 2}, {E5, 2}, {F5, 2}, {G5, 2}, {G5, 2}, {F5, 2}, {E5, 2}, {D5, 2},
    {C5, 2}, {C5, 2}, {D5, 2}, {E5, 2}, {E5, 3}, {D5, 1}, {D5, 4},
    {E5, 2}, {E5, 2}, {F5, 2}, {G5, 2}, {G5, 2}, {F5, 2}, {E5, 2}, {D5, 2},
    {C5, 2}, {C5, 2}, {D5, 2}, {E5, 2}, {D5, 3}, {C5, 1}, {C5, 4},
    /* B */
    {D5, 2}, {D5, 2}, {E5, 2}, {C5, 2},
    {D5, 2}, {E5, 1}, {F5, 1}, {E5, 2}, {C5, 2},
    {D5, 2}, {E5, 1}, {F5, 1}, {E5, 2}, {D5, 2},
    {C5, 2}, {D5, 2}, {G4, 4},
    /* A' */
    {E5, 2}, {E5, 2}, {F5, 2}, {G5, 2}, {G5, 2}, {F5, 2}, {E5, 2}, {D5, 2},
    {C5, 2}, {C5, 2}, {D5, 2}, {E5, 2}, {D5, 3}, {C5, 1}, {C5, 4}
};

#define NOTES           (sizeof(melody) / sizeof(melody[0]))
#define EIGHTH          40              /* ticks, 250 ms */

/* Ode to Joy sounds like a bell: a short strike, then the note rings out.
   The release is exponential: every BELL_RELEASE samples 1/32 of the rest */
#define BELL_STRIKE     4               /* ticks, 25 ms */
#define BELL_ATTACK     2               /* samples per step: 16 ms */
#define BELL_RELEASE    150             /* 4.8 ms: falls to 1/e in 150 ms */
#define FADE_STEP       160             /* ticks per volume step while fading, max. 255 */
#define FADE_START      10              /* first volume step of the fade */


/* pseudo random numbers (16 bit xorshift) */
static uint16_t random16(void)
{
    static uint16_t x = 0xACE1;

    x ^= x << 7;
    x ^= x >> 9;
    x ^= x << 8;
    return x;
}


/* level: loudness within the sound, scaled by the volume */
static void set_tone(uint32_t step, uint8_t level)
{
    level = (uint8_t)(((uint16_t)level * (gain + 1u)) >> 8);

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (step != 0) {            /* a pause keeps the tone while it dies */
            phase_step = step;
        }
        volume = level;
    }
}


/* volume steps 1 ... 32 -> gain, logarithmic with 1.5 dB per step (46.5 dB):
   255 * 10 ^ (-(32 - step) * 1.5 / 20), written out, so no math library is
   needed. The lowest steps repeat: 8 bit can't resolve them */
static const uint8_t gain_table[SOUND_VOLUME_MAX] PROGMEM = {
      1,   1,   2,   2,   2,   3,   3,   4,   5,   6,   7,   8,  10,  11,  14,  16,
     19,  23,  27,  32,  38,  45,  54,  64,  76,  90, 108, 128, 152, 181, 215, 255
};


/* 1 ... SOUND_VOLUME_MAX, for a value outside from the RTC RAM */
static uint8_t limit_volume(uint8_t steps)
{
    if (steps < 1) {
        return 1;
    }
    return (steps > SOUND_VOLUME_MAX) ? SOUND_VOLUME_MAX : steps;
}


static void set_position(uint8_t step)
{
    position = step;
    gain = pgm_read_byte(&gain_table[step - 1]);
}


void Sound_SetVolume(unsigned char steps)
{
    target = limit_volume(steps);
    set_position(target);           /* at once, a running fade ends */
}


void Sound_Play(unsigned char sound, unsigned char fade, unsigned char steps)
{
    playing = false;                    /* the interrupt stays out */
    current = sound;
    ticks = 0;
    note = 0;
    target = limit_volume(steps);
    /* fading starts at FADE_START, below it is hardly audible */
    set_position((fade && target > FADE_START) ? FADE_START : target);
    fade_count = 0;
    noise = (sound == SOUND_WATER);
    set_tone(0, 0);
    envelope = 0;                       /* every sound starts softly */
    bell = (sound == SOUND_JOY);
    attack_samples = bell ? BELL_ATTACK : 1;
    release_samples = bell ? BELL_RELEASE : 1;

    OCR0A = 0;
    TCCR0A |= _BV(COM0A1);
    playing = true;
}


void Sound_Stop(void)
{
    playing = false;
    TCCR0A &= (uint8_t)~_BV(COM0A1);
    PWM_OUT_PORT &= (uint8_t)~PWM_OUT_MASK;
}


/* 4 short beeps and a pause */
static void task_beep(void)
{
    bool on = ticks < 128 && (ticks % 32) < 16;

    set_tone(on ? HZ(2000) : 0, on ? 255 : 0);
    if (++ticks >= 200) {
        ticks = 0;
    }
}


/* three rising chirps, later two falling ones */
static void task_birds(void)
{
    uint32_t step = 0;
    uint8_t part = ticks % 18;

    if (ticks < 54 && part < 12) {
        step = HZ(2500) + part * HZ(170);
    } else if (ticks >= 110 && ticks < 146 && part < 10) {
        step = HZ(4200) - part * HZ(150);
    }
    set_tone(step, step ? 255 : 0);
    if (++ticks >= 230) {
        ticks = 0;
    }
}


/* noise with a volume which changes at random: like a small stream */
static void task_water(void)
{
    if ((++ticks % 6) == 0) {
        set_tone(0, (uint8_t)(40 + (random16() & 0x7F)));
    }
}


static void task_joy(void)
{
    uint16_t length = pgm_read_byte(&melody[note].length) * EIGHTH;
    bool on = ticks < BELL_STRIKE;      /* then the envelope lets it ring */

    set_tone(on ? pgm_read_dword(&melody[note].step) : 0, on ? 255 : 0);

    if (++ticks >= length) {
        ticks = 0;
        if (++note >= NOTES) {
            note = 0;
        }
    }
}


void Sound_Task(void)
{
    if (!playing) {
        return;
    }

    /* fading: 1.5 dB about every second, 22 s for the full volume */
    if (position < target && ++fade_count >= FADE_STEP) {
        fade_count = 0;
        set_position(position + 1);
    }

    switch (current) {
    case SOUND_BIRDS:
        task_birds();
        break;
    case SOUND_WATER:
        task_water();
        break;
    case SOUND_JOY:
        task_joy();
        break;
    default:
        task_beep();
        break;
    }
}


/* keep it short: it runs every 256 clock cycles together with the display */
void Sound_Sample(void)
{
    static uint32_t phase;
    static uint16_t shift = 1;
    static uint8_t filtered;
    static uint8_t wait;
    uint8_t amplitude, goal;

    if (!playing) {
        return;
    }

    /* soft attack and release, without clicks */
    amplitude = envelope;
    goal = volume;
    if (amplitude < goal) {
        if (++wait >= attack_samples) {
            wait = 0;
            envelope = ++amplitude;
        }
    } else if (amplitude > goal) {
        if (++wait >= release_samples) {
            wait = 0;
            amplitude -= bell ? (uint8_t)(((uint8_t)(amplitude - goal) >> 5) + 1) : 1;
            envelope = amplitude;
        }
    }

    if (noise) {
        /* linear feedback shift register, then a low pass */
        shift = (shift >> 1) ^ ((shift & 1) ? 0xB400 : 0);
        filtered = (uint8_t)((filtered * 3u + (uint8_t)shift) >> 2);
        OCR0A = (uint8_t)(((uint16_t)filtered * amplitude + 128) >> 8);
    } else {
        uint16_t index;

        phase += phase_step;
        /* upper 11 bit; via the upper word, a 32 bit shift by 21 is slow */
        index = (uint16_t)(phase >> 16) >> 5;
        /* rounded: without it the lowest volume steps would be silent */
        OCR0A = (uint8_t)(((uint16_t)pgm_read_byte(&sine_table[index]) *
                           amplitude + 128) >> 8);
    }
}
