/*
 * sound.c
 * Two levels, like the display:
 *   Sound_Sample() (31.25 kHz) makes the wave form: a sine by DDS, or
 *                  filtered noise (water). The PWM duty is the sample.
 *                  It is in sound_isr.h, as a part of the Timer0 interrupt.
 *   Sound_Task()   (every 6 ms) plays the "score": frequency and volume.
 *
 * DDS (direct digital synthesis)
 * A 24 bit phase accumulator is increased by sound_phase_step with every sample, one
 * overflow is one period of the tone:
 *   f = sound_phase_step * 31250 Hz / 2^24        resolution 0.0019 Hz
 * 24 bit need fewer registers than 32, which the interrupt would have to save.
 * The upper 11 bits of the phase address the sine table with 2048 entries.
 * At full volume the PWM goes from 3 to 252 (sound_isr.h), so the sine does not
 * clip. The centre is 127 at every volume and in the pauses. At the start and the
 * end it moves slowly between 0 and 127, see Sound_Stop().
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>
#include <stdbool.h>
#include <stdint.h>
#include "board.h"
#include "sound.h"
#include "sound_isr.h"

/* phase step per sample for a frequency in Hz, rounded */
#define HZ(f)           ((__uint24)(((f) * 16777216ULL + 15625) / 31250))

/* one period of a sine, 3 ... 252 minus the centre 127, in flash (2 KB). The
   compiler calculates the values (+ 0.5: rounded), no math library is linked */
#define SINE(i)         ((int8_t)((int)((SINE_MAX + SINE_MIN) / 2.0 + 0.5 + \
                         (SINE_MAX - SINE_MIN) / 2.0 * \
                         __builtin_sin((i) * (6.283185307179586 / SINE_LENGTH))) \
                         - SOUND_CENTRE))
#define SINE_4(i)       SINE(i), SINE((i) + 1), SINE((i) + 2), SINE((i) + 3)
#define SINE_16(i)      SINE_4(i), SINE_4((i) + 4), SINE_4((i) + 8), SINE_4((i) + 12)
#define SINE_64(i)      SINE_16(i), SINE_16((i) + 16), SINE_16((i) + 32), \
                        SINE_16((i) + 48)
#define SINE_256(i)     SINE_64(i), SINE_64((i) + 64), SINE_64((i) + 128), \
                        SINE_64((i) + 192)
#define SINE_1024(i)    SINE_256(i), SINE_256((i) + 256), SINE_256((i) + 512), \
                        SINE_256((i) + 768)

const int8_t sound_sine[SINE_LENGTH] PROGMEM = {
    SINE_1024(0), SINE_1024(1024)
};

/* shared with the interrupt, explained in sound_isr.h */
volatile bool sound_playing;
volatile bool sound_noise;
volatile __uint24 sound_phase_step;
volatile uint8_t sound_volume;
volatile uint8_t sound_envelope;
volatile bool sound_bell;
volatile uint8_t sound_attack = 1;
volatile uint8_t sound_release = 1;
volatile uint8_t sound_centre;
volatile uint8_t sound_centre_goal;

static bool stopping;                   /* Sound_Stop() was called, dying away */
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
    __uint24 step;                      /* must be the first, see task_joy() */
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
static void set_tone(__uint24 step, uint8_t level)
{
    level = (uint8_t)(((uint16_t)level * (gain + 1u)) >> 8);

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (step != 0) {            /* a pause keeps the tone while it dies */
            sound_phase_step = step;
        }
        sound_volume = level;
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
    sound_playing = false;              /* the interrupt stays out */
    stopping = false;
    current = sound;
    ticks = 0;
    note = 0;
    target = limit_volume(steps);
    /* fading starts at FADE_START, below it is hardly audible */
    set_position((fade && target > FADE_START) ? FADE_START : target);
    fade_count = 0;
    sound_noise = (sound == SOUND_WATER);
    set_tone(0, 0);
    sound_envelope = 0;                 /* every sound starts softly */
    sound_bell = (sound == SOUND_JOY);
    sound_attack = (sound == SOUND_JOY) ? BELL_ATTACK : 1;
    sound_release = (sound == SOUND_JOY) ? BELL_RELEASE : 1;

    sound_centre_goal = SOUND_CENTRE;
    OCR0A = sound_centre;               /* 0, or 127 if a sound was playing */
    TCCR0A |= _BV(COM0A1);
    sound_playing = true;
}


/* only starts the end, Sound_Task() does the rest within about 25 ms: first the
   tone dies away, then the centre goes down to 0, then the PWM is switched off */
void Sound_Stop(void)
{
    if (!sound_playing) {
        Sound_Off();
        return;
    }
    stopping = true;
    sound_bell = false;
    sound_release = 1;
    sound_volume = 0;
}


void Sound_Off(void)
{
    sound_playing = false;
    stopping = false;
    sound_centre = 0;
    TCCR0A &= (uint8_t)~_BV(COM0A1);
    PWM_OUT_PORT &= (uint8_t)~PWM_OUT_MASK;
}


bool Sound_IsActive(void)
{
    return sound_playing;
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
    __uint24 step = 0;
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

    /* reads step and length together, the cast drops the length */
    set_tone(on ? (__uint24)pgm_read_dword(&melody[note]) : 0, on ? 255 : 0);

    if (++ticks >= length) {
        ticks = 0;
        if (++note >= NOTES) {
            note = 0;
        }
    }
}


void Sound_Task(void)
{
    if (!sound_playing) {
        return;
    }

    if (stopping) {
        if (sound_envelope == 0) {
            sound_centre_goal = 0;
            if (sound_centre == 0) {
                Sound_Off();
            }
        }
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


/* Sound_Sample(), the interrupt part: see sound_isr.h */
