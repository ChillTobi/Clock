/*
 * calib.c
 * Calibration of the internal RC oscillator against the signal on SYNC_IN
 *
 * PRINCIPLE
 * Timer1 runs free at F_CPU / 8 = 1 MHz (nominal). One exact second of the
 * reference must therefore be 1000000 counts:
 *   more counts  -> the oscillator is too fast  -> OSCCAL - 1
 *   fewer counts -> the oscillator is too slow  -> OSCCAL + 1
 * Reference: the 1 Hz of the DS1307, or the second marks of DCF77
 * (sync.c selects it with Calib_SetSignal()).
 *
 * SIGNAL PATH
 * SYNC_IN -> analog comparator against 1.1 V -> Timer1 input capture
 * The hardware copies the timer into ICR1 at the edge, so interrupt delays
 * don't change the result. The comparator inverts the signal.
 *
 * 32 BIT TIME STAMP
 * The timer has 16 bit and overflows every 65.5 ms. The overflow interrupt
 * counts these, the time stamp is (overflows << 16) | ICR1. A period is the
 * difference of two time stamps, correct also when they wrap around.
 *
 * CONTROL
 * Calib_Task() (main loop) averages the periods and changes OSCCAL by one
 * step at most, only outside of a tolerance band, and then skips one period,
 * which was partly measured with the old value. OSCCAL stays in its range
 * (0-127 or 128-255), because the frequency jumps between the two.
 *
 * STORED in the EEPROM, so the next start begins with a good value even without
 * a signal. To spare the EEPROM (100000 writes) it is only written if
 *   - no correction was necessary for STABLE_SECONDS,
 *   - it differs by SAVE_DIFFERENCE steps or more from the stored value,
 *   - 24 h have passed since the last write (not after a reset).
 */

#include <avr/io.h>
#include <avr/boot.h>
#include <avr/eeprom.h>
#include <util/atomic.h>
#include <stdbool.h>
#include "board.h"
#include "calib.h"

#define PERIOD_NOMINAL      (BOARD_F_CPU / 8)       /* 1000000 */
#define PERIOD_TOLERANCE    4000UL                  /* 0.4 %, more than half a step */
#define PERIOD_MIN          850000UL                /* outside: not a valid second */
#define PERIOD_MAX          1150000UL

#define STABLE_SECONDS      600         /* 10 min without a correction */
#define SAVE_DIFFERENCE     2           /* one step is normal temperature drift */
#define SAVE_PAUSE          14062500UL  /* 24 h in calls of 6.144 ms */
#define STORED_RANGE        24          /* more steps from the factory: invalid */

/* the value and its inverse: erased or half written data is detected */
typedef struct {
    uint8_t value, inverse;
} stored_t;

static stored_t EEMEM stored_eeprom;
static stored_t stored;                 /* copy of the EEPROM */
static uint16_t stable;                 /* seconds without a correction */
static uint32_t pause;                  /* calls until the next write is allowed */

/* shared with the interrupts */
static volatile uint16_t overflows; /* upper 16 bit of the time */
static volatile uint32_t period;    /* counts of the last second */
static volatile bool ready;         /* a new period is there */
static volatile uint8_t edges;      /* captured edges, wraps */

static uint8_t samples;             /* seconds to average, 0 = off */
static uint8_t collected;           /* valid periods in sum */
static uint32_t sum;
static bool skip = true;            /* the next capture is no full period */
static uint32_t second = PERIOD_NOMINAL;    /* last valid average */


/* small steps: the oscillator must not jump */
static void osccal_move_to(uint8_t target)
{
    if ((OSCCAL ^ target) & 0x80) {
        OSCCAL = target;                /* other frequency range */
        return;
    }
    while (OSCCAL < target) {
        OSCCAL++;
    }
    while (OSCCAL > target) {
        OSCCAL--;
    }
}


/* true: the stored value was written completely */
static bool stored_valid(void)
{
    return stored.inverse == (uint8_t)~stored.value;
}


/* the stored value, or the factory value if there is none or it is implausible */
static uint8_t start_value(void)
{
    uint8_t factory = boot_signature_byte_get(0x0001);
    int16_t difference;

    eeprom_read_block(&stored, &stored_eeprom, sizeof(stored));
    difference = (int16_t)stored.value - factory;

    if (stored_valid() && ((stored.value ^ factory) & 0x80) == 0 &&
        difference >= -STORED_RANGE && difference <= STORED_RANGE) {
        return stored.value;
    }
    return factory;
}


/* writes OSCCAL if the rules in the file header allow it */
static void save_if_worthwhile(void)
{
    uint8_t value = OSCCAL;
    uint8_t difference = (value > stored.value) ? value - stored.value
                                                : stored.value - value;

    if (stable < STABLE_SECONDS || pause != 0 ||
        (stored_valid() && difference < SAVE_DIFFERENCE)) {
        return;
    }
    stored.value = value;
    stored.inverse = (uint8_t)~value;
    eeprom_update_block(&stored, &stored_eeprom, sizeof(stored));
    pause = SAVE_PAUSE;
}


/* loads the stored or factory calibration and takes over Timer1. No correction
   until Calib_SetSignal() selects a source */
void Calib_Init(void)
{
    /* instead of the fixed 128 of system_init() */
    osccal_move_to(start_value());

    SYNC_IN_PORT |= SYNC_IN_MASK;       /* pull-up: SQW/OUT is open drain */

    TCCR1B = 0;
    TCCR1A = 0;
    TCNT1 = 0;
    TIFR1 = _BV(TOV1) | _BV(ICF1);
    TIMSK1 = _BV(TOIE1) | _BV(ICIE1);
    /* normal mode, noise canceler, clk / 8. Rising comparator output
       = falling edge at SYNC_IN, see Calib_SetSignal() */
    TCCR1B = _BV(ICNC1) | _BV(ICES1) | _BV(CS11);
}


/* Timer1 overflow interrupt */
void Calib_Overflow(void)
{
    overflows++;
}


/* Timer1 capture interrupt, capture: ICR1 at the edge */
void Calib_Capture(uint16_t capture)
{
    static uint32_t last;
    uint16_t high = overflows;
    uint32_t now;

    /* an overflow just before the capture is still pending */
    if ((TIFR1 & _BV(TOV1)) && capture < 0x8000) {
        high++;
    }
    now = ((uint32_t)high << 16) | capture;
    period = now - last;
    last = now;
    ready = true;
    edges++;
}


/* the same 32 bit time as in Calib_Capture(), for the main loop */
uint32_t Calib_GetTime(void)
{
    uint16_t high, low;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        low = TCNT1;
        high = overflows;
        if ((TIFR1 & _BV(TOV1)) && low < 0x8000) {
            high++;                     /* its interrupt is still pending */
        }
    }
    return ((uint32_t)high << 16) | low;
}


uint32_t Calib_GetSecond(void)
{
    return second;
}


uint8_t Calib_GetEdges(void)
{
    return edges;
}


/* selects the capture edge and the number of seconds per correction
   (0 = off), and starts the measurement again */
void Calib_SetSignal(uint8_t new_samples, bool rising)
{
    /* the comparator inverts: ICES1 = 1 is the falling edge at SYNC_IN */
    if (rising) {
        TCCR1B &= (uint8_t)~_BV(ICES1);
    } else {
        TCCR1B |= _BV(ICES1);
    }
    TIFR1 = _BV(ICF1);                  /* the change can set the flag */

    samples = new_samples;
    collected = 0;
    sum = 0;
    skip = true;
    ready = false;
    stable = 0;
}


/* after a sleep: Timer1 has stood still, the next capture is no full period */
void Calib_Restart(void)
{
    collected = 0;
    sum = 0;
    skip = true;
    ready = false;
}


/* invalid periods (noise, minute mark of DCF77) are left out of the average */
void Calib_Task(void)
{
    uint32_t measured;
    uint8_t range;

    if (pause != 0) {
        pause--;
    }
    if (!ready) {
        return;
    }
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        measured = period;
        ready = false;
    }

    if (skip) {                         /* also the second with the last change */
        skip = false;
        return;
    }
    if (samples == 0 || measured < PERIOD_MIN || measured > PERIOD_MAX) {
        return;
    }

    sum += measured;
    if (++collected < samples) {
        return;
    }
    measured = sum / collected;
    second = measured;
    sum = 0;
    collected = 0;

    range = OSCCAL & 0x80;              /* never cross 127 / 128 */

    if (measured > PERIOD_NOMINAL + PERIOD_TOLERANCE) {
        stable = 0;
        if (OSCCAL > range) {
            OSCCAL--;
            skip = true;
        }
    } else if (measured < PERIOD_NOMINAL - PERIOD_TOLERANCE) {
        stable = 0;
        if (OSCCAL < (range | 0x7F)) {
            OSCCAL++;
            skip = true;
        }
    } else {
        if (stable < STABLE_SECONDS) {
            stable += samples;
        }
        save_if_worthwhile();
    }
}
