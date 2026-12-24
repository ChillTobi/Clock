/*
 * sync.c
 * Detects what is connected to SYNC_IN and distributes the signal
 *
 * DETECTION
 * The two possible signals differ in how long the pin stays on one level:
 *
 * RTC 1 Hz  ##########__________##########__________
 *           | 500 ms | 500 ms  |
 * DCF77     ##________________####______________##__
 *           |100|   900 ms    |200|   800 ms   |
 *
 *   400 ... 600 ms   -> 1 Hz square wave of the DS1307
 *    40 ... 260 ms   -> DCF77 pulse; its level (high or low, depending on
 *                       the receiver module) is remembered
 *   other durations  -> ignored (pauses of DCF77, noise)
 * VOTES matching durations in a row select the source. 3 s without a change
 * of the level: no signal.
 *
 * SAMPLING
 * The pin is not handled by an interrupt: Sync_Task() reads the comparator
 * every 6.144 ms, the durations are counted in these calls. A new level
 * counts after STABLE equal samples, shorter spikes disappear. The accuracy
 * of a few ms is enough here, the exact time measurement for the calibration
 * is done by the Timer1 capture.
 *
 * OUTPUT
 *   calib.c   which edge starts a second and how many seconds to average
 *   dcf77.c   start and end of each pulse, only for DCF77
 */

#include <stdbool.h>
#include <stdint.h>
#include "comparator.h"
#include "calib.h"
#include "dcf77.h"
#include "sync.h"

/* durations in calls of 6.144 ms; TICKS(): ms -> calls, TO_MS(): calls -> ms */
#define TICKS(ms)       ((uint16_t)((ms) * 1000UL / 6144UL))
#define TO_MS(ticks)    ((uint16_t)((ticks) * 6144UL / 1000UL))

#define STABLE          3           /* samples: suppresses spikes */
#define VOTES           3           /* equal durations to change the source */
#define LOST            TICKS(3000) /* no change: signal lost */
#define LONGEST         TICKS(5000) /* the counters stop here, no overflow */

#define DCF_AVERAGE     16          /* seconds per calibration value */

static sync_source_t source = SYNC_NONE;
static bool dcf_level;              /* level of a DCF77 pulse */


/* does nothing if the source stays the same, otherwise restarts
   the decoder and the calibration */
static void set_source(sync_source_t new_source, bool level)
{
    if (new_source == source &&
        (new_source != SYNC_DCF77 || level == dcf_level)) {
        return;
    }
    source = new_source;
    dcf_level = level;
    Dcf77_Reset();

    if (source == SYNC_RTC_1HZ) {
        Calib_SetSignal(1, false);              /* falling edge */
    } else if (source == SYNC_DCF77) {
        Calib_SetSignal(DCF_AVERAGE, level);    /* start of the pulse */
    } else {
        Calib_SetSignal(0, false);              /* off */
    }
}


/* one finished high or low phase: VOTES matching ones in a row select the
   source. Other durations don't count and don't reset the votes */
static void detect(bool level, uint16_t ticks)
{
    static sync_source_t candidate;
    static bool candidate_level;
    static uint8_t votes;
    sync_source_t found;

    if (ticks >= TICKS(40) && ticks <= TICKS(260)) {
        found = SYNC_DCF77;
    } else if (ticks >= TICKS(400) && ticks <= TICKS(600)) {
        found = SYNC_RTC_1HZ;
        level = false;
    } else {
        return;                                 /* the pause of DCF77, noise */
    }

    if (found != candidate || level != candidate_level) {
        candidate = found;
        candidate_level = level;
        votes = 0;
    }
    if (votes < VOTES) {
        votes++;
    }
    if (votes == VOTES) {
        set_source(found, level);       /* also again after a lost signal */
    }
}


/* one sample: measures the levels, detects a lost signal (LOST) */
void Sync_Task(void)
{
    static bool level;                  /* accepted level of the pin */
    static uint8_t differs;             /* samples with the other level */
    static uint16_t duration;           /* of the present level */
    static uint16_t since_pulse;        /* since the last DCF77 pulse began */
    bool input = !comparator_output();  /* (+) is the bandgap: inverted */

    if (duration < LONGEST) {
        duration++;
    }
    if (since_pulse < LONGEST) {
        since_pulse++;
    }

    if (input == level) {
        differs = 0;
        if (duration >= LOST) {
            set_source(SYNC_NONE, false);
        }
        return;
    }
    if (++differs < STABLE) {
        return;
    }
    differs = 0;

    /* the level has changed: classify the phase which just ended */
    detect(level, duration);

    if (source == SYNC_DCF77) {
        if (input == dcf_level) {
            Dcf77_PulseStart(TO_MS(since_pulse));
            since_pulse = 0;
        } else {
            Dcf77_PulseEnd(TO_MS(duration));
        }
    }

    level = input;
    duration = 0;
}


/* the detected source, for the SYNC LEDs */
sync_source_t Sync_GetSource(void)
{
    return source;
}
