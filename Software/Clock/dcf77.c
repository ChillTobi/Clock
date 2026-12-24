/*
 * dcf77.c
 * Decoder of the DCF77 time signal, fed with pulses by sync.c
 *
 * THE SIGNAL
 * The transmitter lowers its carrier once per second; the receiver module
 * turns this into a pulse. The length of the pulse is one bit:
 *   100 ms = 0, 200 ms = 1
 * In second 59 there is no pulse. So the time between two pulse starts is
 * 1 s, except once a minute, where it is 2 s: the "minute mark". The pulse
 * after this gap is second 0, bit 0.
 *
 * second  |  57  |  58  |  59  |   0  |   1  |
 * signal  _#_____##___________ _#_____#______
 *                               ^ minute mark
 *
 * THE TELEGRAM (59 bits, one minute)
 *   0       start of minute, always 0
 *   1-19    weather data, call bit, time zone, announcements (not used)
 *   20      start of the time, always 1
 *   21-27   minute     28  even parity over 21-28
 *   29-34   hour       35  even parity over 29-35
 *   36-41   day of the month
 *   42-44   weekday (1 = Monday)
 *   45-49   month
 *   50-57   year 00-99
 *   58      even parity over 36-58
 * The numbers are BCD, lowest bit first, weights 1 2 4 8 10 20 40 80.
 * Example minute, bits 21-27 = 1 0 0 1 1 0 0: 1 + 8 + 10 = 19
 *
 * DECODING
 * 1. Dcf77_PulseStart() checks the gap: 2 s ends the minute, 1 s is normal,
 *    anything else is noise and discards the running telegram.
 * 2. Dcf77_PulseEnd() turns the pulse width into the next bit.
 * 3. At the minute mark the telegram must have exactly 59 bits, correct
 *    fixed bits, parity and value ranges.
 * 4. It holds the time (CET / CEST) of the minute that starts just now.
 *    Parity misses double errors, therefore the RTC is only set if this
 *    telegram is exactly one minute after the previous one.
 * So the first update takes at least two complete, undisturbed minutes.
 * A minute with a leap second has 60 bits and is skipped.
 */

#include <stdbool.h>
#include "rtc.h"
#include "ui.h"
#include "dcf77.h"

#define BITS            59
#define INVALID         0xFF        /* wait for the next minute mark */

static uint8_t bits[BITS];          /* the telegram of the running minute */
static uint8_t count = INVALID;     /* number of bits received */
static rtc_time_t previous;         /* last good telegram, for the comparison */
static bool have_previous;
static bool received;               /* the RTC was set from this signal */


/* called when the source on SYNC_IN changes: drop everything received */
void Dcf77_Reset(void)
{
    count = INVALID;
    have_previous = false;
    received = false;
}


bool Dcf77_IsReceived(void)
{
    return received;
}


/* a BCD number of the telegram, lowest bit first */
static uint8_t bcd_bits(uint8_t first, uint8_t length)
{
    static const uint8_t weight[8] = { 1, 2, 4, 8, 10, 20, 40, 80 };
    uint8_t value = 0;
    uint8_t i;

    for (i = 0; i < length; i++) {
        if (bits[first + i]) {
            value += weight[i];
        }
    }
    return value;
}


/* even parity, the parity bit included */
static bool parity_ok(uint8_t first, uint8_t last)
{
    uint8_t ones = 0;
    uint8_t i;

    for (i = first; i <= last; i++) {
        ones ^= bits[i];
    }
    return ones == 0;
}


/* telegram -> time; false if a fixed bit, parity or range is wrong */
static bool decode(rtc_time_t *t)
{
    if (bits[0] != 0 || bits[20] != 1 ||
        !parity_ok(21, 28) || !parity_ok(29, 35) || !parity_ok(36, 58)) {
        return false;
    }
    t->sec = 0;
    t->min = bcd_bits(21, 7);
    t->hour = bcd_bits(29, 6);
    t->day = bcd_bits(36, 6);
    t->wday = bcd_bits(42, 3);
    t->month = bcd_bits(45, 5);
    t->year = 2000 + bcd_bits(50, 8);

    return t->min < 60 && t->hour < 24 && t->day >= 1 && t->day <= 31 &&
           t->month >= 1 && t->month <= 12 && t->year <= 2099;
}


/* is t one minute after the previous telegram? */
static bool follows(const rtc_time_t *t)
{
    uint16_t now = t->hour * 60u + t->min;
    uint16_t last = previous.hour * 60u + previous.min;

    if (now != (last + 1) % 1440u) {
        return false;
    }
    return now == 0 || (t->day == previous.day && t->month == previous.month &&
                        t->year == previous.year);
}


/* a new minute starts: check the collected telegram and set the RTC */
static void minute_mark(void)
{
    rtc_time_t t;

    if (count != BITS || !decode(&t)) {
        have_previous = false;
        return;
    }
    if (have_previous && follows(&t) && !Ui_IsSetting()) {
        if (rtc_set(&t) == 0) {         /* this is second 0 of that minute */
            received = true;
        }
    }
    previous = t;
    have_previous = true;
}


/*
 * A pulse begins: find the position in the minute.
 * gap: ms since the previous pulse began
 *   1500 ... 2500  minute mark: evaluate the last telegram, start a new one
 *    850 ... 1150  next second, nothing to do
 *   else           pulse lost or additional spike: telegram invalid
 */
void Dcf77_PulseStart(uint16_t gap)
{
    if (gap > 1500 && gap < 2500) {     /* second 59 was missing */
        minute_mark();
        count = 0;
    } else if (gap < 850 || gap > 1150) {
        count = INVALID;                /* noise or bad reception */
    }
}


/*
 * A pulse ends: store its bit.
 * width: length of the pulse in ms
 *    40 ... 149    bit 0
 *   150 ... 260    bit 1
 *   else           telegram invalid
 * The limits are wide because receiver modules stretch or shorten the
 * pulses. More than 59 bits (missed minute mark) also invalidate. While
 * invalid, count is above BITS and nothing is stored until the next mark.
 */
void Dcf77_PulseEnd(uint16_t width)
{
    if (width < 40 || width > 260) {
        count = INVALID;
    } else if (count < BITS) {
        bits[count++] = (width >= 150);
    } else {
        count = INVALID;
    }
}
