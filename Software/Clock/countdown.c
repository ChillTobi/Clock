/*
 * countdown.c
 * Timer mode, second part: counts down from a set time
 *
 * Time base as in stopwatch.c: Timer1, corrected with the length of a second
 * measured by calib.c.
 *
 * DISPLAY
 *   below 1 h   "12:34"  minutes, seconds
 *   from 1 h    "12:34"  hours, minutes; the colon blinks while it is running
 *
 * The set time is kept for the next start, but not after a reset. The sound at
 * the end is made by alarm.c, the buttons and the blinking are in ui.c.
 */

#include "countdown.h"
#include "calib.h"
#include "display.h"
#include "ui.h"

#define HOUR            3600UL
#define LONGEST         (99 * HOUR + 59 * 60)       /* 99:59 h */

static bool running;
static uint32_t set_time;               /* seconds */
static uint32_t remaining;              /* seconds, rounded up */
static uint32_t last;                   /* Timer1 at the last update */
static uint32_t rest;                   /* counts since the last full second */


void Countdown_Change(int8_t direction, uint8_t step)
{
    if (running) {
        return;
    }
    /* the seconds are not visible from 1 h */
    if (set_time > HOUR || (set_time == HOUR && direction > 0)) {
        step = 60;
    }
    if (direction > 0) {
        set_time = (set_time / step + 1) * step;
        if (set_time > LONGEST) {
            set_time = LONGEST;
        }
    } else if (set_time != 0) {
        set_time = (set_time - 1) / step * step;
    }
}


void Countdown_Toggle(void)
{
    if (running) {
        running = false;
    } else if (set_time != 0) {
        remaining = set_time;
        rest = 0;
        last = Calib_GetTime();
        running = true;
    }
}


bool Countdown_IsRunning(void)
{
    return running;
}


bool Countdown_TakeExpired(void)
{
    if (!running || remaining != 0) {
        return false;
    }
    running = false;
    return true;
}


void Countdown_Task(void)
{
    uint32_t now, second;

    if (!running) {
        return;
    }
    now = Calib_GetTime();
    second = Calib_GetSecond();

    rest += now - last;
    last = now;
    while (rest >= second) {            /* normally once at most */
        rest -= second;
        if (remaining != 0) {
            remaining--;
        }
    }
}


uint8_t Countdown_Draw(void)
{
    uint32_t value = running ? remaining : set_time;
    uint16_t low;

    if (value >= HOUR) {
        low = (uint16_t)(value % HOUR);
        Ui_ShowPair(DISPLAY_DIGIT_1, (uint8_t)(value / HOUR));
        Ui_ShowPair(DISPLAY_DIGIT_3, (uint8_t)(low / 60));
        return (running && (low & 1)) ? 0 : POINT_COLON;
    }
    low = (uint16_t)value;
    Ui_ShowPair(DISPLAY_DIGIT_1, (uint8_t)(low / 60));
    Ui_ShowPair(DISPLAY_DIGIT_3, (uint8_t)(low % 60));
    return POINT_COLON;
}
