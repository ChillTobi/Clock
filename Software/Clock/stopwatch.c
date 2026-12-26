/*
 * stopwatch.c
 * Timer mode: counts up with a resolution of 10 ms
 *
 * TIME BASE
 * The free running Timer1 (1 MHz, calib.c), not the number of calls: a delayed
 * or skipped task loses no time. The RC oscillator is not exact, so 10 ms are
 * not 10000 counts but 1/100 of the second which calib.c has measured against
 * the signal on SYNC_IN. To avoid the division, the counts are multiplied by
 * 100 and compared with the whole second.
 *
 * DISPLAY
 *   0, stopped       "   0"
 *   up to 1 min      "12.34"  seconds, 1/100 s
 *   up to 1 h        "12:34"  minutes, seconds
 *   from 1 h         "12:34"  hours, minutes; the colon blinks
 *   after 99:59 h it starts again at 0
 */

#include "stopwatch.h"
#include "calib.h"
#include "display.h"
#include "ui.h"

static bool running;
static uint32_t last;                   /* Timer1 at the last update */
static uint32_t rest;                   /* counts * 100, less than 10 ms */
static uint8_t hundredths, seconds, minutes, hours;


static void add_hundredth(void)
{
    if (++hundredths < 100) {
        return;
    }
    hundredths = 0;
    if (++seconds < 60) {
        return;
    }
    seconds = 0;
    if (++minutes < 60) {
        return;
    }
    minutes = 0;
    if (++hours >= 100) {
        hours = 0;
    }
}


void Stopwatch_Task(void)
{
    uint32_t now, second;

    if (!running) {
        return;
    }
    now = Calib_GetTime();
    second = Calib_GetSecond();

    rest += (now - last) * 100u;
    last = now;
    while (rest >= second) {            /* normally once at most */
        rest -= second;
        add_hundredth();
    }
}


void Stopwatch_Toggle(void)
{
    if (running) {
        Stopwatch_Task();               /* up to this moment */
        running = false;
    } else {
        last = Calib_GetTime();
        running = true;
    }
}


void Stopwatch_Reset(void)
{
    running = false;
    rest = 0;
    hundredths = 0;
    seconds = 0;
    minutes = 0;
    hours = 0;
}


bool Stopwatch_IsRunning(void)
{
    return running;
}


uint8_t Stopwatch_Draw(void)
{
    if (hours != 0) {
        Ui_ShowPair(DISPLAY_DIGIT_1, hours);
        Ui_ShowPair(DISPLAY_DIGIT_3, minutes);
        return (running && (seconds & 1)) ? 0 : POINT_COLON;
    }
    if (minutes != 0) {
        Ui_ShowPair(DISPLAY_DIGIT_1, minutes);
        Ui_ShowPair(DISPLAY_DIGIT_3, seconds);
        return POINT_COLON;
    }
    if (!running && seconds == 0 && hundredths == 0) {
        Display_SetSegments(DISPLAY_DIGIT_1, 0);
        Display_SetSegments(DISPLAY_DIGIT_2, 0);
        Display_SetSegments(DISPLAY_DIGIT_3, 0);
        Display_SetSegments(DISPLAY_DIGIT_4, Display_DigitPattern(0));
        return 0;
    }
    Ui_ShowPair(DISPLAY_DIGIT_1, seconds);
    Ui_ShowPair(DISPLAY_DIGIT_3, hundredths);
    return 0x02;                        /* point after the seconds */
}
