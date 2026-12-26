/*
 * ui.h
 * Button functions, views on the display, LIGHT (LEDs on PC3)
 *
 * SW1: time -> date -> year -> alarm 1 -> alarm 2 -> time
 * SW2: temperature -> minimum of the day -> maximum of the day -> average
 * SW3: LIGHT on at the last level, when it is on: one step brighter
 *      in the temperature views: one day back (31 days: date, then blinking
 *      value), hold for 2 s: days -> 12 months -> 10 years -> today
 * SW4: LIGHT one step darker, hold for 2 s: off
 * In PSAU and battery mode the LIGHT goes out together with the display
 *
 * Timer mode: hold SW1 for 2 s, the MODE LED is on
 *   SW3: start / stop / continue, SW4: reset to 0, hold SW1 for 2 s: back to the time
 *   (a running timer goes on, MODE blinks). No timeout while counting up
 *   SW2: counting up <-> countdown (ALARM1 LED on, the set time blinks):
 *     SW3 / SW4: time up / down, held: faster and faster
 *     hold SW2 for 2 s: enable / disable, ALARM1 blinks while it runs
 *     at 0: sound of alarm 1, the display blinks, any button: off
 *     while it runs, counting up is not possible
 *
 * Time setting: hold SW1 + SW2 for 2 s, the display blinks
 *   SW2 / SW3: up / down, SW1: minutes -> hours -> day -> month -> year
 *   hold SW1 for 2 s: apply, the seconds start at 0
 *
 * Alarm setting: hold SW1 + SW3 for 2 s
 *   SW4: alarm 1 / 2, SW1: minutes -> hours -> Monday ... Sunday
 *   SW2 / SW3: time up / down, SW2 on a weekday: on / off
 *   output (after Sunday): SW2: bEEP / OUt1
 *   (the LIGHT of the alarms has its own menu, see below)
 *   sound options: SW3 on the sound display, then SW3: fade on / off ->
 *   volume 1 ... 32 -> sound; SW1 / SW2: change, SW4: back, SW3 2 s: save
 *   hold SW1 for 2 s: save both alarms
 *   on-time of OUt1: SW3 on the OUt1 display, then SW3: seconds -> minutes
 *   -> hours, SW1 / SW2: up / down, SW4: one step back,
 *   hold SW3 for 2 s: save this alarm
 *
 * LED alarm menu: hold SW3 + SW4 for 2 s
 *   LEd1 / LEd2: SW2: alarm 1 / 2, SW3: set its level, SW4: leave
 *   L 20: SW2 / SW3: maximum up / down (0: oF), hold SW1 for 2 s: save,
 *         SW4: back without saving
 *   The alarm fades the LIGHT up in 20 s, the sound starts 5 s after the
 *   LIGHT. Snooze: LIGHT off, then both start again
 *
 * Power menu: hold SW1 + SW4 for 2 s
 *   SW1: On -> nitE -> PSAU -> br, SW2: select, SW4: leave
 *   br: SW2 / SW3: brightness up / down (below 1: Auto, light sensor),
 *       hold SW1 for 2 s: save
 *       a value 1 ... 31 is used as it is, only Auto follows the light
 *   Battery mode (in test, BATTERY_MODE_ENABLE in sensors.h): 5 V on the
 *   light input forces power save with 10 s on time, Auto = maximum (31).
 *
 * PSAU and battery mode: while the display and the LIGHT are off, the
 * controller sleeps (lowpower.c). nitE only switches the display off
 *
 * 10 s without a button: back to the time, a setting is not saved
 *
 * Alarms: a sound plays until a button is pressed, at most 5 minutes. SW1:
 * snooze, it rings again after 5 minutes; other buttons: off. OUT1
 * stays on for the on-time, SW3 + SW4 switch it off earlier
 */

#ifndef UI_H_
#define UI_H_

#include <stdbool.h>
#include <stdint.h>
#include "sensors.h"
#include "rtc.h"
#include "history.h"

/* times in calls of 6.144 ms */
#define HOLD_DELAY              81      /* 0.5 s */
#define HOLD_STEP               16      /* 100 ms */
#define UPDATE_PERIOD           32      /* 200 ms */

/* points of the display: bits 0 - 3 = decimal point of digit 1 - 4 */
#define POINT_COLON             0x10
#define POINT_DEGREE            0x20

/* helpers which alarm.c uses too */
uint8_t Ui_Wrap(uint8_t value, int8_t step, uint8_t first, uint8_t last);
void Ui_ShowPair(uint8_t first_digit, uint8_t value);  /* two digits */
void Ui_ShowSetting(void);      /* a value being set has changed: draw it */
void Ui_LightFade(uint8_t max); /* an alarm starts: LIGHT slowly up to max */

/* true: the controller may sleep (power save or battery, display and LIGHT
   off, no alarm, timer not running) */
bool Ui_CanSleep(void);

/* after a wake up: true if the clock must stay awake */
bool Ui_SleepCheck(void);

/* after a sleep: reads the RTC and draws again at once */
void Ui_Wake(void);

/* true while the user sets the time */
bool Ui_IsSetting(void);

/* for the UART mode, where Ui_Update() does not run. now must be valid: takes one
   sample per minute for today's values, a new date stores the old day */
void Ui_RecordTemperature(const rtc_time_t *now);

/* today's values so far; false: none */
bool Ui_GetToday(history_entry_t *result);

/* the whole history, n = 0 ... UI_HISTORY_COUNT - 1: days, months, years, each
   from the newest to the oldest. false: nothing stored for this one */
#define UI_HISTORY_COUNT        (HISTORY_DAYS + HISTORY_MONTHS + HISTORY_YEARS)
bool Ui_GetHistory(uint8_t n, history_entry_t *result);

/* call it once, after rtc_init() and Display_Init() */
void Ui_Init(void);

/* both are called by the scheduler every 6.144 ms */
void Ui_Buttons(void);
void Ui_Update(void);

#endif /* UI_H_ */
