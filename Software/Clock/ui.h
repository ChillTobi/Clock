/*
 * ui.h
 * Button functions, views on the display, AUX LEDs
 *
 * SW1: time -> date -> year -> alarm 1 -> alarm 2 -> time
 * SW2: temperature -> minimum of the day -> maximum of the day -> average
 * SW3: AUX LEDs on, held: brighter
 *      in the temperature views: one day back (7 days, blinking)
 * SW4: held: darker, together with SW3: off
 *
 * Time setting: hold SW1 + SW2 for 2 s, the display blinks
 *   SW2 / SW3: up / down, SW1: minutes -> hours -> day -> month -> year
 *   hold SW1 for 2 s: apply, the seconds start at 0
 *
 * Alarm setting: hold SW1 + SW3 for 2 s
 *   SW4: alarm 1 / 2, SW1: minutes -> hours -> Monday ... Sunday
 *   SW2 / SW3: time up / down, SW2 on a weekday: on / off
 *   output (after Sunday): SW2: bEEP / OUt1
 *   sound options: SW3 on the sound display, then SW3: fade on / off ->
 *   volume 1 ... 32 -> sound; SW1 / SW2: change, SW4: back, SW3 2 s: save
 *   hold SW1 for 2 s: save both alarms
 *   on-time of OUt1: SW3 on the OUt1 display, then SW3: seconds -> minutes
 *   -> hours, SW1 / SW2: up / down, SW4: one step back,
 *   hold SW3 for 2 s: save this alarm
 *
 * Power menu: hold SW1 + SW4 for 2 s
 *   SW1: On -> nitE -> PSAU -> br, SW2: select, SW4: leave
 *   br: SW2 / SW3: brightness up / down (below 1: Auto, light sensor),
 *       hold SW1 for 2 s: save
 *       a value 1 ... 31 is used as it is, only Auto follows the light
 *   Battery mode (in test, BATTERY_MODE_ENABLE in sensors.h): 5 V on the
 *   light input forces power save with 10 s on time, Auto = maximum (31).
 *   With the display and the AUX LEDs off the controller sleeps (lowpower.c)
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
void Ui_AuxApply(void);         /* PD6 after a change of OUT1 or a sound */

#if BATTERY_MODE_ENABLE
/* true: the controller may sleep (battery, display and AUX LEDs off) */
bool Ui_CanSleep(void);

/* after a sleep: reads the RTC and draws again at once */
void Ui_Wake(void);
#endif

/* true while the user sets the time */
bool Ui_IsSetting(void);

/* call it once, after rtc_init() and Display_Init() */
void Ui_Init(void);

/* both are called by the scheduler every 6.144 ms */
void Ui_Buttons(void);
void Ui_Update(void);

#endif /* UI_H_ */
