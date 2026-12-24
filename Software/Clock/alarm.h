/*
 * alarm.h
 * The two alarms: stored values, alarm setting, ringing and snooze
 */

#ifndef ALARM_H_
#define ALARM_H_

#include <stdbool.h>
#include <stdint.h>

/* alarm output OUT1 (PD6 switched on for the on-time). 0 = this variant has
   sound only, 1 = BEEP or OUT1 can be selected per alarm */
#ifndef ALARM_OUT1_ENABLE
#define ALARM_OUT1_ENABLE       0
#endif

#define ALARM_COUNT             2

/* bits of Alarm_Task() */
#define ALARM_SILENCED          0x01    /* the press has stopped a sound */
#define ALARM_STARTED           0x02    /* an alarm has started just now */

/* call it once: reads the alarms from the RTC RAM */
void Alarm_Init(void);

/* call it every 6.144 ms: starts and ends the alarms */
uint8_t Alarm_Task(uint8_t buttons, uint8_t pressed);

bool Alarm_IsRinging(void);             /* a sound is playing, it has PD6 */
bool Alarm_IsOut1On(void);              /* OUT1 is on */
bool Alarm_IsActive(void);              /* something is running or waiting */
bool Alarm_Due(void);                   /* after a wake up: must one start? */

/* true if the alarm (0 or 1) has a weekday; while setting: the new value */
bool Alarm_HasDays(uint8_t index);

/* alarm setting */
void Alarm_StartSetting(void);
void Alarm_CloseSetting(void);          /* without saving */
bool Alarm_IsSetting(void);
bool Alarm_LongPress(uint8_t buttons);  /* true: saved something */
void Alarm_ShortPress(uint8_t button);
void Alarm_Buttons(uint8_t buttons, uint8_t pressed);
void Alarm_UpdatePreview(void);         /* call it every 6.144 ms */

/* the draw functions return the points for the display (ui.c) */
uint8_t Alarm_DrawSetting(bool blink_on);
uint8_t Alarm_DrawView(uint8_t index, uint8_t *days);

#endif /* ALARM_H_ */
