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
#define ALARM_SNOOZED           0x04    /* with ALARM_SILENCED: it rings again */

/* call it once: reads the alarms from the RTC RAM */
void Alarm_Init(void);

/* call it every 6.144 ms: starts and ends the alarms */
uint8_t Alarm_Task(uint8_t buttons, uint8_t pressed);

bool Alarm_IsRinging(void);             /* a sound is playing or about to */
void Alarm_RingTimer(void);             /* countdown at 0: sound of alarm 1 */
bool Alarm_IsTimerRinging(void);        /* the sound belongs to the countdown */
bool Alarm_IsOut1On(void);             /* OUT1 is on */
bool Alarm_IsActive(void);              /* something is running or waiting */
bool Alarm_Due(void);                   /* after a wake up: must one start? */

/* true if the alarm (0 or 1) has a weekday; while setting: the new value */
bool Alarm_HasDays(uint8_t index);

/* the settings of one alarm for the UART commands. OUT1 and its on-time are not
   included, they stay as they are */
typedef struct {
    uint8_t hour, min;
    uint8_t days;                       /* bit0 = Monday ... bit6 = Sunday */
    uint8_t sound;                      /* SOUND_BEEP ..., see sound.h */
    uint8_t fade;                       /* 0, 1 */
    uint8_t volume;                     /* 1 ... SOUND_VOLUME_MAX */
    uint8_t light;                      /* 0 = off ... 31 */
} alarm_config_t;

/* index: 0, 1 */
void Alarm_GetConfig(uint8_t index, alarm_config_t *config);

/* checks and stores it; false: invalid value or the RTC does not answer */
bool Alarm_SetConfig(uint8_t index, const alarm_config_t *config);

/* alarm setting */
void Alarm_StartSetting(void);
void Alarm_StartLightMenu(void);        /* LED alarm menu, also "setting" */
void Alarm_CloseSetting(void);          /* without saving */
bool Alarm_IsSetting(void);
bool Alarm_LongPress(uint8_t buttons);  /* true: saved something */
void Alarm_ShortPress(uint8_t button);
void Alarm_Buttons(uint8_t buttons, uint8_t pressed);
void Alarm_UpdatePreview(void);         /* call it every 6.144 ms */

/* LIGHT level being set (0 ... 31), or ALARM_NO_LIGHT_PREVIEW */
#define ALARM_NO_LIGHT_PREVIEW  0xFF
uint8_t Alarm_LightPreview(void);

/* the draw functions return the points for the display (ui.c) */
uint8_t Alarm_DrawSetting(bool blink_on);
uint8_t Alarm_DrawView(uint8_t index, uint8_t *days);

#endif /* ALARM_H_ */
