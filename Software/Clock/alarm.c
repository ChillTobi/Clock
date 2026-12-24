/*
 * alarm.c
 * The two alarms: stored values, alarm setting, ringing and snooze
 *
 * ui.c calls Alarm_Task() every 6.144 ms and hands over the buttons while
 * the alarm setting is active. The output PD6 belongs to ui.c (AUX LEDs):
 * Ui_AuxApply() brings it in line with OUT1 of an alarm.
 *
 * STORED in the battery backed RAM of the RTC, from address 32: a magic byte
 * and both alarms.
 */

#include <avr/pgmspace.h>
#include <string.h>
#include "rtc.h"
#include "display.h"
#include "sensors.h"
#include "sound.h"
#include "ui.h"
#include "alarm.h"

#define ALARM_MAGIC         0xA8        /* change it with alarm_t */
#define ALARM_ADDRESS       32          /* magic byte, then the alarms */

#define RING_TIME           48828u      /* 5 min in calls of 6.144 ms */
#define SNOOZE_MINUTES      5

/* the part of the on-time which is set, in the order of SW3 */
#define ON_NONE             0           /* not in a menu */
#define ON_SECONDS          1
#define ON_MINUTES          2
#define ON_HOURS            3
/* the menu of the sounds, also in on_unit */
#define MENU_FADE           4
#define MENU_VOLUME         5
#define MENU_SOUND          6

/* alarm_t.output: bit 7 = OUT1 switched on (relay), bits 0-1 = sound */
#define OUTPUT_RELAY        0x80
#define OUTPUT_SOUND        0x03
#define NO_PREVIEW          0xFF

/* without OUT1 an alarm which was saved with it plays its sound */
#define IS_RELAY(output)    (ALARM_OUT1_ENABLE && ((output) & OUTPUT_RELAY) != 0)

/* alarm setting, in the order of SW1: minutes, hours, Monday ... Sunday,
   output */
#define ALARM_FIELD_MIN     0
#define ALARM_FIELD_HOUR    1
#define ALARM_FIELD_MONDAY  2
#define ALARM_FIELD_OUTPUT  9
#define ALARM_FIELDS        10

/* days: bit0 = Monday ... bit6 = Sunday */
typedef struct {
    uint8_t hour, min, days, output;
    uint8_t on_sec, on_min, on_hour;        /* on-time of OUT1 */
    uint8_t fade, volume;                   /* sound, volume 1 ... 32 */
} alarm_t;

static alarm_t alarms[ALARM_COUNT];

static bool setting;                            /* alarm setting is active */
static uint8_t alarm_index;                     /* 0: alarm 1, 1: alarm 2 */
static uint8_t alarm_field;
static uint8_t on_unit;                         /* open menu: ON_..., MENU_... */
static alarm_t alarm_edit[ALARM_COUNT];         /* both, until saved */

static bool ringing;                    /* an alarm sound is playing */
static uint16_t ring_left;              /* calls until it stops by itself */
static uint32_t relay_left;             /* seconds OUT1 stays on, 0 = off */
static uint16_t snooze_left;            /* seconds until it rings again, 0 = no */
static alarm_t snoozed;                 /* the alarm of the last sound */
static bool alarm_pending;              /* found while waking, not started yet */
static uint8_t done_day, done_hour, done_min;   /* last minute checked */


/* ---- stored values ---- */

/* at startup; no valid data: 00:00 without any day */
void Alarm_Init(void)
{
    uint8_t magic = 0;
    uint8_t i;

    if (rtc_ram_read(ALARM_ADDRESS, &magic, 1) || magic != ALARM_MAGIC ||
        rtc_ram_read(ALARM_ADDRESS + 1, (uint8_t *)alarms, sizeof(alarms))) {
        for (i = 0; i < ALARM_COUNT; i++) {
            alarms[i].hour = 0;
            alarms[i].min = 0;
            alarms[i].days = 0;
            alarms[i].output = SOUND_BEEP;
            alarms[i].on_sec = 0;
            alarms[i].on_min = 1;
            alarms[i].on_hour = 0;
            alarms[i].fade = 1;
            alarms[i].volume = 16;
        }
    }
}


/* takes over one alarm (0 or 1) and writes all to the RTC RAM */
static void alarm_store(uint8_t index, const alarm_t *alarm)
{
    const uint8_t magic = ALARM_MAGIC;

    alarms[index] = *alarm;

    rtc_ram_write(ALARM_ADDRESS + 1, (const uint8_t *)alarms, sizeof(alarms));
    rtc_ram_write(ALARM_ADDRESS, &magic, 1);
}


bool Alarm_HasDays(uint8_t index)
{
    const alarm_t *list = setting ? alarm_edit : alarms;

    return list[index].days != 0;
}


/* ---- running alarms ---- */

/* true: the alarm is set to this time and weekday */
static bool alarm_matches(const alarm_t *alarm, const rtc_time_t *now)
{
    uint8_t weekday = rtc_weekday(now->year, now->month, now->day);    /* 1 = Monday */

    return alarm->hour == now->hour && alarm->min == now->min &&
           (alarm->days & (1u << (weekday - 1))) != 0;
}


/* true: this minute has not been checked yet. With the day, because nothing is
   checked while the clock sleeps */
static bool minute_is_new(const rtc_time_t *now)
{
    return now->day != done_day || now->hour != done_hour || now->min != done_min;
}


static void alarm_fire(const alarm_t *alarm)
{
    uint32_t on_time = alarm->on_hour * 3600UL + alarm->on_min * 60u + alarm->on_sec;

    if (IS_RELAY(alarm->output)) {
        if (on_time > relay_left) {             /* two alarms: the longer one */
            relay_left = on_time;
        }
        Ui_AuxApply();
    } else {
        snoozed = *alarm;
        ringing = true;
        ring_left = RING_TIME;
        Sound_Play(alarm->output & OUTPUT_SOUND, alarm->fade, alarm->volume);
    }
}


static void ring_stop(void)
{
    ringing = false;
    Sound_Stop();
    Ui_AuxApply();                              /* OUT1 or AUX LEDs as before */
}


/*
 * Starts the alarms at the begin of their minute and ends them:
 *   sound   SW1: snooze, it rings again after SNOOZE_MINUTES
 *           any other button: off. At the latest after 5 minutes
 *   OUT1    after the on-time, or SW3 + SW4
 * returns ALARM_SILENCED / ALARM_STARTED
 */
uint8_t Alarm_Task(uint8_t buttons, uint8_t pressed)
{
    static uint8_t count;
    static uint8_t last_sec;
    uint8_t result = 0;
    rtc_time_t now;
    uint8_t i;

    if (ringing && (pressed || --ring_left == 0)) {
        if (pressed) {              /* not: the 5 minutes are over */
            result = ALARM_SILENCED;
            snooze_left = (pressed == SENSORS_SW1) ? SNOOZE_MINUTES * 60u : 0;
        }
        ring_stop();
    }
    if (relay_left != 0 && buttons == (SENSORS_SW3 | SENSORS_SW4)) {
        relay_left = 0;
        Ui_AuxApply();
    }

    if (++count < UPDATE_PERIOD && !alarm_pending) {
        return result;
    }
    count = 0;
    alarm_pending = false;

    if (rtc_get(&now) != 0 || now.month < 1 || now.month > 12) {
        return result;
    }

    /* on-time and snooze are counted in seconds of the RTC */
    if (now.sec != last_sec) {
        last_sec = now.sec;
        if (relay_left != 0 && --relay_left == 0) {
            Ui_AuxApply();
        }
        if (snooze_left != 0 && --snooze_left == 0) {
            alarm_fire(&snoozed);
            result |= ALARM_STARTED;
        }
    }

    if (minute_is_new(&now)) {
        done_day = now.day;
        done_hour = now.hour;
        done_min = now.min;
        for (i = 0; i < ALARM_COUNT; i++) {
            if (alarm_matches(&alarms[i], &now)) {
                alarm_fire(&alarms[i]);
                result |= ALARM_STARTED;
            }
        }
    }
    return result;
}


bool Alarm_IsRinging(void)
{
    return ringing;
}


bool Alarm_IsOut1On(void)
{
    return relay_left != 0;
}


bool Alarm_IsActive(void)
{
    return ringing || relay_left != 0 || snooze_left != 0 || alarm_pending;
}


/* asked after each wake up: must an alarm start now? */
bool Alarm_Due(void)
{
    rtc_time_t now;

    if (rtc_get(&now) == 0 && now.month >= 1 && now.month <= 12 &&
        minute_is_new(&now) &&
        (alarm_matches(&alarms[0], &now) || alarm_matches(&alarms[1], &now))) {
        alarm_pending = true;                   /* no sleep until it has started */
    }
    return alarm_pending;
}


/* ---- alarm setting ---- */

/* work on a copy of both alarms */
void Alarm_StartSetting(void)
{
    memcpy(alarm_edit, alarms, sizeof(alarm_edit));
    setting = true;
    alarm_index = 0;
    alarm_field = ALARM_FIELD_MIN;
    on_unit = ON_NONE;
    Ui_ShowSetting();
}


void Alarm_CloseSetting(void)
{
    setting = false;
    on_unit = ON_NONE;
}


bool Alarm_IsSetting(void)
{
    return setting;
}


/* SW1 held: save both alarms. SW3 held in a menu: save this alarm, back to
   the output display */
bool Alarm_LongPress(uint8_t buttons)
{
    uint8_t i;

    if (!setting) {
        return false;
    }
    if (on_unit == ON_NONE && buttons == SENSORS_SW1) {
        for (i = 0; i < ALARM_COUNT; i++) {
            alarm_store(i, &alarm_edit[i]);
        }
        snooze_left = 0;                /* new settings end a running snooze */
        setting = false;
        return true;
    }
    if (on_unit != ON_NONE && buttons == SENSORS_SW3) {
        alarm_store(alarm_index, &alarm_edit[alarm_index]);
        on_unit = ON_NONE;
        Ui_ShowSetting();
        return true;
    }
    return false;
}


/* a short press of one button, at the release */
void Alarm_ShortPress(uint8_t button)
{
    if (on_unit != ON_NONE) {
        if (button == SENSORS_SW3) {                /* next part */
            if (on_unit == ON_HOURS) {
                on_unit = ON_SECONDS;
            } else if (on_unit == MENU_SOUND) {
                on_unit = MENU_FADE;
            } else {
                on_unit++;
            }
            Ui_ShowSetting();
        } else if (button == SENSORS_SW4) {         /* one step back */
            on_unit = (on_unit == MENU_FADE) ? ON_NONE : on_unit - 1;
            Ui_ShowSetting();
        }
    } else if (button == SENSORS_SW1) {
        alarm_field = (alarm_field + 1) % ALARM_FIELDS;
        Ui_ShowSetting();
    } else if (button == SENSORS_SW4) {
        alarm_index = (alarm_index + 1) % ALARM_COUNT;
        Ui_ShowSetting();
    } else if (button == SENSORS_SW3 && alarm_field == ALARM_FIELD_OUTPUT) {
        on_unit = IS_RELAY(alarm_edit[alarm_index].output) ? ON_SECONDS : MENU_FADE;
        Ui_ShowSetting();
    }
}


/* open menu (on-time or sound): SW1 up, SW2 down (held: repeats) */
static void menu_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;
    alarm_t *alarm = &alarm_edit[alarm_index];
    int8_t step = (buttons == SENSORS_SW1) ? 1 : -1;

    if (buttons != SENSORS_SW1 && buttons != SENSORS_SW2) {
        hold = 0;
        return;
    }

    if (pressed) {
        hold = 0;
    } else if (on_unit != MENU_FADE && ++hold >= HOLD_DELAY) {
        hold = HOLD_DELAY - HOLD_STEP;
    } else {
        return;
    }

    if (on_unit == MENU_FADE) {
        alarm->fade = !alarm->fade;
    } else if (on_unit == MENU_VOLUME) {
        alarm->volume = Ui_Wrap(alarm->volume, step, 1, SOUND_VOLUME_MAX);
    } else if (on_unit == MENU_SOUND) {
        alarm->output = (uint8_t)(alarm->output + step) & OUTPUT_SOUND;
    } else if (on_unit == ON_SECONDS) {
        alarm->on_sec = Ui_Wrap(alarm->on_sec, step, 0, 59);
    } else if (on_unit == ON_MINUTES) {
        alarm->on_min = Ui_Wrap(alarm->on_min, step, 0, 59);
    } else {
        alarm->on_hour = Ui_Wrap(alarm->on_hour, step, 0, 23);
    }
    Ui_ShowSetting();
}


/* minutes and hours: SW2 up, SW3 down (held: repeats).
   Weekdays: SW2 switches the day on / off.
   Output: SW2 switches BEEP / OUT1 */
static void field_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;
    alarm_t *alarm = &alarm_edit[alarm_index];
    int8_t step = (buttons == SENSORS_SW2) ? 1 : -1;

    if (buttons != SENSORS_SW2 && buttons != SENSORS_SW3) {
        hold = 0;
        return;
    }

    if (pressed) {
        hold = 0;
    } else if (alarm_field < ALARM_FIELD_MONDAY && ++hold >= HOLD_DELAY) {
        hold = HOLD_DELAY - HOLD_STEP;
    } else {
        return;
    }

    if (alarm_field == ALARM_FIELD_MIN) {
        alarm->min = Ui_Wrap(alarm->min, step, 0, 59);
    } else if (alarm_field == ALARM_FIELD_HOUR) {
        alarm->hour = Ui_Wrap(alarm->hour, step, 0, 23);
    } else if (alarm_field == ALARM_FIELD_OUTPUT) {
        if (ALARM_OUT1_ENABLE && buttons == SENSORS_SW2) {
            alarm->output ^= OUTPUT_RELAY;
        }
    } else if (buttons == SENSORS_SW2) {
        alarm->days ^= (uint8_t)(1u << (alarm_field - ALARM_FIELD_MONDAY));
    }
    Ui_ShowSetting();
}


void Alarm_Buttons(uint8_t buttons, uint8_t pressed)
{
    if (on_unit != ON_NONE) {
        menu_buttons(buttons, pressed);
    } else {
        field_buttons(buttons, pressed);
    }
}


/* plays the sound while it is selected, stops it everywhere else. Without fade:
   the chosen volume is heard at once */
void Alarm_UpdatePreview(void)
{
    static uint8_t previewing = NO_PREVIEW;
    static uint8_t loudness;
    const alarm_t *alarm = &alarm_edit[alarm_index];
    uint8_t wanted = NO_PREVIEW;
    uint8_t output = alarm->output;

    if (ringing) {                  /* a running alarm has the sound */
        previewing = NO_PREVIEW;
        return;
    }
    if (setting && alarm_field == ALARM_FIELD_OUTPUT && !IS_RELAY(output)) {
        wanted = output & OUTPUT_SOUND;
    }
    if (wanted == previewing) {
        if (wanted != NO_PREVIEW && alarm->volume != loudness) {
            loudness = alarm->volume;
            Sound_SetVolume(loudness);
        }
        return;
    }
    previewing = wanted;
    loudness = alarm->volume;

    if (wanted == NO_PREVIEW) {
        Sound_Stop();
        Ui_AuxApply();              /* back to the state of the AUX LEDs */
    } else {
        Sound_Play(wanted, 0, loudness);
    }
}


/* ---- display ---- */

/* one alarm in the normal views: time, the LEDs show the weekdays */
uint8_t Alarm_DrawView(uint8_t index, uint8_t *days)
{
    const alarm_t *alarm = &alarms[index];

    Ui_ShowPair(DISPLAY_DIGIT_1, alarm->hour);
    Ui_ShowPair(DISPLAY_DIGIT_3, alarm->min);
    *days = alarm->days;
    return POINT_COLON | ((index == 0) ? 0x01 : 0x08);
}


/* minutes and hours: the display blinks. Weekdays: digit 1 = day (1 is
   Monday, blinks), digit 4 = on / off, the LEDs show the enabled days and
   the selected one.
   The decimal point of digit 1 or 4 shows which alarm is set */
uint8_t Alarm_DrawSetting(bool blink_on)
{
    const alarm_t *alarm = &alarm_edit[alarm_index];
    uint8_t dp = (alarm_index == 0) ? 0x01 : 0x08;
    uint8_t days = alarm->days;
    uint8_t i;

    if (on_unit == MENU_FADE) {
        /* "F on" or "F oF", on / oF blinks */
        Display_SetSegments(DISPLAY_DIGIT_1, 0x71);
        Display_SetSegments(DISPLAY_DIGIT_2, 0);
        Display_SetSegments(DISPLAY_DIGIT_3, blink_on ? 0x5C : 0);
        Display_SetSegments(DISPLAY_DIGIT_4,
                            blink_on ? (alarm->fade ? 0x54 : 0x71) : 0);
    } else if (on_unit == MENU_VOLUME) {
        /* "U 16", the value blinks */
        Display_SetSegments(DISPLAY_DIGIT_1, 0x3E);
        Display_SetSegments(DISPLAY_DIGIT_2, 0);
        if (blink_on) {
            Ui_ShowPair(DISPLAY_DIGIT_3, alarm->volume);
        } else {
            Display_SetSegments(DISPLAY_DIGIT_3, 0);
            Display_SetSegments(DISPLAY_DIGIT_4, 0);
        }
    } else if (on_unit == ON_SECONDS || on_unit == ON_MINUTES ||
               on_unit == ON_HOURS) {
        /* letter S, n (minutes) or h, the value blinks */
        static const uint8_t letter[3] = { 0x6D, 0x54, 0x74 };
        uint8_t value = (on_unit == ON_SECONDS) ? alarm->on_sec :
                        (on_unit == ON_MINUTES) ? alarm->on_min : alarm->on_hour;

        Display_SetSegments(DISPLAY_DIGIT_1, letter[on_unit - ON_SECONDS]);
        Display_SetSegments(DISPLAY_DIGIT_2, 0);
        if (blink_on) {
            Ui_ShowPair(DISPLAY_DIGIT_3, value);
        } else {
            Display_SetSegments(DISPLAY_DIGIT_3, 0);
            Display_SetSegments(DISPLAY_DIGIT_4, 0);
        }
    } else if (alarm_field == ALARM_FIELD_OUTPUT) {
        /* 7 segment letters: bEEP, bird, H2O, JOY, OUt1 */
        static const uint8_t text[SOUND_COUNT + 1][4] PROGMEM = {
            { 0x7C, 0x79, 0x79, 0x73 },
            { 0x7C, 0x10, 0x50, 0x5E },
            { 0x76, 0x5B, 0x3F, 0x00 },
            { 0x1E, 0x3F, 0x6E, 0x00 },
            { 0x3F, 0x3E, 0x78, 0x06 }
        };
        uint8_t entry = IS_RELAY(alarm->output)
                        ? SOUND_COUNT : (alarm->output & OUTPUT_SOUND);

        for (i = 0; i < 4; i++) {
            /* in the sound menu the name blinks */
            Display_SetSegments(DISPLAY_DIGIT_1 + i,
                                (on_unit == MENU_SOUND && !blink_on)
                                ? 0 : pgm_read_byte(&text[entry][i]));
        }
    } else if (alarm_field >= ALARM_FIELD_MONDAY) {
        uint8_t weekday = alarm_field - ALARM_FIELD_MONDAY;
        uint8_t mask = (uint8_t)(1u << weekday);

        Display_SetSegments(DISPLAY_DIGIT_1,
                            blink_on ? Display_DigitPattern(weekday + 1) : 0);
        Display_SetSegments(DISPLAY_DIGIT_2, 0);
        Display_SetSegments(DISPLAY_DIGIT_3, 0);
        Display_SetSegments(DISPLAY_DIGIT_4,
                            Display_DigitPattern((alarm->days & mask) ? 1 : 0));
        days |= mask;           /* lit while selected, stays if enabled */
    } else if (blink_on) {
        Ui_ShowPair(DISPLAY_DIGIT_1, alarm->hour);
        Ui_ShowPair(DISPLAY_DIGIT_3, alarm->min);
        dp |= POINT_COLON;
    } else {
        for (i = DISPLAY_DIGIT_1; i <= DISPLAY_DIGIT_4; i++) {
            Display_SetSegments(i, 0);
        }
        dp = (alarm_field == ALARM_FIELD_MIN) ? 0x0C : 0x03;
    }

    Display_SetSegments(DISPLAY_DIGIT_DAY, days);
    return dp;
}
