/*
 * ui.c
 * User interface: buttons, views, time setting and LIGHT (LEDs on PC3)
 *
 * Two entry points, both called by the scheduler every 6.144 ms:
 *   Ui_Buttons()  evaluates the buttons and changes the state
 *   Ui_Update()   shows the state on the display
 * The state is the current view, or the field being set while "setting".
 *
 * The alarms, their setting and the ringing are in alarm.c.
 *
 * Short presses act on the release, so that two buttons can be held for a
 * menu without changing the view or the LIGHT first.
 *
 * In the temperature views SW3 goes back one day (up to 31, then today
 * again). SW3 held for 2 s: days -> months -> years -> today. After each step
 * the date is shown for 1 s, then the value blinks. SW2 switches minimum /
 * maximum / average.
 *
 * Timer mode (SW1 held) has two views with their own buttons, SW2 switches:
 * counting up (stopwatch.c) and the countdown (countdown.c). There SW3 and
 * SW4 act at once when pressed, for an exact time.
 *
 * Kept in the battery backed RAM of the RTC: alarms, LIGHT level and the
 * minimum / maximum / average temperature of today.
 * Kept in the EEPROM: the same values of past days, months and years, written
 * once at the end of each day (history.c).
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "system.h"
#include "rtc.h"
#include "display.h"
#include "sensors.h"
#include "ui.h"
#include "alarm.h"
#include "stopwatch.h"
#include "countdown.h"

/* times in calls of 6.144 ms, more in ui.h */
#define HOLD_LONG           326         /* 2 s */
#define BLINK_HALF          41          /* 250 ms on, 250 ms off: 2 Hz */
#define IDLE_TIMEOUT        1628        /* 10 s without a button */

#define LIGHT_LEVEL_MAX     DISPLAY_BRIGHTNESS_MAX      /* 31 */
#define LIGHT_LEVEL_DEFAULT 5
#define LIGHT_FADE_TIME     3255u       /* alarm: 20 s up to the maximum */

/* LEDs on the AUX digit, as wired on the LED board (LED_Board.kicad_sch) */
#define COLON_LEDS          (DISPLAY_SEG_A | DISPLAY_SEG_B)     /* top, bottom */
#define ALARM1_LED          DISPLAY_SEG_D
#define ALARM2_LED          DISPLAY_SEG_E
#define MODE_LEDS           (DISPLAY_SEG_F | DISPLAY_SEG_G)     /* one word */
#define DEGREE_LED          DISPLAY_SEG_C                       /* upper dot */
#define MODE_BLINK          81         /* 0.5 s on, 0.5 s off */

/* RTC RAM: 16 ... 30 state, 32 ... 52 alarms (alarm.c) */
#define STATE_ADDRESS       16
#define STATE_MAGIC         0x5D        /* change it with the RAM layout */

#define LABEL_TIME          163         /* 1 s: date after a step in the history */

/* what the display shows; the order is the order of the button presses */
typedef enum {
    VIEW_TIME, VIEW_DATE, VIEW_YEAR, VIEW_ALARM1, VIEW_ALARM2,     /* SW1 */
    VIEW_TEMP, VIEW_TEMP_MIN, VIEW_TEMP_MAX, VIEW_TEMP_AVG,        /* SW2 */
    VIEW_TIMER, VIEW_COUNTDOWN      /* timer mode, SW1 held; must be the last */
} view_t;

/* time setting, in the order of SW2 */
typedef enum {
    FIELD_MIN, FIELD_HOUR, FIELD_DAY, FIELD_MONTH, FIELD_YEAR, FIELD_COUNT
} field_t;

/* power menu, in the order of SW1; mode = item - 1 */
#define POWER_CLOSED        0
#define POWER_ITEM_ON       1
#define POWER_ITEM_NIGHT    2
#define POWER_ITEM_SAVE     3
#define POWER_ITEM_BRIGHT   4

#define MODE_ALWAYS_ON      0
#define MODE_NIGHT_OFF      1           /* off from 23:00 to 7:00 */
#define MODE_POWER_SAVE     2           /* off until a button is pressed */

#define NIGHT_START         23
#define NIGHT_END           7
#define WAKE_TIME           4883        /* 30 s */
#define WAKE_TIME_BATTERY   1628        /* 10 s, see BATTERY_MODE_ENABLE */

/* the PWM has 32 steps, one of them is always dark: 31 brightness levels */
#define BRIGHTNESS_DEFAULT  20
#define BRIGHTNESS_AUTO     0           /* follows the light sensor */

/* power limit of the chip, see thermal_limit() */
#define CHIP_WARM           60          /* °C, above: less brightness */
#define CHIP_HOT            80          /* °C, from here: the minimum */
#define CHIP_MIN_BRIGHTNESS 8
#define CHIP_STEP_PERIOD    163         /* 1 s per step */

/* "Auto": full brightness in a bright room, less light in the room scales it
   down (dim_table) */
#define DIM_PERIOD          16          /* 100 ms between two steps */
#define DIM_STEP            4           /* percent: dark to bright in 2.2 s */
#define DIM_POINTS          (sizeof(dim_table) / sizeof(dim_table[0]))

typedef struct {
    uint16_t lux;
    uint8_t percent;
} dim_t;

/* linear in between; below the first and above the last point: constant */
static const dim_t dim_table[] PROGMEM = {
    { 3, 15 }, { 10, 25 }, { 30, 40 }, { 100, 70 }, { 300, 100 }
};

#define POWER_ADDRESS       0           /* RTC RAM: magic, mode, brightness */
#define POWER_MAGIC         0x3C

static uint8_t power_menu;              /* POWER_CLOSED or the shown item */
static bool bright_edit;                /* the brightness is being changed */
static uint8_t bright_new;
static uint8_t power_mode = MODE_ALWAYS_ON;
static uint8_t brightness = BRIGHTNESS_DEFAULT;
static uint16_t quiet;                  /* time without a button, for wake up */
static bool dark;                       /* the display is switched off */
static uint8_t clock_hour = 12;         /* last hour read from the RTC */

static view_t view = VIEW_TIME;
static bool redraw = true;                     /* draw without waiting */

static bool setting;                            /* time setting is active */
static field_t field;                           /* the value SW3 / SW4 change */
static rtc_time_t edit;                         /* the time being set */
static uint8_t blink_count;                     /* calls since the last toggle */
static bool blink_on;                           /* bright phase */

static uint8_t light_level = LIGHT_LEVEL_DEFAULT;   /* kept while off */
static bool light_on;
static uint8_t fade_level;                      /* LIGHT of an alarm, 0 = none */
static uint8_t fade_max;
static uint16_t fade_count;                     /* calls since the last step */
static uint16_t fade_step;                      /* calls per step */

static bool colon;                              /* set by set_points() */
static bool degree;

static int16_t temp_min = SENSORS_TEMP_ERROR;
static int16_t temp_max = SENSORS_TEMP_ERROR;
static uint8_t temp_day;                        /* date of min and max */
static uint8_t temp_month;
static uint8_t temp_year;                       /* 0 ... 99 */

/* what the temperature views show: HISTORY_DAY and 0 steps = today, live */
static history_unit_t history_unit = HISTORY_DAY;
static uint8_t steps_back;                      /* days, months or years */
static uint8_t label_count;                     /* > 0: the date is shown */

static int32_t temp_sum;                       /* for the average: one */
static uint16_t temp_count;                     /* sample per minute */
static uint8_t temp_minute = 0xFF;              /* minute of the last sample */

/* what is kept in the RTC RAM besides the alarms */
typedef struct {
    uint8_t magic, light_level, day, month, year;
    int16_t temp_min, temp_max;
    int32_t temp_sum;
    uint16_t temp_count;
} state_t;                                      /* at most 16 bytes */

static state_t stored;                          /* last content of the RAM */


/* ---- LIGHT: software PWM on PC3, see display.c ---- */

/* an alarm starts, also after a snooze: from the present level (or 1) up to max
   within LIGHT_FADE_TIME */
void Ui_LightFade(uint8_t max)
{
    if (fade_level == 0) {
        fade_level = light_on ? light_level : 1;
        fade_max = max;
        if (fade_level > max) {
            fade_level = max;
        }
    } else if (max > fade_max) {                /* two alarms: the brighter one */
        fade_max = max;
    }
    fade_count = 0;
    fade_step = LIGHT_FADE_TIME;
    if (fade_max > fade_level) {
        fade_step /= (uint8_t)(fade_max - fade_level);
    }
}


/* the light of an alarm becomes the normal LIGHT, at the level it has reached */
static void light_take_over(void)
{
    if (fade_level != 0) {
        if (!light_on || fade_level > light_level) {
            light_level = fade_level;
        }
        light_on = true;
        fade_level = 0;
    }
}


/* every 6.144 ms: fades and sets the output. alarm: result of Alarm_Task() */
static void light_update(uint8_t alarm)
{
    uint8_t level;
    uint8_t preview = Alarm_LightPreview();

    if (fade_level != 0) {
        if (alarm & ALARM_SNOOZED) {            /* dark until it rings again */
            fade_level = 0;
            light_on = false;
        } else if (!Alarm_IsRinging() && !Alarm_IsOut1On()) {
            if (alarm & ALARM_SILENCED) {
                light_take_over();
            } else {
                fade_level = 0;                 /* nobody there: off again */
            }
        } else if (++fade_count >= fade_step) {
            fade_count = 0;
            if (fade_level < fade_max) {
                fade_level++;
            }
        }
    }

    level = light_on ? light_level : 0;
    if (preview != ALARM_NO_LIGHT_PREVIEW) {
        level = preview;
    } else if (fade_level > level) {
        level = fade_level;
    }
    Display_SetLight(level);
}


/* SW3: on at the last level, when it is on: one step brighter.
   SW4: one step darker, down to 1. Other buttons and combinations: nothing */
static void light_press(uint8_t button)
{
    if (button == SENSORS_SW3 || button == SENSORS_SW4) {
        light_take_over();                      /* while OUT1 is on */
    }
    if (button == SENSORS_SW3) {
        if (!light_on) {
            light_on = true;
        } else if (light_level < LIGHT_LEVEL_MAX) {
            light_level++;
        }
    } else if (button == SENSORS_SW4 && light_on && light_level > 1) {
        light_level--;
    }
}


/* ---- state in the RTC RAM ---- */

/* at startup; without a valid magic byte the RAM was never written or lost */
static void state_load(void)
{
    state_t state;

    if (rtc_ram_read(STATE_ADDRESS, (uint8_t *)&state, sizeof(state)) ||
        state.magic != STATE_MAGIC) {
        return;                                 /* keep the defaults */
    }
    stored = state;

    if (state.light_level >= 1 && state.light_level <= LIGHT_LEVEL_MAX) {
        light_level = state.light_level;
    }
    temp_day = state.day;
    temp_month = state.month;
    temp_year = state.year;
    temp_min = state.temp_min;
    temp_max = state.temp_max;
    temp_sum = state.temp_sum;
    temp_count = state.temp_count;
}


/* writes only after a change */
static void state_save(void)
{
    const state_t state = {
        STATE_MAGIC, light_level, temp_day, temp_month, temp_year,
        temp_min, temp_max, temp_sum, temp_count
    };

    if (memcmp(&state, &stored, sizeof(state)) != 0 &&
        rtc_ram_write(STATE_ADDRESS, (const uint8_t *)&state, sizeof(state)) == 0) {
        stored = state;
    }
}


/* ---- history: what is shown ---- */

/* false: today */
static bool in_history(void)
{
    return history_unit != HISTORY_DAY || steps_back != 0;
}


static void history_leave(void)
{
    history_unit = HISTORY_DAY;
    steps_back = 0;
    label_count = 0;
}


/* after a step: first the date, then the values */
static void history_show(void)
{
    label_count = in_history() ? LABEL_TIME : 0;
    if (label_count != 0 && view == VIEW_TEMP) {
        view = VIEW_TEMP_MIN;           /* there is no "present temperature" */
    }
    Ui_ShowSetting();
}


/* SW3: one step back, after the oldest one from the beginning. The first
   month and year are the present ones, the first day is today */
static void history_step(void)
{
    uint8_t last = (history_unit == HISTORY_DAY) ? HISTORY_DAYS
                 : (history_unit == HISTORY_MONTH) ? HISTORY_MONTHS - 1
                                                   : HISTORY_YEARS - 1;

    steps_back = (steps_back < last) ? steps_back + 1 : 0;
    history_show();
}


/* SW3 held: days -> months -> years -> today */
static void history_next_unit(void)
{
    history_unit = (history_unit == HISTORY_YEAR) ? HISTORY_DAY
                                                  : (history_unit_t)(history_unit + 1);
    steps_back = 0;
    history_show();
}


/* date and values of what is shown. false: no values; day, month and year are
   all 0 if today's date is not known either */
static bool history_shown(history_entry_t *entry)
{
    entry->day = temp_day;
    entry->month = temp_month;
    entry->year = temp_year;
    if (temp_day == 0) {
        entry->month = 0;
        entry->year = 0;
        return false;
    }
    return History_Read(history_unit, steps_back, entry);
}


/* ---- power settings ---- */

static void power_load(void)
{
    uint8_t data[3];

    if (rtc_ram_read(POWER_ADDRESS, data, sizeof(data)) || data[0] != POWER_MAGIC ||
        data[1] > MODE_POWER_SAVE || data[2] > DISPLAY_BRIGHTNESS_MAX) {
        return;                                 /* keep the defaults */
    }
    power_mode = data[1];
    brightness = data[2];
}


static void power_save(void)
{
    const uint8_t data[3] = { POWER_MAGIC, power_mode, brightness };

    rtc_ram_write(POWER_ADDRESS, data, sizeof(data));
}


/* illuminance -> percent of the brightness from the menu */
static uint8_t dim_target(uint16_t lux)
{
    uint16_t x0 = pgm_read_word(&dim_table[0].lux);
    uint8_t y0 = pgm_read_byte(&dim_table[0].percent);
    uint8_t i;

    if (lux <= x0) {
        return y0;
    }
    for (i = 1; i < DIM_POINTS; i++) {
        uint16_t x1 = pgm_read_word(&dim_table[i].lux);
        uint8_t y1 = pgm_read_byte(&dim_table[i].percent);

        if (lux < x1) {
            return y0 + (uint8_t)((lux - x0) * (y1 - y0) / (x1 - x0));
        }
        x0 = x1;
        y0 = y1;
    }
    return y0;
}


/* called every 6.144 ms: follows the light in the room in small steps and
   returns the dimmed level, at least 1 */
static uint8_t dim(uint8_t level)
{
    static uint16_t used;                       /* illuminance in use */
    static uint8_t percent = 15;                /* fades in after a reset */
    static uint8_t count;

    if (++count >= DIM_PERIOD) {
        uint16_t lux = Sensors_GetLux();
        uint16_t change = (lux > used) ? lux - used : used - lux;
        uint8_t target;

        count = 0;
        if (change > used / 8 + 3) {            /* no flicker at a limit */
            used = lux;
        }
        target = dim_target(used);
        if (percent + DIM_STEP <= target) {
            percent += DIM_STEP;
        } else if (percent >= target + DIM_STEP) {
            percent -= DIM_STEP;
        } else {
            percent = target;
        }
    }

    level = (uint8_t)((level * percent + 50u) / 100u);
    return (level != 0) ? level : 1;
}


/* highest display brightness at the present chip temperature: full up to
   CHIP_WARM, down to CHIP_MIN_BRIGHTNESS at CHIP_HOT. Called every 6.144 ms,
   moves one step per second */
static uint8_t thermal_limit(void)
{
    static uint8_t limit = DISPLAY_BRIGHTNESS_MAX;
    static uint8_t count;
    int16_t chip;
    uint8_t target;

    if (++count < CHIP_STEP_PERIOD) {
        return limit;
    }
    count = 0;
    chip = Sensors_GetChipTemperature();

    if (chip <= CHIP_WARM) {
        target = DISPLAY_BRIGHTNESS_MAX;
    } else if (chip >= CHIP_HOT) {
        target = CHIP_MIN_BRIGHTNESS;
    } else {
        target = DISPLAY_BRIGHTNESS_MAX - (uint8_t)((chip - CHIP_WARM) *
                 (DISPLAY_BRIGHTNESS_MAX - CHIP_MIN_BRIGHTNESS) /
                 (CHIP_HOT - CHIP_WARM));
    }

    if (target < limit) {
        limit--;
    } else if (target > limit) {
        limit++;
    }
    return limit;
}


/* true: the power mode wants the display off now */
static bool display_off(void)
{
    bool night = clock_hour >= NIGHT_START || clock_hour < NIGHT_END;

#if BATTERY_MODE_ENABLE
    /* overrides the power mode, the stored setting stays as it is */
    if (Sensors_IsBatteryPowered()) {
        return quiet >= WAKE_TIME_BATTERY;
    }
#endif
    return quiet >= WAKE_TIME &&
           (power_mode == MODE_POWER_SAVE ||
            (power_mode == MODE_NIGHT_OFF && night));
}


/* switches the display off or to its brightness: a manual value is used as it
   is, "Auto" follows the light sensor. While the brightness is being set the
   display shows the new choice */
static void apply_brightness(void)
{
    static uint8_t applied = 0xFF;
    uint8_t automatic = dim(DISPLAY_BRIGHTNESS_MAX);    /* keeps following */
    uint8_t chosen = bright_edit ? bright_new : brightness;
    uint8_t level = (chosen == BRIGHTNESS_AUTO) ? automatic : chosen;
    uint8_t limit = thermal_limit();

    dark = display_off();

#if BATTERY_MODE_ENABLE
    if (Sensors_IsBatteryPowered() && chosen == BRIGHTNESS_AUTO) {
        level = DISPLAY_BRIGHTNESS_MAX;     /* no light measurement */
    }
#endif

    if (level > limit) {
        level = limit;                  /* the chip is getting hot */
    }
    if (dark) {
        level = 0;
    }
    if (level != applied) {
        applied = level;
        Display_SetBrightnessAll(level);
    }
}


/* the AUX digit:
   colon   follows set_points(), also the degree sign
   alarms  on if the alarm has at least one weekday. While setting they
           follow the values which are not saved yet. Alarm 1 also stands
           for the countdown: on while it is shown, blinks while it runs
   mode    on in the timer mode, blinks in other views while the timer runs */
static void show_aux_leds(void)
{
    static uint8_t blink;
    uint8_t leds = 0;
    bool alarm1 = Alarm_HasDays(0) || view == VIEW_COUNTDOWN;

    if (Countdown_IsRunning() || Alarm_IsTimerRinging()) {
        alarm1 = blink < MODE_BLINK;            /* 1 Hz */
    }
    if (alarm1) {
        leds |= ALARM1_LED;
    }
    if (Alarm_HasDays(1)) {
        leds |= ALARM2_LED;
    }
    if (colon) {
        leds |= COLON_LEDS;
    }
    if (degree) {
        leds |= DEGREE_LED;
    }
    if (++blink >= 2 * MODE_BLINK) {
        blink = 0;
    }
    if (view >= VIEW_TIMER || (Stopwatch_IsRunning() && blink < MODE_BLINK)) {
        leds |= MODE_LEDS;
    }
    Display_SetSegments(DISPLAY_DIGIT_AUX, leds);
}


/* brightness: SW2 up, SW3 down (held: repeats), below 1 is "Auto" */
static void power_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;

    if (!bright_edit || (buttons != SENSORS_SW2 && buttons != SENSORS_SW3)) {
        hold = 0;
        return;
    }

    if (pressed) {
        hold = 0;
    } else if (++hold >= HOLD_DELAY) {
        hold = HOLD_DELAY - HOLD_STEP;
    } else {
        return;
    }

    if (buttons == SENSORS_SW2 && bright_new < DISPLAY_BRIGHTNESS_MAX) {
        bright_new++;
    } else if (buttons == SENSORS_SW3 && bright_new > BRIGHTNESS_AUTO) {
        bright_new--;
    }
    redraw = true;
    blink_count = 0;
    blink_on = true;
}


/* used by dcf77.c: don't overwrite the RTC while the user sets the time */
bool Ui_IsSetting(void)
{
    return setting;
}


/* only power save and battery mode save power. "Night off" just keeps the room
   dark, the controller stays awake (also for DCF77) */
static bool sleep_allowed(void)
{
#if BATTERY_MODE_ENABLE
    if (Sensors_IsBatteryPowered()) {
        return true;
    }
#endif
    return power_mode == MODE_POWER_SAVE;
}


/* not while a button is pressed: it has not been handled yet after a wake up.
   Not while the LIGHT is on or the timer runs: PWM and Timer1 would stop */
bool Ui_CanSleep(void)
{
    return sleep_allowed() && dark && !light_on && !Alarm_IsActive() &&
           !Stopwatch_IsRunning() && !Countdown_IsRunning() &&
           Sensors_GetButtons() == SENSORS_NO_BUTTON;
}


/* after a button press "dark" stays set, so this press does nothing else */
void Ui_Wake(void)
{
    redraw = true;
}


/* prepares the PWM for the sound, starts a stopped RTC and restores the stored data */
void Ui_Init(void)
{
    uint8_t seconds;

    /* fast PWM, OC0A off; the overflow stays at 31.25 kHz */
    TCCR0A = _BV(WGM01) | _BV(WGM00);

    /* a stopped clock is started with a default time */
    /* not rtc_lost_power(): it also says so if the RTC does not answer, then a
       single I2C error would overwrite the time */
    if (rtc_read(0x00, &seconds, 1) == 0 && (seconds & 0x80) != 0) {    /* CH */
        const rtc_time_t start = { 0, 0, 0, 0, 1, 1, 2000 };
        rtc_set(&start);
    }

    Alarm_Init();
    state_load();
    power_load();

    /* after a power on the SRAM is new: the hour for "night off" at once.
       A wake up from sleep is no reset, see Ui_Wake() */
    if (system_reset_flags & _BV(PORF)) {
        rtc_time_t now;

        if (rtc_get(&now) == 0) {
            clock_hour = now.hour;
        }
    }
}


/* ---- buttons ---- */

/* month: 1 ... 12 */
static uint8_t days_in_month(uint8_t month, uint16_t year)
{
    static const uint8_t days[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

    if (month == 2 && (year % 4) == 0) {        /* valid for 2000 ... 2099 */
        return 29;
    }
    return days[month - 1];
}


/* restart the blink phase: the new value is visible at once */
void Ui_ShowSetting(void)
{
    blink_count = 0;
    blink_on = true;
    redraw = true;
}


/* SW1 + SW2 held: work on a copy of the current time, the RTC keeps running */
static void setting_start(void)
{
    if (rtc_get(&edit) || edit.month < 1 || edit.month > 12) {
        const rtc_time_t start = { 0, 0, 0, 0, 1, 1, 2000 };
        edit = start;
    }
    setting = true;
    history_leave();
    field = FIELD_MIN;
    Ui_ShowSetting();
}


/* SW1 held: correct the day if necessary and write the copy to the RTC */
static void setting_apply(void)
{
    uint8_t last_day = days_in_month(edit.month, edit.year);

    if (edit.day > last_day) {
        edit.day = last_day;                    /* e.g. 31.02. */
    }
    edit.sec = 0;
    edit.wday = 0;                              /* rtc_set() calculates it */

    if (rtc_set(&edit) == 0) {                  /* on an error: stay here */
        setting = false;
        view = VIEW_TIME;
        redraw = true;
    }
}


/* value + step within first ... last, wraps around */
uint8_t Ui_Wrap(uint8_t value, int8_t step, uint8_t first, uint8_t last)
{
    if (step > 0) {
        return (value >= last) ? first : value + 1;
    }
    return (value <= first) ? last : value - 1;
}


/* step: +1 or -1 on the selected field, without carry into the next one */
static void setting_change(int8_t step)
{
    switch (field) {
    case FIELD_MIN:
        edit.min = Ui_Wrap(edit.min, step, 0, 59);
        break;
    case FIELD_HOUR:
        edit.hour = Ui_Wrap(edit.hour, step, 0, 23);
        break;
    case FIELD_DAY:             /* month and year follow: checked at apply */
        edit.day = Ui_Wrap(edit.day, step, 1, 31);
        break;
    case FIELD_MONTH:
        edit.month = Ui_Wrap(edit.month, step, 1, 12);
        break;
    case FIELD_YEAR:
        edit.year = 2000 + Ui_Wrap((uint8_t)(edit.year - 2000), step, 0, 99);
        break;
    default:
        break;
    }
    Ui_ShowSetting();
}


/* SW2 up, SW3 down, held: repeats after 0.5 s every 100 ms */
static void setting_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;
    int8_t step;

    if (buttons == SENSORS_SW2) {
        step = 1;
    } else if (buttons == SENSORS_SW3) {
        step = -1;
    } else {
        hold = 0;
        return;
    }

    if (pressed) {
        hold = 0;
        setting_change(step);
    } else if (++hold >= HOLD_DELAY) {
        hold = HOLD_DELAY - HOLD_STEP;
        setting_change(step);
    }
}


/* set time of the countdown: SW3 up, SW4 down. Held: every 100 ms, first in
   steps of 1 s, after 2 s 10 s and after 4 s 1 min */
static void countdown_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;
    static uint8_t repeats;
    uint8_t step;

    if (Countdown_IsRunning() ||
        (buttons != SENSORS_SW3 && buttons != SENSORS_SW4)) {
        hold = 0;
        repeats = 0;
        return;
    }

    if (pressed) {
        hold = 0;
        repeats = 0;
    } else if (++hold >= HOLD_DELAY) {
        hold = HOLD_DELAY - HOLD_STEP;
        if (repeats < 40) {
            repeats++;
        }
    } else {
        return;
    }

    step = (repeats >= 40) ? 60 : (repeats >= 20) ? 10 : 1;
    Countdown_Change((buttons == SENSORS_SW3) ? 1 : -1, step);
    Ui_ShowSetting();
}


/* a short press of one button, at the release */
static void short_press(uint8_t button)
{
    if (power_menu != POWER_CLOSED) {
        if (bright_edit) {
            if (button == SENSORS_SW4) {            /* back, not saved */
                bright_edit = false;
            }
        } else if (button == SENSORS_SW1) {
            power_menu = (power_menu < POWER_ITEM_BRIGHT)
                         ? power_menu + 1 : POWER_ITEM_ON;
        } else if (button == SENSORS_SW2) {
            if (power_menu == POWER_ITEM_BRIGHT) {
                bright_new = brightness;
                bright_edit = true;
                blink_on = true;
                blink_count = 0;
            } else {
                power_mode = power_menu - 1;
                power_save();
                power_menu = POWER_CLOSED;
            }
        } else if (button == SENSORS_SW4) {
            power_menu = POWER_CLOSED;
        }
        redraw = true;
    } else if (Alarm_IsSetting()) {
        Alarm_ShortPress(button);
    } else if (setting) {
        if (button == SENSORS_SW1) {
            field = (field_t)((field + 1) % FIELD_COUNT);
            Ui_ShowSetting();
        }
    } else if (view >= VIEW_TIMER) {
        /* SW3 and SW4 act at the press, SW1 only when held. No counting up
           while the countdown is running */
        if (button == SENSORS_SW2 && !Countdown_IsRunning()) {
            view = (view == VIEW_TIMER) ? VIEW_COUNTDOWN : VIEW_TIMER;
            Ui_ShowSetting();
        }
    } else if (button == SENSORS_SW1) {
        view = (view < VIEW_ALARM2) ? (view_t)(view + 1) : VIEW_TIME;
        history_leave();
        redraw = true;
    } else if (button == SENSORS_SW2) {
        if (view < VIEW_TEMP) {
            view = VIEW_TEMP;
            history_leave();
        } else if (view < VIEW_TEMP_AVG) {
            view = (view_t)(view + 1);
        } else {
            /* the history has no "present temperature" */
            view = in_history() ? VIEW_TEMP_MIN : VIEW_TEMP;
        }
        label_count = 0;                    /* the value at once */
        Ui_ShowSetting();                   /* starts in the bright phase */
    } else if (button == SENSORS_SW3 && view >= VIEW_TEMP) {
        history_step();
    } else {
        light_press(button);
    }
}


/* back to the time, whatever is open. A setting is not saved */
static void close_menus(void)
{
    setting = false;
    Alarm_CloseSetting();
    power_menu = POWER_CLOSED;
    bright_edit = false;
    view = VIEW_TIME;
    history_leave();
    redraw = true;
}


/*
 * Turns the debounced button state into actions:
 *   10 s nothing pressed   back to the time, setting discarded (not in the
 *                          timer mode)
 *   2 s SW1                timer mode on / off
 *   2 s SW1 + SW2         start the time setting
 *   2 s SW1 + SW3          start the alarm setting
 *   2 s SW3 + SW4          open the LED alarm menu
 *   2 s SW1 while setting  apply
 *   2 s SW3                temperature views: days -> months -> years -> today
 *   2 s SW4               LIGHT off, the level is kept
 *   all released           short press, if no other button was involved and
 *                          no long press was executed
 * SW2 / SW3 change the value while setting. Otherwise SW3 / SW4 control the
 * LIGHT; in the temperature views SW3 goes back in the history. Timer mode:
 * SW3 start / stop, SW4 reset, SW1 held: leave; the menus can't be opened there.
 * SW2: countdown, there SW3 / SW4 set the time, SW2 held: enable / disable.
 */
void Ui_Buttons(void)
{
    static uint8_t previous;
    static uint8_t seen;            /* all buttons since the last release */
    static bool consumed;           /* a long press was executed */
    static uint16_t held;           /* time without a change */
    static uint16_t idle;           /* time without a button */
    static bool woke;               /* this press has woken the display */
    static bool timer_rang;         /* the countdown was ringing before */
    uint8_t buttons = Sensors_GetButtons();
    uint8_t pressed = buttons & (uint8_t)~previous;
    uint8_t alarm;

    if (buttons != previous) {
        held = 0;
    } else if (held <= HOLD_LONG) {
        held++;                     /* equals HOLD_LONG only once */
    }
    previous = buttons;
    seen |= buttons;

    /* a press on a dark display only wakes it: no short press action except
       the LIGHT */
    if (buttons != SENSORS_NO_BUTTON) {
        if (dark) {
            woke = true;
        }
        quiet = 0;
    } else if (quiet < WAKE_TIME) {
        quiet++;
    }

    alarm = Alarm_Task(buttons, pressed);
    if (alarm & ALARM_SILENCED) {   /* this press does nothing else */
        consumed = true;
    }
    if (alarm & ALARM_STARTED) {    /* unsaved settings are lost */
        close_menus();
        quiet = 0;
    }
    Stopwatch_Task();
    Countdown_Task();
    if (timer_rang && !Alarm_IsTimerRinging() && view == VIEW_COUNTDOWN) {
        close_menus();              /* stopped: back to the time */
    }
    /* at 0: rings at once, or after an alarm which is ringing now */
    if (!Alarm_IsRinging() && Countdown_TakeExpired()) {
        close_menus();
        Alarm_UpdatePreview();      /* ends a preview of the alarm setting */
        view = VIEW_COUNTDOWN;
        consumed = buttons != SENSORS_NO_BUTTON;    /* held by chance */
        Ui_ShowSetting();
        Alarm_RingTimer();
    }
    timer_rang = Alarm_IsTimerRinging();

    if (Alarm_IsRinging() || (view == VIEW_TIMER && Stopwatch_IsRunning())) {
        quiet = 0;                  /* the display stays on */
    }

    /* timeout: back to the time, a time setting is discarded */
    if (buttons != SENSORS_NO_BUTTON || view == VIEW_TIMER || timer_rang) {
        idle = 0;
    } else if (idle < IDLE_TIMEOUT && ++idle == IDLE_TIMEOUT) {
        close_menus();
    }

    if (held == HOLD_LONG && !consumed) {
        bool idle_mode = !setting && !Alarm_IsSetting() &&
                         power_menu == POWER_CLOSED && view < VIEW_TIMER;

        if (idle_mode && buttons == SENSORS_SW1) {
            consumed = true;
            view = Countdown_IsRunning() ? VIEW_COUNTDOWN : VIEW_TIMER;
            history_leave();
            Ui_ShowSetting();
        } else if (view == VIEW_COUNTDOWN && buttons == SENSORS_SW2) {
            consumed = true;                /* enable / disable */
            Countdown_Toggle();
            if (Countdown_IsRunning() && Stopwatch_IsRunning()) {
                Stopwatch_Toggle();         /* only one of them runs */
            }
            Ui_ShowSetting();
        } else if (view >= VIEW_TIMER && buttons == SENSORS_SW1) {
            consumed = true;                /* leave, the timer goes on */
            view = VIEW_TIME;
            redraw = true;
        } else if (idle_mode && buttons == (SENSORS_SW1 | SENSORS_SW4)) {
            consumed = true;
            power_menu = POWER_ITEM_ON;
            bright_edit = false;
            history_leave();
            redraw = true;
        } else if (bright_edit && buttons == SENSORS_SW1) {
            consumed = true;
            brightness = bright_new;
            power_save();
            bright_edit = false;
            power_menu = POWER_CLOSED;
            view = VIEW_TIME;
            redraw = true;
        } else if (idle_mode && buttons == (SENSORS_SW1 | SENSORS_SW2)) {
            consumed = true;
            setting_start();
        } else if (idle_mode && buttons == (SENSORS_SW1 | SENSORS_SW3)) {
            consumed = true;
            history_leave();
            Alarm_StartSetting();
        } else if (idle_mode && buttons == (SENSORS_SW3 | SENSORS_SW4)) {
            consumed = true;
            history_leave();
            Alarm_StartLightMenu();
        } else if (idle_mode && buttons == SENSORS_SW3 && view >= VIEW_TEMP) {
            consumed = true;
            history_next_unit();
        } else if (idle_mode && buttons == SENSORS_SW4) {
            consumed = true;                /* no step darker at the release */
            light_on = false;
            fade_level = 0;
        } else if (Alarm_LongPress(buttons)) {
            consumed = true;
            if (!Alarm_IsSetting()) {       /* both saved */
                view = VIEW_TIME;
                redraw = true;
            }
        } else if (setting && buttons == SENSORS_SW1) {
            consumed = true;
            setting_apply();
        }
    }

    if (buttons == SENSORS_NO_BUTTON) {
        if (!consumed) {            /* both ignore combinations */
            if (woke) {
                if (view < VIEW_TIMER) {
                    light_press(seen);
                }
            } else {
                short_press(seen);
            }
        }
        seen = 0;
        consumed = false;
        woke = false;
    }

    if (power_menu != POWER_CLOSED) {
        if (!consumed) {
            power_buttons(buttons, pressed);
        }
    } else if (setting) {
        if (!consumed) {            /* not: still held from the entry */
            setting_buttons(buttons, pressed);
        }
    } else if (Alarm_IsSetting()) {
        if (!consumed) {            /* not: still held from the entry */
            Alarm_Buttons(buttons, pressed);
        }
    } else if (view == VIEW_TIMER && !consumed && !woke) {
        if (pressed == SENSORS_SW3) {       /* at the press, not the release */
            Stopwatch_Toggle();
        } else if (pressed == SENSORS_SW4) {
            Stopwatch_Reset();
        }
    } else if (view == VIEW_COUNTDOWN && !consumed && !woke) {
        countdown_buttons(buttons, pressed);
    }

    Alarm_UpdatePreview();
    apply_brightness();
    if (dark && sleep_allowed()) {  /* power save: the LIGHT goes out too, but
                                       not the light of a running alarm */
        light_on = false;
    }
    light_update(alarm);
    show_aux_leds();
}


/* ---- display ---- */

/* two digits, with leading zero */
void Ui_ShowPair(uint8_t first_digit, uint8_t value)
{
    Display_SetSegments(first_digit, Display_DigitPattern(value / 10));
    Display_SetSegments(first_digit + 1, Display_DigitPattern(value % 10));
}


/* "----" on digit 1 ... 4: the RTC can't be read */
static void show_dashes(void)
{
    uint8_t i;

    for (i = DISPLAY_DIGIT_1; i <= DISPLAY_DIGIT_4; i++) {
        Display_SetSegments(i, DISPLAY_SEG_G);
    }
}


/* ignores sensor errors */
static void update_min_max(int16_t temperature)
{
    if (temperature == SENSORS_TEMP_ERROR) {
        return;
    }
    if (temp_min == SENSORS_TEMP_ERROR || temperature < temp_min) {
        temp_min = temperature;
    }
    if (temp_max == SENSORS_TEMP_ERROR || temperature > temp_max) {
        temp_max = temperature;
    }
}


/* one sample for the average in each new minute */
static void update_average(int16_t temperature, uint8_t minute)
{
    if (temperature == SENSORS_TEMP_ERROR || minute == temp_minute ||
        temp_count == UINT16_MAX) {
        return;
    }
    temp_minute = minute;
    temp_sum += temperature;
    temp_count++;
}


/* rounded, SENSORS_TEMP_ERROR without any sample */
static int16_t average(void)
{
    int32_t half = temp_count / 2;

    if (temp_count == 0) {
        return SENSORS_TEMP_ERROR;
    }
    return (int16_t)((temp_sum + (temp_sum < 0 ? -half : half)) / (int32_t)temp_count);
}


/* minimum, maximum or average of today or of the shown part of the history */
static int16_t shown_value(view_t which)
{
    history_entry_t entry;

    if (!(in_history() ? history_shown(&entry) : Ui_GetToday(&entry))) {
        return SENSORS_TEMP_ERROR;              /* shows "----" */
    }
    if (which == VIEW_TEMP_MIN) {
        return entry.min;
    }
    return (which == VIEW_TEMP_MAX) ? entry.max : entry.average;
}


/* at a new date: the old day goes into the history, today starts again */
static void check_new_day(const rtc_time_t *now)
{
    uint8_t year = (uint8_t)(now->year - 2000);
    history_entry_t old;

    if (now->day == temp_day && now->month == temp_month && year == temp_year) {
        return;
    }

    /* not: nothing stored yet, the clock was not set (year 2000), a date set
       backwards, or no temperature */
    if (temp_year != 0 && Ui_GetToday(&old) &&
        History_DayNumber(year, now->month, now->day) >
        History_DayNumber(temp_year, temp_month, temp_day)) {
        if (old.average == SENSORS_TEMP_ERROR) {
            old.average = old.min;              /* no sample for the average */
        }
        History_AddDay(&old);
    }

    temp_day = now->day;
    temp_month = now->month;
    temp_year = year;
    temp_min = SENSORS_TEMP_ERROR;
    temp_max = SENSORS_TEMP_ERROR;
    temp_sum = 0;
    temp_count = 0;
    temp_minute = 0xFF;
}


void Ui_RecordTemperature(const rtc_time_t *now)
{
    int16_t temperature = Sensors_GetTemperature();

    if (now->min == temp_minute) {
        return;
    }
    check_new_day(now);
    update_average(temperature, now->min);
    update_min_max(temperature);
    state_save();
}


bool Ui_GetToday(history_entry_t *result)
{
    if (temp_day == 0 || temp_min == SENSORS_TEMP_ERROR) {
        return false;
    }
    result->day = temp_day;
    result->month = temp_month;
    result->year = temp_year;
    result->min = temp_min;
    result->max = temp_max;
    result->average = average();
    return true;
}


/* the days begin with yesterday, months and years with the present one */
bool Ui_GetHistory(uint8_t n, history_entry_t *result)
{
    if (temp_day == 0) {
        return false;                   /* today's date is not known */
    }
    result->day = temp_day;
    result->month = temp_month;
    result->year = temp_year;

    if (n < HISTORY_DAYS) {
        return History_Read(HISTORY_DAY, n + 1, result);
    }
    n -= HISTORY_DAYS;
    if (n < HISTORY_MONTHS) {
        return History_Read(HISTORY_MONTH, n, result);
    }
    n -= HISTORY_MONTHS;
    return n < HISTORY_YEARS && History_Read(HISTORY_YEAR, n, result);
}


/* asked after each wake up: must the clock stay awake (no battery any more)?
   Once a minute it also takes the temperature sample, so the history has no
   gaps while the clock sleeps */
bool Ui_SleepCheck(void)
{
    rtc_time_t now;

    if (rtc_get(&now) == 0 && now.month >= 1 && now.month <= 12) {
        clock_hour = now.hour;
        if (now.min != temp_minute) {
            int16_t temperature = Sensors_MeasureTemperature();

            check_new_day(&now);
            update_average(temperature, now.min);
            update_min_max(temperature);
            state_save();
        }
    }
    dark = display_off();           /* else it would fall asleep again at once */
    return !dark || !sleep_allowed();
}


/* dp: bit0 = decimal point of digit 1 ..., POINT_COLON, POINT_DEGREE */
static void set_points(uint8_t dp)
{
    uint8_t i;

    colon = (dp & POINT_COLON) != 0;
    degree = (dp & POINT_DEGREE) != 0;

    for (i = 0; i < 4; i++) {
        Display_SetDecimalPoint(DISPLAY_DIGIT_1 + i, (dp >> i) & 1);
    }
}


/* the whole display blinks; in the dark phase only the decimal points
   under the value being set stay on */
static void draw_setting(void)
{
    static const uint8_t field_points[FIELD_COUNT] = { 0x0C, 0x03, 0x03, 0x0C, 0x0F };
    uint8_t days = 0;
    uint8_t dp = 0x02;                  /* date: point after the day */
    uint8_t i;

    if (!blink_on) {
        for (i = DISPLAY_DIGIT_1; i <= DISPLAY_DIGIT_4; i++) {
            Display_SetSegments(i, 0);
        }
        dp = field_points[field];
    } else if (field == FIELD_MIN || field == FIELD_HOUR) {
        Ui_ShowPair(DISPLAY_DIGIT_1, edit.hour);
        Ui_ShowPair(DISPLAY_DIGIT_3, edit.min);
        dp = POINT_COLON;
    } else {
        if (field == FIELD_YEAR) {
            Ui_ShowPair(DISPLAY_DIGIT_1, (uint8_t)(edit.year / 100));
            Ui_ShowPair(DISPLAY_DIGIT_3, (uint8_t)(edit.year % 100));
            dp = 0;
        } else {
            Ui_ShowPair(DISPLAY_DIGIT_1, edit.day);
            Ui_ShowPair(DISPLAY_DIGIT_3, edit.month);
        }
        days = (uint8_t)(1u << (rtc_weekday(edit.year, edit.month, edit.day) - 1));
    }

    set_points(dp);
    Display_SetSegments(DISPLAY_DIGIT_DAY, days);
}


/* "On", "nitE", "PSAU" or "br20"; the decimal point of digit 4 marks the
   active mode. While the brightness is changed its value blinks */
static void draw_power(void)
{
    static const uint8_t text[4][4] PROGMEM = {
        { 0x3F, 0x54, 0x00, 0x00 },
        { 0x54, 0x10, 0x78, 0x79 },
        { 0x73, 0x6D, 0x77, 0x3E },
        { 0x7C, 0x50, 0x00, 0x00 }
    };
    uint8_t i;

    for (i = 0; i < 4; i++) {
        Display_SetSegments(DISPLAY_DIGIT_1 + i,
                            pgm_read_byte(&text[power_menu - 1][i]));
    }
    if (power_menu == POWER_ITEM_BRIGHT && (!bright_edit || blink_on)) {
        uint8_t value = bright_edit ? bright_new : brightness;

        if (value == BRIGHTNESS_AUTO) {
            Display_SetSegments(DISPLAY_DIGIT_1, 0x77);     /* "Auto" */
            Display_SetSegments(DISPLAY_DIGIT_2, 0x1C);
            Display_SetSegments(DISPLAY_DIGIT_3, 0x78);
            Display_SetSegments(DISPLAY_DIGIT_4, 0x5C);
        } else {
            Ui_ShowPair(DISPLAY_DIGIT_3, value);
        }
    }
    set_points((power_menu - 1 == power_mode) ? 0x08 : 0);
    Display_SetSegments(DISPLAY_DIGIT_DAY, 0);
}


/* a temperature with its degree sign, "----" without one;
   returns the points for set_points() */
static uint8_t show_temperature(int16_t tenths)
{
    Display_SetTemperature(tenths);
    return (tenths >= -999 && tenths <= 999) ? (0x04 | POINT_DEGREE) : 0x04;
}


/* both views of the timer mode; returns the points for set_points().
   Countdown: blinks while the time is being set (2 Hz) and at the end (1 Hz) */
static uint8_t draw_timer(void)
{
    uint8_t i;

    if (view == VIEW_TIMER) {
        return Stopwatch_Draw();
    }
    if (!blink_on && !Countdown_IsRunning()) {
        for (i = DISPLAY_DIGIT_1; i <= DISPLAY_DIGIT_4; i++) {
            Display_SetSegments(i, 0);
        }
        return Alarm_IsTimerRinging() ? 0 : POINT_COLON;
    }
    if (Alarm_IsTimerRinging()) {
        Ui_ShowPair(DISPLAY_DIGIT_1, 0);
        Ui_ShowPair(DISPLAY_DIGIT_3, 0);
        return POINT_COLON;
    }
    return Countdown_Draw();
}


/* a day as DD.MM, a month as MM.YY, a year as 2026; returns the points */
static uint8_t draw_history_date(const history_entry_t *entry)
{
    if (temp_day == 0) {
        show_dashes();                  /* today's date is not known */
        return 0;
    }
    if (entry->day != 0) {
        Ui_ShowPair(DISPLAY_DIGIT_1, entry->day);
        Ui_ShowPair(DISPLAY_DIGIT_3, entry->month);
        return 0x02;
    }
    Ui_ShowPair(DISPLAY_DIGIT_3, entry->year);
    if (entry->month != 0) {
        Ui_ShowPair(DISPLAY_DIGIT_1, entry->month);
        return 0x02;
    }
    Ui_ShowPair(DISPLAY_DIGIT_1, 20);
    return 0;
}


/* the decimal point of digit 1 marks "alarm 1" and "minimum",
   the one of digit 4 "alarm 2" and "maximum", both together "average" */
static void draw(const rtc_time_t *now, bool rtc_ok, int16_t temperature)
{
    uint8_t days = 0;                   /* weekday LEDs, bit0 = Monday */
    uint8_t dp = 0;                     /* bit0 = digit 1 */

    switch (view) {
    case VIEW_TIME:
    case VIEW_DATE:
    case VIEW_YEAR:
        if (!rtc_ok) {
            show_dashes();
            break;
        }
        days = (uint8_t)(1u << (rtc_weekday(now->year, now->month, now->day) - 1));
        if (view == VIEW_TIME) {
            Ui_ShowPair(DISPLAY_DIGIT_1, now->hour);
            Ui_ShowPair(DISPLAY_DIGIT_3, now->min);
            dp = (now->sec & 1) ? 0 : POINT_COLON;      /* blinks */
        } else if (view == VIEW_DATE) {
            Ui_ShowPair(DISPLAY_DIGIT_1, now->day);
            Ui_ShowPair(DISPLAY_DIGIT_3, now->month);
            dp = 0x02;
        } else {
            Ui_ShowPair(DISPLAY_DIGIT_1, (uint8_t)(now->year / 100));
            Ui_ShowPair(DISPLAY_DIGIT_3, (uint8_t)(now->year % 100));
        }
        break;

    case VIEW_ALARM1:
    case VIEW_ALARM2:
        dp = Alarm_DrawView((uint8_t)(view - VIEW_ALARM1), &days);
        break;

    case VIEW_TEMP:
        dp = show_temperature(temperature);
        break;

    case VIEW_TEMP_MIN:
        dp = show_temperature(shown_value(view)) | 0x01;
        break;

    case VIEW_TEMP_MAX:
        dp = show_temperature(shown_value(view)) | 0x08;
        break;

    case VIEW_TEMP_AVG:
        dp = show_temperature(shown_value(view)) | 0x01 | 0x08;
        break;

    case VIEW_TIMER:
    case VIEW_COUNTDOWN:
        dp = draw_timer();
        break;
    }

    if (in_history()) {                 /* date or blinking value */
        history_entry_t entry;

        history_shown(&entry);
        if (entry.day != 0) {           /* a day: its weekday */
            days = (uint8_t)(1u << (rtc_weekday(2000 + entry.year, entry.month,
                                                entry.day) - 1));
        }
        if (label_count != 0) {
            dp = draw_history_date(&entry);
        } else if (!blink_on) {
            uint8_t i;

            for (i = DISPLAY_DIGIT_1; i <= DISPLAY_DIGIT_4; i++) {
                Display_SetSegments(i, 0);
            }
            dp = 0;
            days = 0;
        }
    }

    set_points(dp);
    Display_SetSegments(DISPLAY_DIGIT_DAY, days);
}


/* setting: blinks and redraws. Otherwise: every 200 ms, or at once after
   "redraw", reads RTC and temperature, saves changes and draws the view */
void Ui_Update(void)
{
    static uint8_t count;
    rtc_time_t now;
    int16_t temperature;
    bool rtc_ok;

    if (power_menu != POWER_CLOSED) {
        if (bright_edit && ++blink_count >= BLINK_HALF) {
            blink_count = 0;
            blink_on = !blink_on;
            redraw = true;
        }
        if (redraw) {
            redraw = false;
            draw_power();
        }
        return;
    }

    if (setting || Alarm_IsSetting()) {
        if (++blink_count >= BLINK_HALF) {
            blink_count = 0;
            blink_on = !blink_on;
            redraw = true;
        }
        if (redraw) {
            redraw = false;
            if (setting) {
                draw_setting();
            } else {
                set_points(Alarm_DrawSetting(blink_on));
            }
        }
        return;
    }

    if (label_count != 0) {
        if (--label_count == 0) {
            Ui_ShowSetting();               /* now the value, bright phase */
        }
    } else if (in_history() && ++blink_count >= BLINK_HALF) {
        blink_count = 0;
        blink_on = !blink_on;
        redraw = true;
    }

    if (view == VIEW_COUNTDOWN &&
        ++blink_count >= (Alarm_IsTimerRinging() ? MODE_BLINK : BLINK_HALF)) {
        blink_count = 0;
        blink_on = !blink_on;
    }

    if (!redraw && ++count < UPDATE_PERIOD) {
        if (view >= VIEW_TIMER) {           /* 1/100 s: draw it every time */
            set_points(draw_timer());
        }
        return;
    }
    count = 0;
    redraw = false;

    rtc_ok = rtc_get(&now) == 0 && now.month >= 1 && now.month <= 12;
    temperature = Sensors_GetTemperature();

    if (rtc_ok) {
        clock_hour = now.hour;
        check_new_day(&now);
        update_average(temperature, now.min);
    }
    update_min_max(temperature);
    state_save();

    draw(&now, rtc_ok, temperature);
}
