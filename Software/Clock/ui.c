/*
 * ui.c
 * User interface: buttons, views, time setting and AUX LEDs
 *
 * Two entry points, both called by the scheduler every 6.144 ms:
 *   Ui_Buttons()  evaluates the buttons and changes the state
 *   Ui_Update()   shows the state on the display
 * The state is the current view, or the field being set while "setting".
 *
 * The alarms, their setting and the ringing are in alarm.c.
 *
 * Short presses of SW1 / SW2 act on the release, so that SW1 + SW2 can be
 * held for the time setting without changing the view first.
 *
 * In the temperature views SW3 goes back one day (up to 7, then today
 * again). A past day blinks, SW2 switches minimum / maximum / average.
 *
 * Kept in the battery backed RAM of the RTC: alarms, AUX level and the
 * minimum / maximum / average temperature of today.
 * Kept in the EEPROM: the same values of the last 7 days, written once at
 * the end of each day.
 */

#include <avr/io.h>
#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "system.h"
#include "rtc.h"
#include "display.h"
#include "sensors.h"
#include "sync.h"
#include "dcf77.h"
#include "ui.h"
#include "alarm.h"

/* times in calls of 6.144 ms, more in ui.h */
#define HOLD_LONG           326         /* 2 s */
#define BLINK_HALF          41          /* 250 ms on, 250 ms off: 2 Hz */
#define IDLE_TIMEOUT        1628        /* 10 s without a button */

#define AUX_LEVEL_MAX       31
#define AUX_LEVEL_DEFAULT   5

/* LEDs on the AUX digit, as wired on the LED board (LED_Board.kicad_sch) */
#define COLON_LEDS          (DISPLAY_SEG_A | DISPLAY_SEG_B)     /* top, bottom */
#define ALARM1_LED          DISPLAY_SEG_D
#define ALARM2_LED          DISPLAY_SEG_E
#define SYNC_LEDS           (DISPLAY_SEG_F | DISPLAY_SEG_G)     /* one word */
#define DEGREE_LED          DISPLAY_SEG_C                       /* upper dot */
#define SYNC_BLINK          81          /* 0.5 s on, 0.5 s off */

/* RTC RAM: 16 ... 30 state, 32 ... 50 alarms (alarm.c) */
#define STATE_ADDRESS       16
#define STATE_MAGIC         0x5D        /* change it with the RAM layout */

/* EEPROM */
#define HISTORY_MAGIC       0xE6        /* change it with history_t */
#define HISTORY_DAYS        7
#define HISTORY_EMPTY       0xFFFFFFFFUL

/* what the display shows; the order is the order of the button presses */
typedef enum {
    VIEW_TIME, VIEW_DATE, VIEW_YEAR, VIEW_ALARM1, VIEW_ALARM2,     /* SW1 */
    VIEW_TEMP, VIEW_TEMP_MIN, VIEW_TEMP_MAX, VIEW_TEMP_AVG         /* SW2 */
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

static uint8_t aux_level = AUX_LEVEL_DEFAULT;   /* kept while off */
static bool aux_on;

static bool colon;                              /* set by set_points() */
static bool degree;

static int16_t temp_min = SENSORS_TEMP_ERROR;
static int16_t temp_max = SENSORS_TEMP_ERROR;
static uint8_t temp_day;                        /* date of min and max */
static uint8_t temp_month;
static uint8_t temp_year;                       /* 0 ... 99 */

/* one finished day with its date, in no particular order */
typedef struct {
    uint8_t day, month, year;                   /* day 0: unused */
    uint32_t values;                            /* see pack_today() */
} record_t;

typedef struct {
    uint8_t magic;
    record_t record[HISTORY_DAYS];
} history_t;

static history_t history;                       /* copy in the SRAM */
static history_t EEMEM history_eeprom;
static uint8_t days_back;                       /* shown day, 0 = today */

static int32_t temp_sum;                       /* for the average: one */
static uint16_t temp_count;                     /* sample per minute */
static uint8_t temp_minute = 0xFF;              /* minute of the last sample */

/* what is kept in the RTC RAM besides the alarms */
typedef struct {
    uint8_t magic, aux_level, day, month, year;
    int16_t temp_min, temp_max;
    int32_t temp_sum;
    uint16_t temp_count;
} state_t;                                      /* at most 16 bytes */

static state_t stored;                          /* last content of the RAM */


/* ---- AUX LEDs: OC0A ---- */

/* brings the PWM output in line with the running alarm, aux_on and aux_level */
void Ui_AuxApply(void)
{
    if (Alarm_IsRinging()) {
        return;                                 /* the sound has the output */
    }
    if (Alarm_IsOut1On()) {                     /* OUT1 of an alarm: full on */
        OCR0A = 255;
        TCCR0A |= _BV(COM0A1);
    } else if (aux_on) {
        OCR0A = (uint8_t)((aux_level * 255u) / AUX_LEVEL_MAX);
        TCCR0A |= _BV(COM0A1);
    } else {
        TCCR0A &= (uint8_t)~_BV(COM0A1);        /* a duty of 0 would still glow */
        PWM_OUT_PORT &= (uint8_t)~PWM_OUT_MASK;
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

    if (state.aux_level >= 1 && state.aux_level <= AUX_LEVEL_MAX) {
        aux_level = state.aux_level;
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
        STATE_MAGIC, aux_level, temp_day, temp_month, temp_year,
        temp_min, temp_max, temp_sum, temp_count
    };

    if (memcmp(&state, &stored, sizeof(state)) != 0 &&
        rtc_ram_write(STATE_ADDRESS, (const uint8_t *)&state, sizeof(state)) == 0) {
        stored = state;
    }
}


/* ---- history in the EEPROM ---- */

/* at startup; an erased or unused EEPROM gives an empty history */
static void history_load(void)
{
    eeprom_read_block(&history, &history_eeprom, sizeof(history));

    if (history.magic != HISTORY_MAGIC) {
        memset(&history, 0, sizeof(history));   /* all records unused */
        history.magic = HISTORY_MAGIC;
    }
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


/* switches the display off or to its brightness: a manual value is used as it
   is, "Auto" follows the light sensor. While the brightness is being set the
   display shows the new choice */
static void apply_brightness(void)
{
    static uint8_t applied = 0xFF;
    uint8_t automatic = dim(DISPLAY_BRIGHTNESS_MAX);    /* keeps following */
    uint8_t chosen = bright_edit ? bright_new : brightness;
    uint8_t level = (chosen == BRIGHTNESS_AUTO) ? automatic : chosen;
    bool night = clock_hour >= NIGHT_START || clock_hour < NIGHT_END;
    uint8_t limit = thermal_limit();

    dark = quiet >= WAKE_TIME &&
           (power_mode == MODE_POWER_SAVE ||
            (power_mode == MODE_NIGHT_OFF && night));

#if BATTERY_MODE_ENABLE
    /* overrides the power mode, the stored setting stays as it is */
    if (Sensors_IsBatteryPowered()) {
        dark = quiet >= WAKE_TIME_BATTERY;
        if (chosen == BRIGHTNESS_AUTO) {
            level = DISPLAY_BRIGHTNESS_MAX; /* no light measurement */
        }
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
           follow the values which are not saved yet
   sync    DCF77 signal: blinks until the time was received, then stays on */
static void show_aux_leds(void)
{
    static uint8_t blink;
    uint8_t leds = 0;

    if (Alarm_HasDays(0)) {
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
    if (++blink >= 2 * SYNC_BLINK) {
        blink = 0;
    }
    if (Sync_GetSource() == SYNC_DCF77 &&
        (Dcf77_IsReceived() || blink < SYNC_BLINK)) {
        leds |= SYNC_LEDS;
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


#if BATTERY_MODE_ENABLE

/* not while a button is pressed: it has not been handled yet after a wake up */
bool Ui_CanSleep(void)
{
    return Sensors_IsBatteryPowered() && dark && quiet >= WAKE_TIME_BATTERY &&
           !aux_on && !Alarm_IsActive() &&
           Sensors_GetButtons() == SENSORS_NO_BUTTON;
}


/* "dark" stays set, so the press which woke does nothing else */
void Ui_Wake(void)
{
    redraw = true;
}
#endif


/* prepares the AUX PWM, starts a stopped RTC and restores the stored data */
void Ui_Init(void)
{
    uint8_t seconds;

    /* fast PWM, OC0A off; the overflow stays at 31.25 kHz */
    TCCR0A = _BV(WGM01) | _BV(WGM00);
    Ui_AuxApply();

    /* a stopped clock is started with a default time */
    /* not rtc_lost_power(): it also says so if the RTC does not answer, then a
       single I2C error would overwrite the time */
    if (rtc_read(0x00, &seconds, 1) == 0 && (seconds & 0x80) != 0) {    /* CH */
        const rtc_time_t start = { 0, 0, 0, 0, 1, 1, 2000 };
        rtc_set(&start);
    }

    Alarm_Init();
    state_load();
    history_load();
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
    days_back = 0;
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
    } else if (button == SENSORS_SW1) {
        view = (view < VIEW_ALARM2) ? (view_t)(view + 1) : VIEW_TIME;
        days_back = 0;
        redraw = true;
    } else if (button == SENSORS_SW2) {
        if (view < VIEW_TEMP) {
            view = VIEW_TEMP;
            days_back = 0;
        } else if (view < VIEW_TEMP_AVG) {
            view = (view_t)(view + 1);
        } else {
            /* a past day has no "present temperature" */
            view = days_back ? VIEW_TEMP_MIN : VIEW_TEMP;
        }
        Ui_ShowSetting();                   /* starts in the bright phase */
    } else if (button == SENSORS_SW3 && view >= VIEW_TEMP) {
        days_back = (days_back < HISTORY_DAYS) ? days_back + 1 : 0;
        if (days_back && view == VIEW_TEMP) {
            view = VIEW_TEMP_MIN;
        }
        Ui_ShowSetting();
    }
}


/* SW3: on, held: brighter. SW4 held: darker. Both: off.
   pressed: the buttons that are new in this call */
static void aux_buttons(uint8_t buttons, uint8_t pressed)
{
    static uint8_t hold;
    static bool locked;         /* after SW3 + SW4: wait until both are released */
    const uint8_t both = SENSORS_SW3 | SENSORS_SW4;

    if ((buttons & both) == 0) {
        locked = false;
        hold = 0;
        return;
    }

    if ((buttons & both) == both) {
        locked = true;
        aux_on = false;
        Ui_AuxApply();
        return;
    }

    if (locked) {
        return;
    }

    if (buttons & SENSORS_SW3) {
        if (pressed & SENSORS_SW3) {
            hold = 0;
            aux_on = true;
            Ui_AuxApply();
        } else if (++hold >= HOLD_DELAY) {
            hold = HOLD_DELAY - HOLD_STEP;
            if (aux_level < AUX_LEVEL_MAX) {
                aux_level++;
                Ui_AuxApply();
            }
        }
    } else {                    /* SW4 */
        if (pressed & SENSORS_SW4) {
            hold = 0;           /* first step after 100 ms: time to add SW3 */
        } else if (++hold >= HOLD_STEP) {
            hold = 0;
            if (aux_on && aux_level > 1) {
                aux_level--;
                Ui_AuxApply();
            }
        }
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
    days_back = 0;
    redraw = true;
}


/*
 * Turns the debounced button state into actions:
 *   10 s nothing pressed   back to the time, setting discarded
 *   2 s SW1 + SW2          start the time setting
 *   2 s SW1 + SW3          start the alarm setting
 *   2 s SW1 while setting  apply
 *   all released           short press of SW1 or SW2, if no other button
 *                          was involved and no long press was executed
 *                          (SW3 too, in the temperature views)
 * SW2 / SW3 change the value while setting. Otherwise SW3 / SW4 control the
 * AUX LEDs; in the temperature views SW3 alone goes back in the history.
 */
void Ui_Buttons(void)
{
    static uint8_t previous;
    static uint8_t seen;            /* all buttons since the last release */
    static bool consumed;           /* a long press was executed */
    static uint16_t held;           /* time without a change */
    static uint16_t idle;           /* time without a button */
    static bool aux_on_before;      /* AUX before the buttons were pressed */
    static uint8_t aux_level_before;
    static bool woke;               /* this press has woken the display */
    static bool silenced;           /* this press has stopped an alarm sound */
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

    /* a press on a dark display only wakes it: no short press action */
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
        silenced = true;
        consumed = true;
    }
    if (alarm & ALARM_STARTED) {    /* unsaved settings are lost */
        close_menus();
        quiet = 0;
    }
    if (Alarm_IsRinging()) {
        quiet = 0;                  /* the display stays on */
    }

    /* timeout: back to the time, a time setting is discarded */
    if (buttons != SENSORS_NO_BUTTON) {
        idle = 0;
    } else if (idle < IDLE_TIMEOUT && ++idle == IDLE_TIMEOUT) {
        close_menus();
    }

    if (held == HOLD_LONG && !consumed) {
        bool idle_mode = !setting && !Alarm_IsSetting() && power_menu == POWER_CLOSED;

        if (idle_mode && buttons == (SENSORS_SW1 | SENSORS_SW4)) {
            consumed = true;
            /* SW4 pressed a moment before SW1 has dimmed the LEDs */
            aux_on = aux_on_before;
            aux_level = aux_level_before;
            Ui_AuxApply();
            power_menu = POWER_ITEM_ON;
            bright_edit = false;
            days_back = 0;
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
            /* SW3 pressed a moment before SW1 has switched the LEDs */
            aux_on = aux_on_before;
            aux_level = aux_level_before;
            Ui_AuxApply();
            days_back = 0;
            Alarm_StartSetting();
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
        if (!consumed && !woke) {
            short_press(seen);      /* ignores combinations */
        }
        seen = 0;
        consumed = false;
        woke = false;
        silenced = false;
        aux_on_before = aux_on;
        aux_level_before = aux_level;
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
    } else if (!silenced && (buttons & (SENSORS_SW1 | SENSORS_SW2)) == 0 &&
               (view < VIEW_TEMP || buttons != SENSORS_SW3)) {
        aux_buttons(buttons, pressed);
    }

    Alarm_UpdatePreview();
    apply_brightness();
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


/* days since 01.01.2000, year: 0 ... 99 */
static uint16_t day_number(uint8_t year, uint8_t month, uint8_t day)
{
    static const uint16_t before[12] =
        { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
    uint16_t number = year * 365u + (year + 3) / 4 + before[month - 1] + day - 1;

    if (month > 2 && (year % 4) == 0) {
        number++;
    }
    return number;
}


/* today's values in 32 bit: bit 0-10 minimum + 40.0 °C, bit 11-20 maximum
   - minimum, bit 21-30 average - minimum (all in 0.1 °C) */
static uint32_t pack_today(void)
{
    int16_t mean = average();
    uint16_t span, above;

    if (temp_min == SENSORS_TEMP_ERROR) {
        return HISTORY_EMPTY;
    }
    if (mean == SENSORS_TEMP_ERROR) {
        mean = temp_min;
    }
    span = temp_max - temp_min;
    above = mean - temp_min;
    if (span > 1023) {
        span = 1023;
    }
    if (above > 1023) {
        above = 1023;
    }
    return (uint32_t)(temp_min + 400) | ((uint32_t)span << 11) |
           ((uint32_t)above << 21);
}


/* values of the given date; records with other dates are neglected */
static uint32_t history_find(uint16_t date)
{
    uint8_t i;

    for (i = 0; i < HISTORY_DAYS; i++) {
        const record_t *r = &history.record[i];

        if (r->day != 0 && day_number(r->year, r->month, r->day) == date) {
            return r->values;
        }
    }
    return HISTORY_EMPTY;
}


/* minimum, maximum or average of the shown day */
static int16_t day_value(view_t which)
{
    uint32_t packed;
    int16_t value;

    if (days_back == 0) {
        if (which == VIEW_TEMP_MIN) {
            return temp_min;
        }
        return (which == VIEW_TEMP_MAX) ? temp_max : average();
    }

    packed = HISTORY_EMPTY;
    if (temp_day != 0) {
        uint16_t today = day_number(temp_year, temp_month, temp_day);

        if (today >= days_back) {
            packed = history_find(today - days_back);
        }
    }
    if (packed == HISTORY_EMPTY) {
        return SENSORS_TEMP_ERROR;              /* shows "----" */
    }
    value = (int16_t)(packed & 0x7FF) - 400;
    if (which == VIEW_TEMP_MAX) {
        value += (packed >> 11) & 0x3FF;
    } else if (which == VIEW_TEMP_AVG) {
        value += (packed >> 21) & 0x3FF;
    }
    return value;
}


/* stores the finished day (temp_day ...) with its date in the EEPROM. It
   replaces the record of the same date, or else an unused or outdated one
   (not within the 7 days which end with this date). Writing takes some
   10 ms, the display keeps running */
static void history_add_today(void)
{
    uint16_t date = day_number(temp_year, temp_month, temp_day);
    uint8_t slot = HISTORY_DAYS;                /* none found yet */
    uint8_t i;

    for (i = 0; i < HISTORY_DAYS; i++) {
        const record_t *r = &history.record[i];
        uint16_t other = (r->day != 0) ? day_number(r->year, r->month, r->day) : 0;

        if (r->day != 0 && other == date) {
            slot = i;
            break;
        }
        if (slot == HISTORY_DAYS &&
            (r->day == 0 || other > date || date - other >= HISTORY_DAYS)) {
            slot = i;
        }
    }
    if (slot == HISTORY_DAYS) {
        return;                                 /* can't happen */
    }

    history.record[slot].day = temp_day;
    history.record[slot].month = temp_month;
    history.record[slot].year = temp_year;
    history.record[slot].values = pack_today();

    eeprom_update_block(&history, &history_eeprom, sizeof(history));
}


/* at a new date: the old day goes into the history, today starts again */
static void check_new_day(const rtc_time_t *now)
{
    uint8_t year = (uint8_t)(now->year - 2000);

    if (now->day == temp_day && now->month == temp_month && year == temp_year) {
        return;
    }

    /* not: nothing stored yet, the clock was not set (year 2000), a date set
       backwards, or no temperature */
    if (temp_day != 0 && temp_year != 0 && temp_min != SENSORS_TEMP_ERROR &&
        day_number(year, now->month, now->day) >
        day_number(temp_year, temp_month, temp_day)) {
        history_add_today();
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
        dp = show_temperature(day_value(view)) | 0x01;
        break;

    case VIEW_TEMP_MAX:
        dp = show_temperature(day_value(view)) | 0x08;
        break;

    case VIEW_TEMP_AVG:
        dp = show_temperature(day_value(view)) | 0x01 | 0x08;
        break;
    }

    if (days_back != 0) {               /* a past day: weekday and blinking */
        if (rtc_ok) {
            uint8_t today = rtc_weekday(now->year, now->month, now->day) - 1;

            days = (uint8_t)(1u << ((today + 7 - days_back) % 7));
        }
        if (!blink_on) {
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

    if (days_back != 0 && ++blink_count >= BLINK_HALF) {
        blink_count = 0;
        blink_on = !blink_on;
        redraw = true;
    }

    if (!redraw && ++count < UPDATE_PERIOD) {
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
