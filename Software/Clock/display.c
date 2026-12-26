/*
 * display.c
 * Common cathode display
 * Segments: PORTB, high = on, feeds the anodes through 150R (R1 ... R8)
 * Digits:   PD0..PD5, high = on, U5 (ULN2803A) switches the cathodes to GND
 *
 * MULTIPLEXING
 * All digits share the segment lines, only one digit is on at a time. The 6
 * digits (4 x 7 segment, AUX LEDs, DAY LEDs) take turns fast enough that they
 * seem to be on together.
 *
 *   slot     0       1       2       3       4      5      0 ...
 *          DIGIT1  DIGIT2  DIGIT3  DIGIT4   AUX    DAY
 *          |<-1.024 ms->|
 *          |<------------- frame: 6.144 ms = 163 Hz -------------->|
 *
 * BRIGHTNESS (software PWM)
 * Each slot has 32 steps of 32 µs. Step 0 is dark and changes the segments,
 * so nothing of the previous digit is visible (ghosting). Then the digit is
 * on for "brightness" steps:
 *
 *   step        0 1 2 3 4 ...              31
 *   level 3     _ # # # _ _ _ _ _ _ _ _ _ _
 *
 * LIGHT
 * The LEDs on PC3 (DO_LED, high = on) use the same 32 steps, but in every slot:
 * 976 Hz, on for "light_level" of 32 steps.
 *
 * BUFFERS
 * The main loop only writes segment_buffer (1 = segment on) and
 * brightness_buffer. The interrupt reads them at the start of each slot.
 */

#include <avr/io.h>
#include <util/atomic.h>
#include <stdbool.h>
#include "board.h"
#include "timer.h"
#include "display.h"

#define DIGIT_ALL_MASK  (DIGIT_1_MASK | DIGIT_2_MASK | DIGIT_3_MASK | \
                         DIGIT_4_MASK | DIGIT_AUX_MASK | DIGIT_DAY_MASK)

#define SEGMENTS_DASH   DISPLAY_SEG_G           /* "-": only the middle segment */

/* PORTD bit of each slot, index = DISPLAY_DIGIT_x */
static const uint8_t digit_mask[DISPLAY_DIGITS] = {
    DIGIT_1_MASK, DIGIT_2_MASK, DIGIT_3_MASK,
    DIGIT_4_MASK, DIGIT_AUX_MASK, DIGIT_DAY_MASK
};

/* segment patterns of 0 ... 9, bit 0 = segment A ... bit 6 = segment G */
static const uint8_t font[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

/* shared with the interrupt, single bytes: no locking needed */
static volatile uint8_t segment_buffer[DISPLAY_DIGITS];
static volatile uint8_t brightness_buffer[DISPLAY_DIGITS];
static volatile uint8_t light_level;            /* 0 = off ... 31 */
static volatile bool uart_mode;                 /* the digits are not multiplexed */

/* only used in the main loop */
static uint16_t display_number;
static bool number_changed;


/* blank display at full brightness, starts Timer0 and with it the multiplexer */
void Display_Init(void)
{
    uint8_t i;

    for (i = 0; i < DISPLAY_DIGITS; i++) {
        segment_buffer[i] = 0;
        brightness_buffer[i] = DISPLAY_BRIGHTNESS_MAX;
    }

    timer0_start();                 /* the overflow interrupt is already enabled */
}


/* converts a number from Display_SetNumber() into segments. Done here because
   the divisions take time */
void Display_Main(void)
{
    uint16_t value;
    uint8_t i;

    if (!number_changed) {
        return;
    }
    number_changed = false;

    value = display_number;

    /* from the right (digit 4) to the left (digit 1), the decimal points stay */
    for (i = DISPLAY_DIGIT_4 + 1; i-- > 0; ) 
    {
        uint8_t pattern = SEGMENTS_DASH;

        if (display_number <= 9999) {
            pattern = font[value % 10];
            value /= 10;
        }
        segment_buffer[i] = pattern | (segment_buffer[i] & DISPLAY_SEG_DP);
    }
}


/* only stores the number, Display_Main() shows it */
void Display_SetNumber(uint16_t number)
{
    display_number = number;
    number_changed = true;
}


/* digit 1: sign, digits 2 ... 4: value with one decimal, e.g. 235 -> " 23.5" */
void Display_SetTemperature(int16_t tenths)
{
    uint8_t pattern[4] = { SEGMENTS_DASH, SEGMENTS_DASH, SEGMENTS_DASH, SEGMENTS_DASH };
    uint8_t i;

    if (tenths >= -999 && tenths <= 999) {
        uint16_t value = (tenths < 0) ? -tenths : tenths;

        pattern[0] = (tenths < 0) ? DISPLAY_SEG_G : 0;          /* sign */
        pattern[1] = (value >= 100) ? font[value / 100] : 0;    /* no leading zero */
        pattern[2] = font[(value / 10) % 10] | DISPLAY_SEG_DP;
        pattern[3] = font[value % 10];
    }

    number_changed = false;     /* a pending number must not overwrite it */

    for (i = 0; i < 4; i++) {
        segment_buffer[DISPLAY_DIGIT_1 + i] = pattern[i];
    }
}


/* for views which put their segments together themselves */
uint8_t Display_DigitPattern(uint8_t value)
{
    return font[value % 10];
}


/* the other segments of the digit stay as they are */
void Display_SetDecimalPoint(uint8_t digit, uint8_t on)
{
    if (digit < DISPLAY_DIGITS)
    {
        if (on)
        {
            segment_buffer[digit] |= DISPLAY_SEG_DP;
        }
        else
        {
            segment_buffer[digit] &= (uint8_t)~DISPLAY_SEG_DP;
        }
    }
}


/* replaces all 8 segments of the digit, the decimal point included */
void Display_SetSegments(uint8_t digit, uint8_t segments)
{
    if (digit < DISPLAY_DIGITS) 
    {
        segment_buffer[digit] = segments;
    }
}


/* on-time of one digit in PWM steps, 0 = off. Used from its next slot on */
void Display_SetBrightness(uint8_t digit, uint8_t brightness)
{
    if (digit < DISPLAY_DIGITS) 
    {
        if(brightness > DISPLAY_PWM_MAX_STEP)
        {
            brightness= DISPLAY_PWM_MAX_STEP;     
        }
        
        brightness_buffer[digit] = brightness;
    }
}


/* the same for all six digits, used for dimming and switching the display off */
void Display_SetBrightnessAll(uint8_t brightness)
{
   if(brightness > DISPLAY_PWM_MAX_STEP)
    {
        brightness= DISPLAY_PWM_MAX_STEP;     
    }

    /* no loop: faster */
    brightness_buffer[DISPLAY_DIGIT_1]   = brightness;
    brightness_buffer[DISPLAY_DIGIT_2]   = brightness;
    brightness_buffer[DISPLAY_DIGIT_3]   = brightness;
    brightness_buffer[DISPLAY_DIGIT_4]   = brightness;
    brightness_buffer[DISPLAY_DIGIT_AUX] = brightness;
    brightness_buffer[DISPLAY_DIGIT_DAY] = brightness;
}


/* the interrupt takes it over at the next slot */
void Display_SetLight(uint8_t level)
{
    if (level > DISPLAY_BRIGHTNESS_MAX) {
        level = DISPLAY_BRIGHTNESS_MAX;
    }
    light_level = level;
}


/* fixed levels, the interrupt leaves both ports alone from now on */
void Display_SetUartMode(void)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        uart_mode = true;
        PORTD &= (uint8_t)~DIGIT_ALL_MASK;
        PORTB = DISPLAY_SEG_DP;
        PORTD |= DIGIT_3_MASK;
    }
}


/*
 * Called by Timer0 at 31.25 kHz, two levels:
 *
 * multiplexer (976 Hz): every 32 calls the next time slot starts
 *     slot 0      1      2      3      4    5
 *          DIGIT1 DIGIT2 DIGIT3 DIGIT4 AUX  DAY     each digit: 163 Hz
 *
 * software PWM (31.25 kHz): the 32 steps inside one slot
 *     step 0: dark, change the digit
 *     step 1 ... brightness: the digit of this slot is on
 *
 * returns 0 when a new slot has started (976 Hz, the tick of the scheduler),
 * otherwise 1
 */
uint8_t Display_Multiplexer(void)
{
    static uint8_t pwm_step;        /* 0 ... 31 */
    static uint8_t slot;            /* 0 ... 5, the digit that has its turn */
    static uint8_t level;           /* brightness of this digit */
    static uint8_t light;           /* level of the LIGHT in this slot */
    uint8_t retVal= 1;

    pwm_step = (pwm_step + 1) & DISPLAY_PWM_MAX_STEP;

    /* ---- LIGHT: on from step 0 to light - 1 ---- */
    if (pwm_step == 0)
    {
        light = light_level;
        if (light != 0)
        {
            DO_LED_PORT |= DO_LED_MASK;
        }
    }
    else if (pwm_step == light)
    {
        DO_LED_PORT &= (uint8_t)~DO_LED_MASK;
    }

    if (uart_mode)                  /* only the tick */
    {
        return (pwm_step == 0) ? 0 : 1;
    }

    if (pwm_step == 0)
    {
        /* ---- multiplexer: next time slot, 976 Hz ---- */
        PORTD &= (uint8_t)~DIGIT_ALL_MASK;

        if (++slot >= DISPLAY_DIGITS)
        {
            slot = 0;
        }
        PORTB = segment_buffer[slot];
        level = brightness_buffer[slot];

        retVal= 0;
    }
    /* ---- software PWM inside the slot ---- */
    else if (pwm_step == 1)
    {
        if (level != 0)
        {
            PORTD |= digit_mask[slot];
        }
    }
    else if (pwm_step == (uint8_t)(level + 1))
    {
        PORTD &= (uint8_t)~digit_mask[slot];
    }

    return retVal;
}
