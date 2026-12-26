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
 * 976 Hz, on for "display_light" of 32 steps.
 *
 * BUFFERS
 * The main loop only writes display_segments (1 = segment on) and
 * display_brightness. The interrupt reads them at the start of each slot.
 */

#include <avr/io.h>
#include <util/atomic.h>
#include <stdbool.h>
#include "board.h"
#include "timer.h"
#include "display.h"
#include "display_isr.h"

#define SEGMENTS_DASH   DISPLAY_SEG_G           /* "-": only the middle segment */

/* segment patterns of 0 ... 9, bit 0 = segment A ... bit 6 = segment G */
static const uint8_t font[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

/* shared with the interrupt, single bytes: no locking needed */
volatile uint8_t display_segments[DISPLAY_DIGITS];
volatile uint8_t display_brightness[DISPLAY_DIGITS];
volatile uint8_t display_light;                 /* 0 = off ... 31 */
volatile bool display_uart_mode;                /* the digits are not multiplexed */
volatile uint8_t display_off_step = DISPLAY_NO_DIGIT;   /* see display_isr.h */

/* only used in the main loop */
static uint16_t display_number;
static bool number_changed;


/* blank display at full brightness, starts Timer0 and with it the multiplexer */
void Display_Init(void)
{
    uint8_t i;

    for (i = 0; i < DISPLAY_DIGITS; i++) {
        display_segments[i] = 0;
        display_brightness[i] = DISPLAY_BRIGHTNESS_MAX;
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
        display_segments[i] = pattern | (display_segments[i] & DISPLAY_SEG_DP);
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
        display_segments[DISPLAY_DIGIT_1 + i] = pattern[i];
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
            display_segments[digit] |= DISPLAY_SEG_DP;
        }
        else
        {
            display_segments[digit] &= (uint8_t)~DISPLAY_SEG_DP;
        }
    }
}


/* replaces all 8 segments of the digit, the decimal point included */
void Display_SetSegments(uint8_t digit, uint8_t segments)
{
    if (digit < DISPLAY_DIGITS) 
    {
        display_segments[digit] = segments;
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
        
        display_brightness[digit] = brightness;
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
    display_brightness[DISPLAY_DIGIT_1]   = brightness;
    display_brightness[DISPLAY_DIGIT_2]   = brightness;
    display_brightness[DISPLAY_DIGIT_3]   = brightness;
    display_brightness[DISPLAY_DIGIT_4]   = brightness;
    display_brightness[DISPLAY_DIGIT_AUX] = brightness;
    display_brightness[DISPLAY_DIGIT_DAY] = brightness;
}


/* the interrupt takes it over at the next slot */
void Display_SetLight(uint8_t level)
{
    if (level > DISPLAY_BRIGHTNESS_MAX) {
        level = DISPLAY_BRIGHTNESS_MAX;
    }
    display_light = level;
}


/* fixed levels, the interrupt leaves both ports alone from now on */
void Display_SetUartMode(void)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        display_uart_mode = true;
        display_off_step = DISPLAY_NO_DIGIT;    /* also for the present slot */
        PORTD &= (uint8_t)~DIGIT_ALL_MASK;
        PORTB = DISPLAY_SEG_DP;
        PORTD |= DIGIT_3_MASK;
    }
}


/* Display_Multiplexer(), the interrupt part: see display_isr.h */
