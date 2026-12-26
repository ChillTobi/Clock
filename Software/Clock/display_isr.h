/*
 * display_isr.h
 * The interrupt part of the display (see display.c), built directly into the
 * Timer0 interrupt in timer.c. A normal function in another file would cost a
 * call and more saved registers, 31250 times per second.
 *
 * Only for timer.c and display.c.
 */

#ifndef DISPLAY_ISR_H_
#define DISPLAY_ISR_H_

#include <avr/io.h>
#include <stdbool.h>
#include <stdint.h>
#include "board.h"
#include "display.h"

#define DIGIT_ALL_MASK  (DIGIT_1_MASK | DIGIT_2_MASK | DIGIT_3_MASK | \
                         DIGIT_4_MASK | DIGIT_AUX_MASK | DIGIT_DAY_MASK)

#define DISPLAY_NO_DIGIT        1       /* display_off_step: stays dark */

/* written by display.c, single bytes: no locking needed */
extern volatile uint8_t display_segments[DISPLAY_DIGITS];
extern volatile uint8_t display_brightness[DISPLAY_DIGITS];
extern volatile uint8_t display_light;          /* 0 = off ... 31 */
extern volatile bool display_uart_mode;         /* the digits are not multiplexed */

/* step in which the present digit goes off: its brightness + 1 */
extern volatile uint8_t display_off_step;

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
 * otherwise 1. Most calls only count and compare.
 */
static inline __attribute__((always_inline)) uint8_t Display_Multiplexer(void)
{
    static const uint8_t digit_mask[DISPLAY_DIGITS] = {     /* PORTD bits */
        DIGIT_1_MASK, DIGIT_2_MASK, DIGIT_3_MASK,
        DIGIT_4_MASK, DIGIT_AUX_MASK, DIGIT_DAY_MASK
    };
    static uint8_t pwm_step;        /* 0 ... 31 */
    static uint8_t slot;            /* 0 ... 5, the digit that has its turn */
    static uint8_t mask;            /* PORTD bit of this digit */
    static uint8_t light;           /* level of the LIGHT in this slot */
    uint8_t step = (pwm_step + 1) & DISPLAY_PWM_MAX_STEP;

    pwm_step = step;

    if (step == 0)
    {
        /* ---- LIGHT: on from step 0 to light - 1 ---- */
        light = display_light;
        if (light != 0)
        {
            DO_LED_PORT |= DO_LED_MASK;
        }

        /* ---- multiplexer: next time slot, 976 Hz ---- */
        if (!display_uart_mode)     /* there: only the tick */
        {
            uint8_t next = slot + 1;

            PORTD &= (uint8_t)~DIGIT_ALL_MASK;
            if (next >= DISPLAY_DIGITS)
            {
                next = 0;
            }
            slot = next;
            mask = digit_mask[next];
            PORTB = display_segments[next];
            /* 1 (off): never on, 32 (full): step 0 of the next slot ends it */
            display_off_step = display_brightness[next] + 1;
        }
        return 0;
    }

    if (step == light)
    {
        DO_LED_PORT &= (uint8_t)~DO_LED_MASK;
    }

    /* ---- software PWM inside the slot ---- */
    if (step == 1)
    {
        if (display_off_step != DISPLAY_NO_DIGIT)
        {
            PORTD |= mask;
        }
    }
    else if (step == display_off_step)
    {
        PORTD &= (uint8_t)~mask;
    }
    return 1;
}

#endif /* DISPLAY_ISR_H_ */
