/*
 * display.h
 * Multiplexed 7-segment display with a software PWM for each digit
 *
 * Timebase: Timer0 overflow, 8 MHz / 256 = 31.25 kHz (32 µs)
 * Digit:    32 PWM steps = 1.024 ms (976 Hz)
 * Frame:    6 digits = 6.144 ms (163 Hz)
 */

#ifndef DISPLAY_H_
#define DISPLAY_H_

#include <stdint.h>

/* digit index */
#define DISPLAY_DIGIT_1         0
#define DISPLAY_DIGIT_2         1
#define DISPLAY_DIGIT_3         2
#define DISPLAY_DIGIT_4         3
#define DISPLAY_DIGIT_AUX       4
#define DISPLAY_DIGIT_DAY       5
#define DISPLAY_DIGITS          6

/* segment bits, 1 = on (same order as PB0..PB7) */
#define DISPLAY_SEG_A           0x01
#define DISPLAY_SEG_B           0x02
#define DISPLAY_SEG_C           0x04
#define DISPLAY_SEG_D           0x08
#define DISPLAY_SEG_E           0x10
#define DISPLAY_SEG_F           0x20
#define DISPLAY_SEG_G           0x40
#define DISPLAY_SEG_DP          0x80

#define DISPLAY_PWM_STEPS       32
#define DISPLAY_PWM_MAX_STEP       (DISPLAY_PWM_STEPS-1)
/* 0 = off ... 31 = full; the first step of each digit is always dark (no ghosting) */
#define DISPLAY_BRIGHTNESS_MAX  (DISPLAY_PWM_STEPS - 1)

/* call it once, after system_init() */
void Display_Init(void);

/* call it in the main loop */
void Display_Main(void);

/* one PWM step, only for the Timer0 overflow interrupt.
   Returns 0 when a new digit slot has started, otherwise 1 */
uint8_t Display_Multiplexer(void);

/* 0 ... 9999 on digit 1 (left) to digit 4, larger numbers show "----" */
void Display_SetNumber(uint16_t number);

/* temperature in 0.1 °C on digit 1 (sign) to digit 4,
   outside -99.9 ... 99.9 shows "----" */
void Display_SetTemperature(int16_t tenths);

/* segment pattern of the number 0 ... 9 */
uint8_t Display_DigitPattern(uint8_t value);

/* switches only the decimal point of a digit */
void Display_SetDecimalPoint(uint8_t digit, uint8_t on);

/* raw segment pattern of one digit, also for AUX and DAY */
void Display_SetSegments(uint8_t digit, uint8_t segments);

/* brightness 0 ... DISPLAY_BRIGHTNESS_MAX, larger values are limited */
void Display_SetBrightness(uint8_t digit, uint8_t brightness);

/* the same brightness for all digits, AUX and DAY included */
void Display_SetBrightnessAll(uint8_t brightness);

/* the LIGHT (LEDs on PC3, high = on), independent of the digits:
   0 = off ... DISPLAY_BRIGHTNESS_MAX, larger values are limited */
void Display_SetLight(uint8_t level);

/* UART mode, until the next reset: no multiplexing, DIGIT_3 and SEG_DP are on,
   PD0 and PD1 are not written any more. The tick of the scheduler goes on */
void Display_SetUartMode(void);

#endif /* DISPLAY_H_ */
