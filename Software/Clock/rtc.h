/* rtc.h: DS1307 real-time clock on I2C. Made by the SimpleAVR code generator. */

/*
 * DS1307 register map, I2C address 0x68
 *
 * addr  register   bit7  bit6   bit5   bit4   bit3 ... bit0     range
 * 0x00  seconds    CH    tens (6-4)           ones              00-59
 * 0x01  minutes    0     tens (6-4)           ones              00-59
 * 0x02  hours      0     12/24  PM /   tens   ones              00-23
 *                               tens                            (1-12)
 * 0x03  weekday    0     0      0      0      0, day (2-0)      1-7
 * 0x04  date       0     0      tens (5-4)    ones              01-31
 * 0x05  month      0     0      0      tens   ones              01-12
 * 0x06  year       tens (7-4)                 ones              00-99
 * 0x07  control    OUT   0      0      SQWE   0 0 RS1 RS0
 * 0x08 - 0x3F      RAM, 56 bytes, battery backed
 *
 * CH     1: oscillator halted
 * 12/24  1: 12 hour mode, bit 5 is then PM
 * OUT    level of SQW/OUT while SQWE = 0
 * SQWE   1: square wave on SQW/OUT
 * RS1:0  00 = 1 Hz, 01 = 4096 Hz, 10 = 8192 Hz, 11 = 32768 Hz
 *
 * RAM used by this project (ui.c, alarms: alarm.c); rtc_ram_read/write() address 0 = 0x08
 * 0x08         magic byte of the power settings (0x3C)
 * 0x09         power mode: 0 on, 1 off at night, 2 power save
 * 0x0A         display brightness 1 - 31, 0 = automatic
 * 0x0B - 0x17  free
 * 0x18         magic byte of the state (0x5D)
 * 0x19         LIGHT level 1 - 31
 * 0x1A - 0x1C  date of today's values: day, month, year
 * 0x1D - 0x1E  minimum temperature, 0.1 °C, low byte first
 * 0x1F - 0x20  maximum temperature, 0.1 °C, low byte first
 * 0x21 - 0x24  sum of the temperature samples, low byte first
 * 0x25 - 0x26  number of samples
 * 0x27         free
 * 0x28         magic byte of the alarms (0xA9)
 * 0x29 - 0x32  alarm 1: hour, minute, days, output, on-time s, min, h,
 *              fade, volume, LIGHT maximum (0 = off)
 * 0x33 - 0x3C  alarm 2: the same
 * 0x3D - 0x3F  free (the temperature history is in the EEPROM)
 */

#ifndef RTC_H
#define RTC_H

#include <stdint.h>

#define RTC_ADDRESS 0x68
#define RTC_DS1307 1

typedef struct {
    uint8_t sec, min, hour;     /* 0..59, 0..59, 0..23 */
    uint8_t wday;               /* 1..7, the day of the week (1 = Monday, as you like) */
    uint8_t day, month;         /* 1..31, 1..12 */
    uint16_t year;              /* 2000..2099 */
} rtc_time_t;

/* Call after system_init(): starts the oscillator; 0 ok, 1 the clock does not answer */
uint8_t rtc_init(void);
uint8_t rtc_get(rtc_time_t *t);         /* 0 ok, 1 error */
uint8_t rtc_set(const rtc_time_t *t);   /* 0 ok, 1 error; clears the power-lost flag */
/* 1: the time stopped (first power-up or the battery ran out) and needs rtc_set() */
uint8_t rtc_lost_power(void);
/* the day of the week from the date: 1 Monday .. 7 Sunday */
uint8_t rtc_weekday(uint16_t year, uint8_t month, uint8_t day);
uint8_t rtc_read(uint8_t reg, uint8_t *d, uint8_t n);       /* registers */
uint8_t rtc_write(uint8_t reg, const uint8_t *d, uint8_t n);

/* the 56 bytes of battery-backed RAM (address 0..55) */
uint8_t rtc_ram_read(uint8_t addr, uint8_t *d, uint8_t n);
uint8_t rtc_ram_write(uint8_t addr, const uint8_t *d, uint8_t n);

#endif
