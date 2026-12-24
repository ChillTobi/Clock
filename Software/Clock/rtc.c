/* rtc.c: real-time clock driver. Made by the SimpleAVR code generator. */

/*
 * DS1307 on I2C, address 0x68
 *
 * REGISTERS (all numbers in BCD: high nibble = tens, low nibble = ones)
 *   0x00  seconds, bit 7 = CH "clock halt": 1 stops the oscillator
 *   0x01  minutes
 *   0x02  hours, bit 6 = 12 h mode, then bit 5 = PM
 *   0x03  day of the week 1 ... 7
 *   0x04  day of the month
 *   0x05  month
 *   0x06  year 00 ... 99
 *   0x07  control: 0x10 = 1 Hz square wave on SQW/OUT
 *   0x08 ... 0x3F  56 bytes of RAM, kept by the battery
 *
 * ACCESS
 * A write sends the register number followed by the data, a read sets the
 * register number first. The register pointer counts up by itself, so the
 * whole time is transferred in one access.
 *
 * All functions with a status return 0 if ok and 1 on an error.
 */

#include "rtc.h"
#include "system.h"
#include "i2c.h"

/* adapters to i2c.c: any error becomes 1 */
static inline uint8_t i2c_wr(uint8_t a, const uint8_t *d, uint8_t n)
{ return i2c_write_to(a, d, n) != 0; }
static inline uint8_t i2c_rd(uint8_t a, uint8_t reg, uint8_t *d, uint8_t n)
{ return i2c_read_reg(a, reg, d, n) != 0; }

/* binary 0 ... 99 <-> BCD */
static uint8_t bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static uint8_t dec(uint8_t v) { return (uint8_t)((v >> 4) * 10 + (v & 15)); }

/* n registers, starting at reg */
uint8_t rtc_read(uint8_t reg, uint8_t *d, uint8_t n) { return i2c_rd(RTC_ADDRESS, reg, d, n); }

/* at most 16 bytes: register number and data are sent in one buffer */
uint8_t rtc_write(uint8_t reg, const uint8_t *d, uint8_t n)
{
    uint8_t b[1 + 16];
    if (n > 16)
        return 1;
    b[0] = reg;
    for (uint8_t i = 0; i < n; i++)
        b[1 + i] = d[i];
    return i2c_wr(RTC_ADDRESS, b, (uint8_t)(n + 1));
}

/* one register */
static uint8_t put(uint8_t reg, uint8_t v) { return rtc_write(reg, &v, 1); }

/* Sakamoto's method, t[] holds the offset of each month. January and
   February count to the previous year because of the leap day.
   m: 1 ... 12, result 1 = Monday ... 7 = Sunday */
uint8_t rtc_weekday(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t t[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3)
        y--;
    uint8_t w = (uint8_t)((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);   /* 0 Sunday */
    return w ? w : 7;
}

/* reads all 7 time registers at once, so the values belong together;
   the masks remove the control bits. t is unchanged on an error */
uint8_t rtc_get(rtc_time_t *t)
{
    uint8_t b[7];
    if (rtc_read(0x00, b, 7))
        return 1;
    t->sec = dec(b[0] & 0x7F);
    t->min = dec(b[1] & 0x7F);
    if (b[2] & 0x40) {                  /* 12 h mode: to 24 h */
        uint8_t h = dec(b[2] & 0x1F) % 12;
        t->hour = (uint8_t)(h + ((b[2] & 0x20) ? 12 : 0));
    } else {
        t->hour = dec(b[2] & 0x3F);
    }
    t->wday = b[3] & 7;
    t->day = dec(b[4] & 0x3F);
    t->month = dec(b[5] & 0x1F);
    t->year = (uint16_t)(2000 + dec(b[6]));
    return 0;
}

/* writes all 7 time registers. A wday outside 1 ... 7 is calculated from
   the date */
uint8_t rtc_set(const rtc_time_t *t)
{
    uint8_t b[7];
    b[0] = bcd(t->sec % 60);   /* DS1307: CH = 0 starts the clock */
    b[1] = bcd(t->min % 60);
    b[2] = bcd(t->hour % 24);      /* 24 h mode */
    b[3] = t->wday >= 1 && t->wday <= 7 ? t->wday : rtc_weekday(t->year, t->month, t->day);
    b[4] = bcd(t->day);
    b[5] = bcd(t->month);
    b[6] = bcd((uint8_t)(t->year >= 2000 ? (t->year - 2000) % 100 : t->year % 100));
    if (rtc_write(0x00, b, 7))
        return 1;
    return 0;
}

/* 1: the clock is halted, or the RTC does not answer */
uint8_t rtc_lost_power(void)
{
    uint8_t s = 0x80;
    rtc_read(0x00, &s, 1);
    return (s & 0x80) != 0;            /* CH: the clock is halted */
}

/* switches to 24 h mode and turns on the 1 Hz output. It does not start a
   halted clock, that is done by rtc_set() */
uint8_t rtc_init(void)
{
    uint8_t s, h;
    if (rtc_read(0x00, &s, 1) || rtc_read(0x02, &h, 1))
        return 1;
    if (h & 0x40) {                     /* 12 h mode: to 24 h */
        uint8_t v = (uint8_t)(((h >> 4) & 1) * 10 + (h & 15)) % 12;
        put(0x02, bcd((uint8_t)(v + ((h & 0x20) ? 12 : 0))));
    }
    return put(0x07, 0x10);         /* SQW/OUT: 1hz */
}

/* battery backed RAM, addr 0 ... 55 (register 0x08 + addr); used by ui.c */
uint8_t rtc_ram_read(uint8_t addr, uint8_t *d, uint8_t n)
{
    if (addr + n > 56)
        return 1;
    return rtc_read((uint8_t)(0x08 + addr), d, n);
}

/* longer data is split into blocks of 16 bytes, see rtc_write() */
uint8_t rtc_ram_write(uint8_t addr, const uint8_t *d, uint8_t n)
{
    while (n) {
        uint8_t k = n > 16 ? 16 : n;
        if (addr + k > 56 || rtc_write((uint8_t)(0x08 + addr), d, k))
            return 1;
        addr = (uint8_t)(addr + k);
        d += k;
        n = (uint8_t)(n - k);
    }
    return 0;
}
