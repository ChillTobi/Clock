/*
 * history.c
 * Temperature history in the EEPROM
 *
 * CONTENT: minimum, maximum and average of
 *   the last 31 days, 12 months and 10 years
 * Each value has 16 bit in 0.1 °C (23.5 °C = 235). With the date, the number of
 * days and a checksum a record has 11 bytes, all 53 records have 583 bytes.
 *
 * PLACES: each record has a fixed place, a new one replaces the oldest:
 *   day:    day number % 31      month: month - 1      year: year % 10
 * Reading compares the date in the record, so outdated data is never used.
 *
 * WRITING: only once a day, when the day is over (History_AddDay()):
 *   1. the record of the day
 *   2. its month, calculated again from the stored days of this month
 *   3. its year, calculated again from the stored months of this year; a month
 *      counts as much as it has days
 * So a month or year which is not over contains its finished days until now.
 * A year needs 365 writes of the same place, the EEPROM is made for 100000.
 *
 * CHECKSUM: erased, half written or foreign data is ignored.
 */

#include "history.h"

#include <avr/eeprom.h>
#include <util/crc16.h>

#define CHECK_START         0x5A        /* change it with record_t */

typedef struct {
    history_entry_t entry;
    uint8_t count;                      /* month: number of days, else 1 */
    uint8_t check;                      /* must be the last */
} record_t;

static record_t EEMEM days_eeprom[HISTORY_DAYS];
static record_t EEMEM months_eeprom[HISTORY_MONTHS];
static record_t EEMEM years_eeprom[HISTORY_YEARS];


uint16_t History_DayNumber(uint8_t year, uint8_t month, uint8_t day)
{
    static const uint16_t before[12] =
        { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
    uint16_t number = year * 365u + (year + 3) / 4 + before[month - 1] + day - 1;

    if (month > 2 && (year % 4) == 0) {
        number++;
    }
    return number;
}


/* ---- records ---- */

/* CRC over everything except the checksum itself */
static uint8_t checksum(const record_t *record)
{
    const uint8_t *data = (const uint8_t *)record;
    uint8_t crc = CHECK_START;
    uint8_t i;

    for (i = 0; i < sizeof(*record) - 1; i++) {
        crc = _crc_ibutton_update(crc, data[i]);
    }
    return crc;
}


/* the place for this date */
static record_t *place(const history_entry_t *date)
{
    if (date->day != 0) {
        return &days_eeprom[History_DayNumber(date->year, date->month, date->day)
                            % HISTORY_DAYS];
    }
    if (date->month != 0) {
        return &months_eeprom[date->month - 1];
    }
    return &years_eeprom[date->year % HISTORY_YEARS];
}


/* false: nothing stored for this date */
static bool load(const history_entry_t *date, record_t *record)
{
    eeprom_read_block(record, place(date), sizeof(*record));

    return record->check == checksum(record) && record->count != 0 &&
           record->entry.day == date->day && record->entry.month == date->month &&
           record->entry.year == date->year;
}


static void save(record_t *record)
{
    record->check = checksum(record);
    eeprom_update_block(record, place(&record->entry), sizeof(*record));
}


/* ---- month and year ---- */

/* calculates a month from its days (month != 0) or a year from its months */
static void summarize(uint8_t month, uint8_t year)
{
    record_t total = { { 0, month, year, INT16_MAX, INT16_MIN, 0 }, 0, 0 };
    int32_t sum = 0;
    int16_t days = 0;
    uint8_t last = (month != 0) ? 31 : 12;
    uint8_t i;

    for (i = 1; i <= last; i++) {
        history_entry_t date = { 0, i, year, 0, 0, 0 };
        record_t part;

        if (month != 0) {
            date.day = i;               /* 31.02. finds nothing: other date */
            date.month = month;
        }
        if (!load(&date, &part)) {
            continue;
        }
        if (part.entry.min < total.entry.min) {
            total.entry.min = part.entry.min;
        }
        if (part.entry.max > total.entry.max) {
            total.entry.max = part.entry.max;
        }
        sum += (int32_t)part.entry.average * part.count;
        days += part.count;
    }
    if (days == 0) {
        return;
    }

    sum += (sum < 0) ? -(days / 2) : days / 2;          /* rounded */
    total.entry.average = (int16_t)(sum / days);
    total.count = (month != 0) ? (uint8_t)days : 1;
    save(&total);
}


void History_AddDay(const history_entry_t *day)
{
    record_t record;

    record.entry = *day;
    record.count = 1;
    save(&record);

    summarize(day->month, day->year);
    summarize(0, day->year);
}


/* count = 0 is enough, load() rejects such a record. Overwriting all 583 bytes
   would take 2 s, as long as the watchdog waits */
static void invalidate(record_t *records, uint8_t number)
{
    while (number-- != 0) {
        eeprom_update_byte(&records[number].count, 0);
    }
}


void History_Erase(void)
{
    invalidate(days_eeprom, HISTORY_DAYS);
    invalidate(months_eeprom, HISTORY_MONTHS);
    invalidate(years_eeprom, HISTORY_YEARS);
}


/* ---- reading ---- */

static uint8_t days_in_month(uint8_t month, uint8_t year)
{
    if (month == 2) {
        return (year % 4 == 0) ? 29 : 28;
    }
    return (month == 4 || month == 6 || month == 9 || month == 11) ? 30 : 31;
}


bool History_Read(history_unit_t unit, uint8_t steps, history_entry_t *entry)
{
    record_t record;

    if (unit != HISTORY_DAY) {
        entry->day = 0;
    }
    if (unit == HISTORY_YEAR) {
        entry->month = 0;
    }

    while (steps-- != 0) {
        if (unit == HISTORY_DAY && --entry->day != 0) {
            continue;                           /* same month */
        }
        if (unit != HISTORY_YEAR) {
            if (--entry->month == 0) {
                entry->month = 12;
                entry->year = (entry->year + 99) % 100;
            }
            if (unit == HISTORY_DAY) {
                entry->day = days_in_month(entry->month, entry->year);
            }
        } else {
            entry->year = (entry->year + 99) % 100;
        }
    }

    if (!load(entry, &record)) {
        return false;
    }
    *entry = record.entry;
    return true;
}
