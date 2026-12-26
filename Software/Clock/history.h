/*
 * history.h
 * Temperature history in the EEPROM: 31 days, 12 months, 10 years
 */

#ifndef HISTORY_H_
#define HISTORY_H_

#include <stdbool.h>
#include <stdint.h>

#define HISTORY_DAYS        31
#define HISTORY_MONTHS      12
#define HISTORY_YEARS       10

typedef enum {
    HISTORY_DAY, HISTORY_MONTH, HISTORY_YEAR
} history_unit_t;

/* temperatures of a day, a month (day = 0) or a year (day = month = 0),
   16 bit each, in 0.1 °C */
typedef struct {
    uint8_t day, month, year;           /* year: 0 ... 99 */
    int16_t min, max, average;
} history_entry_t;

/* days since 01.01.2000; the date must be valid */
uint16_t History_DayNumber(uint8_t year, uint8_t month, uint8_t day);

/* stores a finished day and updates its month and its year. Takes up to about
   0.1 s, the interrupts keep running */
void History_AddDay(const history_entry_t *day);

/* makes all records invalid. Takes up to about 0.2 s */
void History_Erase(void);

/* goes back from the date in "entry" by some days, months or years, and reads the
   values stored for it. The date is always valid afterwards; false: no values */
bool History_Read(history_unit_t unit, uint8_t steps, history_entry_t *entry);

#endif /* HISTORY_H_ */
