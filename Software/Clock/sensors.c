/*
 * sensors.c
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdbool.h>
#include "adc.h"
#include "sensors.h"

#define TEMP_SAMPLES        64          /* 64 * 1023 still fits into 16 bit */

/* NTC table: ADC value * 16 at -40, -35 ... 100 °C, in flash.
   Calculated for: AVCC - 10 k - ADC2 - NTC - GND,
   NTC 10 k at 25 °C, B = 3977 (assumed, check the data sheet) */
#define NTC_FIRST           (-400)      /* first entry, 0.1 °C */
#define NTC_STEP            50          /* between two entries, 0.1 °C */

static const uint16_t ntc_table[] PROGMEM = {
    15996, 15834, 15620, 15340, 14985, 14543, 14008, 13376,   /* -40 ... -5 */
    12652, 11845, 10972, 10055,  9120,  8192,  7294,  6446,   /*   0 ... 35 */
     5660,  4945,  4304,  3736,  3237,  2803,  2427,  2103,   /*  40 ... 75 */
     1824,  1584,  1378,  1202,  1050                         /*  80 ... 100 */
};

#define NTC_POINTS          (sizeof(ntc_table) / sizeof(ntc_table[0]))

/* Buttons: 4 buttons on a resistor ladder, every combination has its own value.
   The limits are the middle between two neighbouring nominal ADC values:
   265 281 297 317 338 364 392 410 428 449 492 550 615 709 820 996 */
static const uint16_t button_limit[] PROGMEM = {
    273, 289, 307, 328, 351, 378, 401, 419, 439, 471, 521, 583, 662, 765, 908
};

/* buttons for each range, one more entry than limits */
static const uint8_t button_mask[] PROGMEM = {
    0x0F, 0x07, 0x0B, 0x03, 0x0D, 0x05, 0x09, 0x0E,
    0x01, 0x06, 0x0A, 0x02, 0x0C, 0x04, 0x08, 0x00
};

#define BUTTON_LIMITS       (sizeof(button_limit) / sizeof(button_limit[0]))
#define BUTTON_RAW_MIN      257         /* below: short circuit, not a button */
#define BUTTON_DEBOUNCE     4           /* equal readings in a row */

static uint8_t button;

/* Internal temperature sensor of the ATmega328P: ADC channel 8, only with the
   internal 1.1 V reference. Typically 314 mV at 25 °C and about 1 mV per °C,
   but it differs by about 10 °C from chip to chip: set CHIP_OFFSET.
   After the change of the reference the capacitor at AREF has to discharge,
   the other inputs are not read meanwhile (about 55 ms) */
#define CHIP_MUX            (_BV(REFS1) | _BV(REFS0) | _BV(MUX3))
#define CHIP_PERIOD         814         /* calls of 6.144 ms: 5 s */
#define CHIP_SETTLE         7           /* calls until the reference is stable */
#define CHIP_SAMPLES        4
#define CHIP_OFFSET         0           /* °C, calibration of this chip */

static bool chip_busy;                  /* the ADC is set to the 1.1 V */
static uint16_t chip_calls;
static int16_t chip_temperature = 25;   /* °C */
/* Light sensor ALS-PDIC144-6C/L378
   Current output proportional to the light, load resistor R15 from ADC1 to GND.
   Data sheet: 220 ... 440 uA at 1000 lux, the middle of that is used here.
   The output saturates about 1.2 V below the supply, so readings end near 2000 lux. */
#define LUX_NA_PER_LUX      330UL       /* sensor current in nA per lux */
#define LUX_R_LOAD          5600UL      /* ohm, R15 */
#define LUX_SAMPLES         64          /* 0.4 s, averages out the 100 Hz of lamps */

/* lux at the full ADC range, calculated by the compiler (2705 lux) */
#define LUX_FULL_SCALE      ((uint32_t)(ADC_VREF_MV * 1000000ULL / (LUX_R_LOAD * LUX_NA_PER_LUX)))

static uint16_t lux;
static int16_t temperature = SENSORS_TEMP_ERROR;

#if BATTERY_MODE_ENABLE
/* average ADC value from which the input counts as tied to 5 V. The sensor
   itself cannot get there, its output ends about 1.2 V below the supply */
#define BATTERY_RAW_MIN     1000        /* about 4.9 V */

static bool battery;
#endif


void Sensors_ReadButtons(void)
{
    static uint8_t last;
    static uint8_t count;
    uint16_t raw;
    uint8_t now = SENSORS_NO_BUTTON;
    uint8_t i = 0;

    if (chip_busy) {
        return;
    }
    raw = adc_read(ADC_CH_AIN_BUTTONS);

    if (raw >= BUTTON_RAW_MIN) {
        while (i < BUTTON_LIMITS && raw >= pgm_read_word(&button_limit[i])) {
            i++;
        }
        now = pgm_read_byte(&button_mask[i]);
    }

    if (now != last) {
        last = now;
        count = 0;
    } else if (count < BUTTON_DEBOUNCE) {
        if (++count == BUTTON_DEBOUNCE) {
            button = now;
        }
    }
}


void Sensors_ReadLight(void)
{
    static uint16_t sum;
    static uint8_t samples;

    if (chip_busy) {
        return;
    }
    sum += adc_read(ADC_CH_AIN_LUX);

    if (++samples >= LUX_SAMPLES) {
        lux = (uint16_t)(sum * LUX_FULL_SCALE / (1024UL * LUX_SAMPLES));
#if BATTERY_MODE_ENABLE
        battery = sum / LUX_SAMPLES >= BATTERY_RAW_MIN;
#endif
        sum = 0;
        samples = 0;
    }
}


/* raw16 = ADC value * 16 -> 0.1 °C, linear between the table points.
   Outside the table (also open or shorted NTC): SENSORS_TEMP_ERROR */
static int16_t ntc_temperature(uint16_t raw16)
{
    uint16_t upper = pgm_read_word(&ntc_table[0]);
    uint8_t i;

    if (raw16 > upper) {
        return SENSORS_TEMP_ERROR;          /* colder than the table */
    }

    for (i = 1; i < NTC_POINTS; i++) {
        uint16_t lower = pgm_read_word(&ntc_table[i]);

        if (raw16 >= lower) {
            uint16_t span = upper - lower;
            uint16_t part = ((upper - raw16) * NTC_STEP + span / 2) / span;

            return NTC_FIRST + (i - 1) * NTC_STEP + (int16_t)part;
        }
        upper = lower;
    }

    return SENSORS_TEMP_ERROR;              /* hotter than the table */
}


void Sensors_ReadTemperature(void)
{
    static uint16_t sum;
    static uint8_t samples;

    if (chip_busy) {
        return;
    }
    sum += adc_read(ADC_CH_AIN_TEMP);

    if (++samples >= TEMP_SAMPLES) {
        temperature = ntc_temperature(sum / (TEMP_SAMPLES / 16));
        sum = 0;
        samples = 0;
    }
}


/* all samples at once (about 7 ms), for the wake up from sleep */
int16_t Sensors_MeasureTemperature(void)
{
    uint16_t sum = 0;
    uint8_t i;

    for (i = 0; i < TEMP_SAMPLES; i++) {
        sum += adc_read(ADC_CH_AIN_TEMP);
    }
    temperature = ntc_temperature(sum / (TEMP_SAMPLES / 16));
    return temperature;
}


/* one step per call: select the reference, wait, measure, back to AVCC */
void Sensors_ReadChipTemperature(void)
{
    uint16_t sum = 0;
    uint8_t i;

    if (++chip_calls >= CHIP_PERIOD) {
        chip_calls = 0;
        chip_busy = true;
        ADMUX = CHIP_MUX;
        return;
    }
    if (!chip_busy) {
        return;
    }

    if (chip_calls == CHIP_SETTLE) {
        for (i = 0; i < CHIP_SAMPLES; i++) {
            ADCSRA |= _BV(ADSC);        /* adc_read() would select AVCC */
            while (ADCSRA & _BV(ADSC))
                ;
            sum += ADC;
        }
        ADMUX = ADC_ADMUX_REF;
        /* mV = ADC * 1100 / 1024 */
        chip_temperature = 25 + CHIP_OFFSET - 314 +
            (int16_t)((sum * 1100UL) / (1024UL * CHIP_SAMPLES));
    } else if (chip_calls > CHIP_SETTLE) {
        chip_busy = false;              /* AVCC is stable again */
    }
}


/* before sleeping: a running measurement would block the other inputs */
void Sensors_CancelChipTemperature(void)
{
    chip_busy = false;
    ADMUX = ADC_ADMUX_REF;
}


int16_t Sensors_GetChipTemperature(void)
{
    return chip_temperature;
}


uint8_t Sensors_GetButtons(void)
{
    return button;
}


uint16_t Sensors_GetLux(void)
{
    return lux;
}


int16_t Sensors_GetTemperature(void)
{
    return temperature;
}

#if BATTERY_MODE_ENABLE

bool Sensors_IsBatteryPowered(void)
{
    return battery;
}


void Sensors_CheckSupply(void)
{
    battery = adc_read(ADC_CH_AIN_LUX) >= BATTERY_RAW_MIN;
}
#endif
