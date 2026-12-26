/*
 * sensors.h
 * Analog inputs: buttons (ADC0), light (ADC1), temperature (ADC2)
 */

#ifndef SENSORS_H_
#define SENSORS_H_

#include <stdint.h>

/* IN TEST: 5 V on the light input (ADC1) means battery powered. The display is
   then in power save with 10 s on time, whatever is set in the power menu.
   1 = feature on, 0 = off (can also be set with -DBATTERY_MODE_ENABLE=1) */
#ifndef BATTERY_MODE_ENABLE
#define BATTERY_MODE_ENABLE     0
#endif

#if BATTERY_MODE_ENABLE
#include <stdbool.h>

/* updated with the light average, every 0.4 s */
bool Sensors_IsBatteryPowered(void);

/* one reading without average, for the wake up from sleep */
void Sensors_CheckSupply(void);
#endif

/* temperature if the NTC is open, shorted or not measured yet */
#define SENSORS_TEMP_ERROR      INT16_MIN

#define SENSORS_NO_BUTTON       0

/* each call reads the ADC once (about 110 µs) */
void Sensors_ReadButtons(void);
void Sensors_ReadLight(void);
void Sensors_ReadTemperature(void);

/* measures the NTC at once and returns it, not while the chip is measured */
int16_t Sensors_MeasureTemperature(void);

/* temperature of the ATmega itself, only for the power limit (not logged).
   Call it every 6.144 ms, it measures every 5 s */
void Sensors_ReadChipTemperature(void);
void Sensors_CancelChipTemperature(void);   /* before sleeping */
int16_t Sensors_GetChipTemperature(void);   /* in °C, not very accurate */

/* bits of Sensors_GetButtons() */
#define SENSORS_SW4             0x01
#define SENSORS_SW3             0x02
#define SENSORS_SW2             0x04
#define SENSORS_SW1             0x08

/* debounced, one bit per pressed button, SENSORS_NO_BUTTON = none */
uint8_t Sensors_GetButtons(void);

/* illuminance in lux, 0 until the first average is ready */
uint16_t Sensors_GetLux(void);

/* in 0.1 °C, or SENSORS_TEMP_ERROR */
int16_t Sensors_GetTemperature(void);

#endif /* SENSORS_H_ */
