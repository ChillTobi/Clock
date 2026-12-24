/*
 * dcf77.h
 * Decodes the DCF77 telegram and sets the RTC
 */

#ifndef DCF77_H_
#define DCF77_H_

#include <stdbool.h>
#include <stdint.h>

/* forget the telegram and the last received time */
void Dcf77_Reset(void);

/* true after the RTC was set, until the signal is lost */
bool Dcf77_IsReceived(void);

/* a pulse begins; gap: time since the last pulse began, in ms */
void Dcf77_PulseStart(uint16_t gap);

/* a pulse ends; width in ms */
void Dcf77_PulseEnd(uint16_t width);

#endif /* DCF77_H_ */
