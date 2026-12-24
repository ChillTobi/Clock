/*
 * lowpower.h
 * Sleep in battery mode, only with BATTERY_MODE_ENABLE (sensors.h)
 */

#ifndef LOWPOWER_H_
#define LOWPOWER_H_

#include "sensors.h"

#if BATTERY_MODE_ENABLE
/* call in the main loop. Sleeps while the display is off on battery power and
   returns after a button press or when the battery mode has ended */
void LowPower_Task(void);
#endif

#endif /* LOWPOWER_H_ */
