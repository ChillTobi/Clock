/*
 * lowpower.h
 * Sleep while the display is off in power save and battery mode
 */

#ifndef LOWPOWER_H_
#define LOWPOWER_H_

#include "sensors.h"

/* call in the main loop. Sleeps if Ui_CanSleep() allows it and returns after a
   button press, for an alarm or when the battery mode has ended */
void LowPower_Task(void);

#endif /* LOWPOWER_H_ */
