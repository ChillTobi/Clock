/*
 * countdown.h
 * Timer mode, second part: counts down from a set time
 */

#ifndef COUNTDOWN_H_
#define COUNTDOWN_H_

#include <stdbool.h>
#include <stdint.h>

/* the set time up (direction 1) or down (-1) to the next multiple of step
   (seconds, 1 ... 60). Only while it is not running */
void Countdown_Change(int8_t direction, uint8_t step);

/* enable: starts at the set time (not with 00:00), disable: stops */
void Countdown_Toggle(void);

/* true until Countdown_TakeExpired() has reported the end */
bool Countdown_IsRunning(void);

/* true once when it has reached 0, it is disabled then */
bool Countdown_TakeExpired(void);

/* call it every 6.144 ms. A late call loses no time */
void Countdown_Task(void);

/* writes digit 1 ... 4: the remaining time, or the set time while disabled.
   Returns the points for the display (ui.h) */
uint8_t Countdown_Draw(void);

#endif /* COUNTDOWN_H_ */
