/*
 * stopwatch.h
 * Timer mode: counts up with a resolution of 10 ms
 */

#ifndef STOPWATCH_H_
#define STOPWATCH_H_

#include <stdbool.h>
#include <stdint.h>

void Stopwatch_Toggle(void);            /* start, stop, continue */
void Stopwatch_Reset(void);             /* stopped, 0 */
bool Stopwatch_IsRunning(void);

/* call it every 6.144 ms. A late call loses no time */
void Stopwatch_Task(void);

/* writes digit 1 ... 4, returns the points for the display (ui.h) */
uint8_t Stopwatch_Draw(void);

#endif /* STOPWATCH_H_ */
