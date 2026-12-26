/*
 * calib.h
 * Calibrates the internal RC oscillator with the 1 Hz of the DS1307
 * on SYNC_IN: analog comparator -> Timer1 input capture
 */

#ifndef CALIB_H_
#define CALIB_H_

#include <stdbool.h>
#include <stdint.h>

/* call it once, after system_init(); takes over Timer1 */
void Calib_Init(void);

/* what is on SYNC_IN: number of seconds to average (0 = no calibration),
   rising: the second starts with the rising edge at SYNC_IN */
void Calib_SetSignal(uint8_t samples, bool rising);

/* main loop / scheduler: corrects OSCCAL by one step if necessary */
void Calib_Task(void);

/* drops the running measurement, after Timer1 has stood still */
void Calib_Restart(void);

/* free running time in counts of Timer1 (about 1 us), wraps after 71 minutes:
   only use differences. It stands still while the controller sleeps */
uint32_t Calib_GetTime(void);

/* counts of one exact second, as last measured. 1000000 without a signal */
uint32_t Calib_GetSecond(void);

/* changes with each captured edge on SYNC_IN. With the 1 Hz of the DS1307 this
   is the start of a second */
uint8_t Calib_GetEdges(void);

/* only for the Timer1 interrupts */
void Calib_Capture(uint16_t capture);
void Calib_Overflow(void);

#endif /* CALIB_H_ */
