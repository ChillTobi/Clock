/*
 * sync.h
 * SYNC_IN: detects whether the 1 Hz of the RTC or DCF77 is connected
 */

#ifndef SYNC_H_
#define SYNC_H_

typedef enum {
    SYNC_NONE,
    SYNC_RTC_1HZ,
    SYNC_DCF77
} sync_source_t;

/* called by the scheduler every 6.144 ms */
void Sync_Task(void);

sync_source_t Sync_GetSource(void);

#endif /* SYNC_H_ */
