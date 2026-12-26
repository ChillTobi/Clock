/*
 * uart.h
 * UART mode instead of the normal clock: hold SW1 + SW2 + SW3 for 3 s at
 * power on. 19200 baud, 8N1. It ends with a reset
 */

#ifndef UART_H_
#define UART_H_

#include <stdbool.h>

/* call it once, after all the other init functions: waits as long as the three
   buttons are held and starts the UART mode after 3 s */
void Uart_CheckStart(void);

bool Uart_IsActive(void);

/* only in the UART mode */
void Uart_Poll(void);           /* main loop: new second, next character */
void Uart_Task(void);           /* every 6.144 ms: commands, time without 1 Hz */

#endif /* UART_H_ */
