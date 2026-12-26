/*
 * lowpower.c
 * Power-down sleep while the display is off in power save and battery mode
 *
 * WAKE UP
 *   pin change on SYNC_IN (PCINT23): every 500 ms with the 1 Hz of the DS1307
 *   watchdog interrupt after 1 s: backup if there is no signal on SYNC_IN
 * The buttons cannot wake the controller (analog ladder), they are read after
 * each wake up. So a button must be held for up to 0.5 s.
 *
 * After each wake up: button pressed, alarm time or battery mode ended
 * -> stay awake, otherwise sleep again. Once a minute the temperature is
 * sampled. A wake up is no reset, the SRAM and the program
 * continue where they were.
 */

#include "lowpower.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <stdbool.h>
#include "board.h"
#include "calib.h"
#include "dcf77.h"
#include "ui.h"
#include "alarm.h"
#include "sound.h"

#define BUTTON_READS    6           /* enough for the debouncing in sensors.c */

#define DIGITS_MASK     (DIGIT_1_MASK | DIGIT_2_MASK | DIGIT_3_MASK | \
                         DIGIT_4_MASK | DIGIT_AUX_MASK | DIGIT_DAY_MASK)

/* they only end the sleep */
EMPTY_INTERRUPT(PCINT2_vect);
EMPTY_INTERRUPT(WDT_vect);


/* 1 s, first timeout: interrupt (wakes up), a second one without a new call of
   this function: reset. So a hang while checking after a wake up ends too */
static void watchdog_start(void)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        wdt_reset();
        WDTCSR = _BV(WDCE) | _BV(WDE);
        WDTCSR = _BV(WDIE) | _BV(WDE) | _BV(WDP2) | _BV(WDP1);
    }
}


/* sleeps until one of the two interrupts */
static void sleep_once(void)
{
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    cli();
    /* the outputs keep their level while sleeping: all off. Every time, because
       the multiplexer runs between two sleeps. Interrupts stay off until the
       sleep instruction */
    PORTD &= (uint8_t)~DIGITS_MASK;
    PORTB = 0;                      /* segments: high = on */
    DO_LED_PORT &= (uint8_t)~DO_LED_MASK;   /* LIGHT */
    sleep_enable();
    sei();                          /* takes effect after the next instruction */
    sleep_cpu();
    sleep_disable();
}


/* true: a button is pressed, an alarm is due or sleeping is over */
static bool wake_needed(void)
{
    uint8_t i;

    ADCSRA |= _BV(ADEN);
#if BATTERY_MODE_ENABLE
    Sensors_CheckSupply();
#endif
    for (i = 0; i < BUTTON_READS; i++) {
        Sensors_ReadButtons();
    }

    /* in this order: after a button press the display stays "dark" */
    return Sensors_GetButtons() != SENSORS_NO_BUTTON ||
           Alarm_Due() ||
           Ui_SleepCheck();
}


void LowPower_Task(void)
{
    uint8_t comparator;
    bool wake;

    /* a sound which dies away would leave PWM_OUT at any level */
    if (!Ui_CanSleep() || Sound_IsActive()) {
        return;
    }

    comparator = ACSR & (uint8_t)~_BV(ACI);
    ACSR = _BV(ACD);                        /* comparator and bandgap off */
    DIDR1 &= (uint8_t)~_BV(AIN1D);          /* pin change needs the digital input */

    PCMSK2 = _BV(PCINT23);
    PCIFR = _BV(PCIF2);
    PCICR |= _BV(PCIE2);
    Sensors_CancelChipTemperature();

    do {
        watchdog_start();
        ADCSRA &= (uint8_t)~_BV(ADEN);
        sleep_once();
        wake = wake_needed();               /* switches the ADC on again */
    } while (!wake);

    wdt_enable(WDTO_2S);                    /* back to reset only */
    PCICR &= (uint8_t)~_BV(PCIE2);
    DIDR1 |= _BV(AIN1D);
    ACSR = comparator;

    /* the timers have stood still: measurements in progress are wrong */
    TIFR1 = _BV(ICF1);
    Calib_Restart();
    Dcf77_Reset();
    Ui_Wake();
}
