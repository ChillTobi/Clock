/*
 * uart.c
 * UART mode instead of the normal clock
 *
 * PINS
 * The UART shares its pins with the display, so only one of them can work:
 *   PD0 = RXD = DIGIT_1      PD1 = TXD = DIGIT_2
 * The multiplexer is off, DIGIT_3 and SEG_DP are on all the time. The display
 * driver is still connected: a high level on RXD or TXD (also the idle level)
 * switches the decimal point of digit 1 or 2 on.
 *
 * In the normal mode PD0 is an output. Connect the TXD of the adapter only
 * through a resistor (1 k), otherwise both outputs work against each other.
 *
 * PROTOCOL: 19200 baud, 8N1, text lines
 *   sent every second:   14:30:00     hh:mm:ss
 *   and every minute:    27:12:2026   dd:mm:yyyy, after the time; also at the start
 *                        23.5 C       temperature, "-- C" on a sensor error
 *   T2026-12-27 14:30:00   sets time and date, answer OK or ERROR
 *   M                      today:    27:12:2026 min 18.2 max 24.1 avg 20.9 C
 *   H                      history:  the same for each stored day, month and
 *                          year, the newest first, then END
 *                          month: 12:2026 min ...     year: 2026 min ...
 *                          M and H without data: NO DATA
 *   HERASE                 erases the history, but not today's values; answer OK
 *   A                      both alarms, one line each:
 *                          A1 06:30 1111100 S0 F1 V16 L20
 *                          days Monday ... Sunday (1 = on), S sound (0 beep,
 *                          1 birds, 2 water, 3 Ode to Joy), F fade 0 / 1,
 *                          V volume 01 ... 32, L LIGHT 00 (off) ... 31
 *   A1 06:30 1111100 S0 F1 V16 L20   sets alarm 1 (A2: alarm 2), or only
 *   A1 06:30 1111100                 time and days. Answer OK or ERROR
 *   ?                      help
 *
 * The user interface and the alarms do not run. The temperature is recorded once
 * a minute, also the history goes on.
 *
 * START OF THE SECOND
 * The DS1307 counts its seconds with the falling edge of the 1 Hz signal. The
 * main loop waits for this edge on SYNC_IN (Timer1 capture, calib.c) and sends
 * the time which it has calculated in advance: the last one + 1 s. Only then it
 * reads the RTC (about 1 ms), checks the sent time and prepares the next one.
 * If they differ, the time of the RTC is sent as a correction.
 * Without the 1 Hz (no signal, DCF77, or not detected yet) the RTC is asked
 * every 100 ms instead.
 *
 * SENDING: a ring buffer, emptied by the main loop, so nobody waits.
 * RECEIVING: by interrupt, into one line buffer.
 */

#include "uart.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <stdint.h>
#include "board.h"
#include "calib.h"
#include "display.h"
#include "history.h"
#include "rtc.h"
#include "sensors.h"
#include "sync.h"
#include "ui.h"
#include "alarm.h"

#define BAUD_RATE       19200UL
#define BAUD_UBRR       (BOARD_F_CPU / 8 / BAUD_RATE - 1)       /* U2X, +0.2 % */

#define START_BUTTONS   (SENSORS_SW1 | SENSORS_SW2 | SENSORS_SW3)
#define START_TIME      3000000UL       /* 3 s in counts of Timer1 */
#define START_READS     10              /* enough for the debouncing */

#define TX_SIZE         128             /* power of 2 */
#define LINE_SIZE       32
#define SET_LENGTH      20              /* T2026-12-27 14:30:00 */
#define ALARM_SHORT     16              /* A1 06:30 1111100 */
#define ALARM_LONG      30              /* A1 06:30 1111100 S0 F1 V16 L20 */

#define EDGE_READS      5               /* after an edge, until the second is new */
#define EDGE_MIN        900000UL        /* counts of Timer1: earlier = disturbance */
#define EDGE_MAX        1100000UL       /* later = an edge was missed */
#define STATUS_CHECK    16             /* 100 ms, without the 1 Hz signal */
#define ERROR_CHECKS    10              /* RTC error: one line per second */

static bool active;

static char tx_buffer[TX_SIZE];         /* only used in the main loop */
static uint8_t tx_in, tx_out;

static volatile char line[LINE_SIZE];   /* interrupt, until line_ready is set */
static volatile uint8_t line_length;
static volatile bool line_ready;

static uint8_t last_sec = 255;          /* the last second which was sent */
static rtc_time_t next;                 /* the time at the next edge ... */
static bool prepared;                   /* ... is valid */
static uint32_t last_time;              /* Timer1 at the last valid edge */

/* history: number of the next entry to send, or: */
#define HISTORY_IDLE    0xFF
static uint8_t history_line = HISTORY_IDLE;
static bool history_found;              /* at least one line was sent */


/* ---- sending ---- */

/* a full buffer drops the character */
static void put_char(char c)
{
    uint8_t after = (tx_in + 1) & (TX_SIZE - 1);

    if (after != tx_out) {
        tx_buffer[tx_in] = c;
        tx_in = after;
    }
}


/* text: in the flash, PSTR() */
static void put_text(const char *text)
{
    char c;

    while ((c = pgm_read_byte(text++)) != 0) {
        put_char(c);
    }
}


/* two digits */
static void put_pair(uint8_t value)
{
    put_char('0' + value / 10);
    put_char('0' + value % 10);
}


/* 0.1 °C as "23.5", "-5.2", "100.0", or "--" */
static void put_tenths(int16_t tenths)
{
    uint8_t whole;

    if (tenths == SENSORS_TEMP_ERROR) {
        put_text(PSTR("--"));
        return;
    }
    if (tenths < 0) {                           /* also for -0.5 */
        put_char('-');
        tenths = -tenths;
    }
    whole = (uint8_t)(tenths / 10);             /* the NTC table ends at 100 */
    if (whole >= 100) {
        put_char('1');
        whole -= 100;
        put_char('0' + whole / 10);
    } else if (whole >= 10) {
        put_char('0' + whole / 10);
    }
    put_char('0' + whole % 10);
    put_char('.');
    put_char('0' + tenths % 10);
}


/* ---- receiving ---- */

ISR(USART_RX_vect)
{
    bool error = (UCSR0A & (_BV(FE0) | _BV(DOR0))) != 0;    /* before UDR0 */
    char c = UDR0;

    if (error || line_ready) {
        return;
    }
    if (c == '\r' || c == '\n') {
        line_ready = line_length != 0;      /* CR LF: only one line */
    } else if (line_length < LINE_SIZE) {
        line[line_length++] = c;
    }
}


/* ---- commands ---- */

/* two digits of the line from position "at"; 255: not a number */
static uint8_t get_pair(uint8_t at)
{
    uint8_t tens = line[at] - '0';
    uint8_t ones = line[at + 1] - '0';

    return (tens > 9 || ones > 9) ? 255 : tens * 10 + ones;
}


/* month: 1 ... 12, valid for 2000 ... 2099 */
static uint8_t days_in_month(uint8_t month, uint16_t year)
{
    static const uint8_t days[12] PROGMEM =
        { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

    if (month == 2 && (year % 4) == 0) {
        return 29;
    }
    return pgm_read_byte(&days[month - 1]);
}


/* T2026-12-27 14:30:00
   01234567890123456789 */
static bool set_clock(void)
{
    rtc_time_t t;
    uint8_t year;

    if (line_length != SET_LENGTH || line[5] != '-' || line[8] != '-' ||
        line[11] != ' ' || line[14] != ':' || line[17] != ':' ||
        get_pair(1) != 20) {
        return false;
    }
    year = get_pair(3);
    t.month = get_pair(6);
    t.day = get_pair(9);
    t.hour = get_pair(12);
    t.min = get_pair(15);
    t.sec = get_pair(18);

    if (year > 99 || t.month < 1 || t.month > 12 ||
        t.hour > 23 || t.min > 59 || t.sec > 59) {
        return false;
    }
    t.year = 2000 + year;
    if (t.day < 1 || t.day > days_in_month(t.month, t.year)) {
        return false;
    }
    t.wday = 0;                                 /* rtc_set() calculates it */
    prepared = false;                           /* it is the old time */
    return rtc_set(&t) == 0;
}


/* A1 06:30 1111100 S0 F1 V16 L20
   012345678901234567890123456789
   The short form keeps sound, fade, volume and LIGHT. The ranges are checked by
   Alarm_SetConfig(), a character which is no digit gives a value above them */
static bool set_alarm(void)
{
    alarm_config_t alarm;
    uint8_t index = line[1] - '1';
    uint8_t i;

    if ((line_length != ALARM_SHORT && line_length != ALARM_LONG) ||
        index >= ALARM_COUNT || line[2] != ' ' || line[5] != ':' || line[8] != ' ') {
        return false;
    }
    Alarm_GetConfig(index, &alarm);

    alarm.hour = get_pair(3);
    alarm.min = get_pair(6);
    alarm.days = 0;
    for (i = 0; i < 7; i++) {
        char c = line[9 + i];

        if (c == '1') {
            alarm.days |= (uint8_t)(1u << i);
        } else if (c != '0') {
            return false;
        }
    }

    if (line_length == ALARM_LONG) {
        if (line[16] != ' ' || line[17] != 'S' || line[19] != ' ' || line[20] != 'F' ||
            line[22] != ' ' || line[23] != 'V' || line[26] != ' ' || line[27] != 'L') {
            return false;
        }
        alarm.sound = line[18] - '0';
        alarm.fade = line[21] - '0';
        alarm.volume = get_pair(24);
        alarm.light = get_pair(28);
    }
    return Alarm_SetConfig(index, &alarm);
}


/* both alarms, in the form which set_alarm() reads */
static void put_alarms(void)
{
    alarm_config_t alarm;
    uint8_t index, i;

    for (index = 0; index < ALARM_COUNT; index++) {
        Alarm_GetConfig(index, &alarm);
        put_char('A');
        put_char('1' + index);
        put_char(' ');
        put_pair(alarm.hour);
        put_char(':');
        put_pair(alarm.min);
        put_char(' ');
        for (i = 0; i < 7; i++) {
            put_char((alarm.days & (1u << i)) ? '1' : '0');
        }
        put_text(PSTR(" S"));
        put_char('0' + alarm.sound);
        put_text(PSTR(" F"));
        put_char('0' + alarm.fade);
        put_text(PSTR(" V"));
        put_pair(alarm.volume);
        put_text(PSTR(" L"));
        put_pair(alarm.light);
        put_text(PSTR("\r\n"));
    }
}


static void put_help(void)
{
    /* at most 95 characters: time, date and temperature must fit in too */
    put_text(PSTR("T2026-12-27 14:30:00 = set, M = today, H = history, "
                  "HERASE = erase it, A = alarms, ? = help\r\n"));
}


/* the whole word, so that a wrong character can't erase anything */
static bool is_erase_command(void)
{
    static const char word[6] PROGMEM = { 'H', 'E', 'R', 'A', 'S', 'E' };
    uint8_t i;

    if (line_length != sizeof(word)) {
        return false;
    }
    for (i = 0; i < sizeof(word); i++) {
        if (line[i] != (char)pgm_read_byte(&word[i])) {
            return false;
        }
    }
    return true;
}


/* 27:12:2026 min 18.2 max 24.1 avg 20.9 C
   a month without the day, a year without day and month */
static void put_entry(const history_entry_t *entry)
{
    if (entry->day != 0) {
        put_pair(entry->day);
        put_char(':');
    }
    if (entry->month != 0) {
        put_pair(entry->month);
        put_char(':');
    }
    put_text(PSTR("20"));
    put_pair(entry->year);
    put_text(PSTR(" min "));
    put_tenths(entry->min);
    put_text(PSTR(" max "));
    put_tenths(entry->max);
    put_text(PSTR(" avg "));
    put_tenths(entry->average);
    put_text(PSTR(" C\r\n"));
}


static void put_today(void)
{
    history_entry_t today;

    if (Ui_GetToday(&today)) {
        put_entry(&today);
    } else {
        put_text(PSTR("NO DATA\r\n"));
    }
}


/* one entry per call, only into an empty buffer: all lines together do not fit.
   Not shortly before the next edge, the time would have to wait for the line */
static void send_history(void)
{
    history_entry_t entry;

    if (history_line == HISTORY_IDLE || tx_in != tx_out ||
        (Sync_GetSource() == SYNC_RTC_1HZ &&
         Calib_GetTime() - last_time > EDGE_MIN)) {
        return;
    }
    if (history_line < UI_HISTORY_COUNT) {
        if (Ui_GetHistory(history_line, &entry)) {
            put_entry(&entry);
            history_found = true;
        }
        history_line++;
        return;
    }
    if (history_found) {
        put_text(PSTR("END\r\n"));
    } else {
        put_text(PSTR("NO DATA\r\n"));
    }
    history_line = HISTORY_IDLE;
}


static void run_command(void)
{
    if (line[0] == '?') {
        put_help();
    } else if (line[0] == 'M' && line_length == 1) {
        put_today();
    } else if (line[0] == 'H' && line_length == 1) {
        history_line = 0;                       /* send_history() does it */
        history_found = false;
    } else if (is_erase_command()) {
        History_Erase();
        put_text(PSTR("OK\r\n"));
    } else if (line[0] == 'A' && line_length == 1) {
        put_alarms();
    } else if ((line[0] == 'T' && set_clock()) ||
               (line[0] == 'A' && set_alarm())) {
        put_text(PSTR("OK\r\n"));
    } else {
        put_text(PSTR("ERROR\r\n"));
    }
    line_length = 0;
    line_ready = false;                         /* the last: receive again */
}


/* ---- time and date ---- */

/* hh:mm:ss */
static void put_time(const rtc_time_t *now)
{
    put_pair(now->hour);
    put_char(':');
    put_pair(now->min);
    put_char(':');
    put_pair(now->sec);
    put_text(PSTR("\r\n"));
}


/* dd:mm:yyyy */
static void put_date(const rtc_time_t *now)
{
    put_pair(now->day);
    put_char(':');
    put_pair(now->month);
    put_char(':');
    put_pair((uint8_t)(now->year / 100));
    put_pair((uint8_t)(now->year % 100));
    put_text(PSTR("\r\n"));
}


/* "23.5 C" */
static void put_temperature(void)
{
    put_tenths(Sensors_GetTemperature());
    put_text(PSTR(" C\r\n"));
}


/* sends the time if it is a new second, and in a new minute also the date and
   the temperature */
static void send_if_new(const rtc_time_t *now)
{
    static uint8_t last_min = 255;

    if (now->sec == last_sec) {
        return;
    }
    last_sec = now->sec;
    put_time(now);
    if (now->min != last_min) {
        last_min = now->min;
        put_date(now);
        put_temperature();
    }
}


/* one second later, with all carries. The weekday is not used here */
static void add_second(rtc_time_t *t)
{
    if (++t->sec < 60) {
        return;
    }
    t->sec = 0;
    if (++t->min < 60) {
        return;
    }
    t->min = 0;
    if (++t->hour < 24) {
        return;
    }
    t->hour = 0;
    if (++t->day <= days_in_month(t->month, t->year)) {
        return;
    }
    t->day = 1;
    if (++t->month <= 12) {
        return;
    }
    t->month = 1;
    t->year++;
}


/* at an edge of the 1 Hz signal: sends the prepared time at once. In the next
   calls: reads the RTC, checks the sent time and prepares the next one */
static void check_edge(void)
{
    static uint8_t last_edges;
    static uint8_t reads;               /* of the RTC, left for this edge */
    static bool predicted;              /* the prepared time was sent */
    uint8_t edges = Calib_GetEdges();
    rtc_time_t now;

    if (Sync_GetSource() != SYNC_RTC_1HZ) {
        last_edges = edges;
        reads = 0;
        prepared = false;
        return;
    }

    if (edges != last_edges) {
        uint32_t time = Calib_GetTime();
        uint32_t elapsed = time - last_time;

        last_edges = edges;
        if (elapsed >= EDGE_MIN) {
            last_time = time;
            predicted = prepared && elapsed <= EDGE_MAX;
            prepared = false;
            reads = EDGE_READS;
            if (predicted) {
                send_if_new(&next);
            }
            return;                     /* first the character, then the RTC */
        }
    }

    if (reads == 0) {
        return;
    }
    reads--;
    if (rtc_get(&now) != 0 || now.month < 1 || now.month > 12) {
        return;
    }
    /* predicted: the RTC must show the second which was sent, otherwise a new
       one. If not, it may not have counted yet: read it again */
    if ((now.sec == last_sec) != predicted && reads != 0) {
        return;
    }
    reads = 0;
    send_if_new(&now);                  /* does nothing if it was sent */
    next = now;
    add_second(&next);
    prepared = true;
    Ui_RecordTemperature(&now);
}


void Uart_Poll(void)
{
    if (!active) {
        return;
    }
    check_edge();
    send_history();
    if (tx_out != tx_in && (UCSR0A & _BV(UDRE0))) {
        UDR0 = tx_buffer[tx_out];
        tx_out = (tx_out + 1) & (TX_SIZE - 1);
    }
}


void Uart_Task(void)
{
    static uint8_t count;
    static uint8_t errors;
    rtc_time_t now;

    if (line_ready) {
        run_command();
    }

    if (Sync_GetSource() == SYNC_RTC_1HZ) {
        return;                         /* check_edge() does it */
    }
    if (++count < STATUS_CHECK) {
        return;
    }
    count = 0;

    if (rtc_get(&now) == 0) {
        errors = 0;
        send_if_new(&now);
        if (now.month >= 1 && now.month <= 12) {
            Ui_RecordTemperature(&now);
        }
    } else if (++errors >= ERROR_CHECKS) {
        errors = 0;
        put_text(PSTR("RTC does not answer\r\n"));
    }
}


/* ---- start ---- */

bool Uart_IsActive(void)
{
    return active;
}


static void start(void)
{
    active = true;
    Sensors_MeasureTemperature();       /* for the first lines, the average needs 0.4 s */
    Display_SetUartMode();             /* releases PD0 and PD1 */

    PRR &= (uint8_t)~_BV(PRUSART0);     /* switched off by system_init() */
    UBRR0 = BAUD_UBRR;
    UCSR0A = _BV(U2X0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);                     /* 8N1 */
    UCSR0B = _BV(RXCIE0) | _BV(RXEN0) | _BV(TXEN0);         /* takes the pins */

    put_text(PSTR("\r\nClock, UART mode\r\n"));
    put_help();
}


/* the time comes from Timer1: a delay loop would take much longer than
   calculated because of the display interrupt */
void Uart_CheckStart(void)
{
    uint32_t begin;
    uint8_t i;

    for (i = 0; i < START_READS; i++) {
        Sensors_ReadButtons();
    }

    begin = Calib_GetTime();
    while (Sensors_GetButtons() == START_BUTTONS) {
        if (Calib_GetTime() - begin >= START_TIME) {
            start();
            return;
        }
        Sensors_ReadButtons();
        wdt_reset();
    }
}
