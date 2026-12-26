"""Saves the temperature history of the clock and today's values as a CSV file, then
erases the history if wanted (today's values stay in the clock).

The clock must be in UART mode: hold SW1 + SW2 + SW3 for 3 s while switching it on.
Needs Python 3 and pyserial:  python -m pip install pyserial

    python save_history.py                    save only (finds the port if there is one)
    python save_history.py COM5               save only, port given
    python save_history.py COM5 --erase       save, ask, then erase
    python save_history.py COM5 --excel       ; and decimal comma, for a German Excel
    python save_history.py COM5 --set-time    only set the clock from the PC time
"""

import argparse
import csv
import re
import sys
import time
from datetime import datetime, timedelta

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Install it with: python -m pip install pyserial")

BAUD_RATE = 19200
TIMEOUT = 10        # seconds for a complete answer
SEND_TIME = 0.015   # seconds to send the T command and to write it into the RTC

# 26:12:2026 min 17.5 max 23.8 avg 20.4 C    month: 12:2026 min ...    year: 2026 min ...
ENTRY = re.compile(r"(?:(?:(\d\d):)?(\d\d):)?(20\d\d)"
                   r" min (-?\d+\.\d) max (-?\d+\.\d) avg (-?\d+\.\d|--) C")
# sent by itself every second or minute: time, date, temperature
OTHER = re.compile(r"\d\d:\d\d:\d\d|\d\d:\d\d:\d{4}|(?:-?\d+\.\d|--) C")


class ClockError(Exception):
    pass


def find_port():
    ports = [p.device for p in list_ports.comports()]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise ClockError("No serial port found.")
    raise ClockError("Several ports found, please give one: " + ", ".join(ports))


def lines_after(port, command):
    """Sends a command and yields the lines received until the timeout."""
    port.reset_input_buffer()
    port.write(command.encode("ascii") + b"\r")
    end = time.monotonic() + TIMEOUT
    buffer = b""
    while time.monotonic() < end:
        buffer += port.read(max(1, port.in_waiting))
        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)
            yield line.decode("ascii", "replace").strip()
    raise ClockError(f"No complete answer to {command}. Is the clock in UART mode?")


def parse_entry(line):
    """Returns (type, date, min, max, average) as text, None for other lines."""
    match = ENTRY.fullmatch(line)
    if not match:
        return None
    day, month, year, *values = match.groups()
    kind = "day" if day else "month" if month else "year"
    date = "-".join(part for part in (year, month, day) if part)
    return (kind, date, *("" if value == "--" else value for value in values))


def read_today(port):
    """Returns a list with one entry of the type "today", or an empty list."""
    for line in lines_after(port, "M"):
        entry = parse_entry(line)
        if entry:
            return [("today", *entry[1:])]
        if line == "NO DATA":
            return []
        if line == "ERROR" or "min" in line:
            raise ClockError(f"Wrong answer to M: {line!r}. Please try again.")


def read_history(port):
    """Returns a list of entries, see parse_entry()."""
    entries = []
    first = True
    for line in lines_after(port, "H"):
        entry = parse_entry(line)
        if entry:
            entries.append(entry)
        elif line == "END":
            return entries
        elif line == "NO DATA":
            return []
        elif line == "ERROR":
            raise ClockError("The clock does not know the command H.")
        elif line and not first and not OTHER.fullmatch(line):
            raise ClockError(f"Disturbed line received: {line!r}. Please try again.")
        first = False       # the first line may have been cut off


def read_history_checked(port):
    """Reads twice: a lost or changed line is noticed."""
    entries = read_history(port)
    if read_history(port) != entries:
        raise ClockError("Two readings are different. Please try again.")
    return entries


def save_csv(name, entries, excel):
    header = ("type", "date", "min_C", "max_C", "average_C")
    rows = [header]
    for kind, date, *values in entries:
        if excel:
            values = [value.replace(".", ",") for value in values]
        rows.append((kind, date, *values))

    delimiter = ";" if excel else ","
    with open(name, "x", newline="", encoding="utf-8") as file:     # x: never overwrites
        csv.writer(file, delimiter=delimiter).writerows(rows)

    with open(name, newline="", encoding="utf-8") as file:
        if [tuple(row) for row in csv.reader(file, delimiter=delimiter)] != rows:
            raise ClockError(f"{name} was not written correctly.")


def erase_history(port):
    for line in lines_after(port, "HERASE"):
        if line == "OK":
            break
        if line == "ERROR":
            raise ClockError("The clock does not know HERASE (older firmware?).")
    if read_history(port):
        raise ClockError("The history is still there after erasing.")


def set_time(port):
    """Sets the clock to the local time of the PC and checks the next time line."""
    # the RTC starts the second when it is written: send just before a full second
    target = datetime.now().replace(microsecond=0) + timedelta(seconds=2)
    command = target.strftime("T%Y-%m-%d %H:%M:%S")
    time.sleep(max(0.0, (target - datetime.now()).total_seconds() - SEND_TIME))

    accepted = False
    for line in lines_after(port, command):
        if line == "OK":
            accepted = True
        elif line == "ERROR":
            raise ClockError("The clock has not accepted the time (RTC problem?).")
        elif accepted and re.fullmatch(r"\d\d:\d\d:\d\d", line):
            now = datetime.now()
            hours, minutes, seconds = map(int, line.split(":"))
            shown = now.replace(hour=hours % 24, minute=minutes % 60,
                                second=seconds % 60, microsecond=0)
            difference = abs((now - shown).total_seconds())
            if min(difference, 86400 - difference) > 1.5:       # also at midnight
                raise ClockError(f"The clock sends {line}, the PC has {now:%H:%M:%S}.")
            print(f"Clock set to {target:%Y-%m-%d %H:%M:%S}, it now sends {line}.")
            return


def main():
    parser = argparse.ArgumentParser(
        description="Saves the temperature history of the clock as CSV.")
    parser.add_argument("port", nargs="?", help="serial port, for example COM5")
    parser.add_argument("-o", "--output", help="file name (default: history_DATE_TIME.csv)")
    parser.add_argument("--excel", action="store_true",
                        help="semicolon and decimal comma, for a German Excel")
    parser.add_argument("--erase", action="store_true",
                        help="erase the history in the clock after saving")
    parser.add_argument("--yes", action="store_true", help="erase without asking")
    parser.add_argument("--set-time", action="store_true",
                        help="only set the clock from the PC time, do not save the history")
    args = parser.parse_args()
    if args.set_time and (args.erase or args.yes or args.output or args.excel):
        parser.error("--set-time can't be combined with the options for the history")

    name = args.output or datetime.now().strftime("history_%Y-%m-%d_%H%M%S.csv")

    with serial.Serial(args.port or find_port(), BAUD_RATE,
                       timeout=0.2, write_timeout=2) as port:
        port.write(b"\r")           # ends garbage in the line buffer of the clock
        time.sleep(0.3)

        if args.set_time:
            set_time(port)
            return

        # today first: at midnight the day is then in both, not in none of them
        today = read_today(port)
        entries = read_history_checked(port)
        if not today and not entries:
            print("The clock has no temperatures yet, nothing saved or erased.")
            return
        save_csv(name, today + entries, args.excel)
        kinds = [entry[0] for entry in entries]
        print(f"{name}: {'today, ' if today else ''}{kinds.count('day')} days, "
              f"{kinds.count('month')} months, {kinds.count('year')} years")

        if not args.erase:
            return
        if not entries:
            print("The history is empty, nothing to erase.")
            return
        if not args.yes and input("Erase the history in the clock? (yes/no) ") != "yes":
            print("Not erased.")
            return
        # it may have changed while waiting for the answer (midnight)
        if read_history(port) != entries:
            raise ClockError("The history has changed since saving, not erased. "
                             "Please start again.")
        erase_history(port)
        print("Erased.")


if __name__ == "__main__":
    try:
        main()
    except (ClockError, OSError) as error:      # OSError: also serial and file errors
        sys.exit(f"Error: {error}")
    except KeyboardInterrupt:
        sys.exit("Cancelled.")
