"""Merges several CSV files of save_history.py into one, each date only once.

Needs only Python 3.

    python merge_history.py                          all history_*.csv in this folder
    python merge_history.py a.csv b.csv -o all.csv   these files, other result name
    python merge_history.py --excel                  ; and decimal comma, for a German Excel

Rules, if a date is in several files ("newest" = the file with the latest day):
    day      the newest file. A finished day replaces "today" of the same date
    month    lowest minimum and highest maximum of all files. The average is calculated
             from the days if all of them are there, otherwise from the newest file
    year     minimum and maximum like the month. The average is calculated from the months
             if the newest file does not have all of them (history was erased)
"""

import argparse
import calendar
import csv
import glob
import os
import re
import sys

HEADER = ["type", "date", "min_C", "max_C", "average_C"]
DATE_FORMAT = {
    "today": r"\d{4}-\d\d-\d\d",
    "day": r"\d{4}-\d\d-\d\d",
    "month": r"\d{4}-\d\d",
    "year": r"\d{4}",
}


class MergeError(Exception):
    pass


# ---- files; temperatures are integers in 0.1 °C, like in the clock ----

def to_tenths(text):
    """None for an empty field (today without an average)."""
    if text == "":
        return None
    if not re.fullmatch(r"-?\d+[.,]\d", text):
        raise ValueError
    return int(text.replace(",", "").replace(".", ""))


def to_text(tenths, excel):
    if tenths is None:
        return ""
    text = f"{'-' if tenths < 0 else ''}{abs(tenths) // 10}.{abs(tenths) % 10}"
    return text.replace(".", ",") if excel else text


def read_file(name):
    """Returns {type: {date: (min, max, average)}}."""
    data = {kind: {} for kind in DATE_FORMAT}
    with open(name, newline="", encoding="utf-8-sig") as file:
        delimiter = ";" if ";" in file.readline() else ","
        file.seek(0)
        rows = csv.reader(file, delimiter=delimiter)
        if next(rows, None) != HEADER:
            raise MergeError(f"{name} is no file of save_history.py.")
        for row in rows:
            if not row:
                continue
            try:
                kind, date, *values = row
                low, high, average = map(to_tenths, values)
                valid = (re.fullmatch(DATE_FORMAT[kind], date) and
                         low is not None and high is not None and
                         (average is not None or kind == "today") and
                         1 <= int(date[5:7] or 1) <= 12)
            except (ValueError, KeyError):
                valid = False
            if not valid:
                raise MergeError(f"{name}, line {rows.line_num}: can't read {row}.")
            data[kind][date] = (low, high, average)
    return data


def write_file(name, data, excel):
    with open(name, "x", newline="", encoding="utf-8") as file:     # x: never overwrites
        writer = csv.writer(file, delimiter=";" if excel else ",")
        writer.writerow(HEADER)
        for kind, entries in data.items():
            for date in sorted(entries, reverse=True):
                writer.writerow([kind, date] +
                                [to_text(value, excel) for value in entries[date]])


# ---- merging ----

def rounded(total, count):
    """Average, rounded like in history.c."""
    value = (abs(total) + count // 2) // count
    return -value if total < 0 else value


def days_in_month(month):
    return calendar.monthrange(int(month[:4]), int(month[5:7]))[1]


def merge_extremes(files, kind):
    """Lowest minimum, highest maximum, average of the newest file."""
    result = {}
    for data in files:
        for date, (low, high, average) in data[kind].items():
            if date in result:
                low = min(low, result[date][0])
                high = max(high, result[date][1])
            result[date] = (low, high, average)
    return result


def merge(files):
    """files: from the oldest to the newest."""
    days, today = {}, {}
    for data in files:
        days.update(data["day"])
        today.update(data["today"])
    today = {date: values for date, values in today.items() if date not in days}
    months = merge_extremes(files, "month")
    years = merge_extremes(files, "year")

    # months: from the days, if none is missing from the 1st on. A month which is
    # not the newest must have all its days
    newest = max(days)[:7] if days else ""
    recalculated = set()
    for month, (low, high, average) in months.items():
        values = [days[date] for date in days if date.startswith(month)]
        last = max((int(date[8:]) for date in days if date.startswith(month)), default=0)
        complete = len(values) == last and (month == newest or
                                            last == days_in_month(month))
        if values and complete:
            new = rounded(sum(value[2] for value in values), len(values))
            if new != average:
                recalculated.add(month)
            months[month] = (min([low] + [value[0] for value in values]),
                             max([high] + [value[1] for value in values]), new)

    # years: from the months, weighted by their days
    for year, (low, high, average) in years.items():
        parts = [month for month in months if month.startswith(year)]
        source = [data for data in files if year in data["year"]][-1]
        known = [month for month in source["month"] if month.startswith(year)]
        if parts and (len(parts) > len(known) or recalculated.intersection(parts)):
            total = count = 0
            for month in parts:
                weight = days_in_month(month)
                if month == newest:             # not over yet
                    weight = sum(date.startswith(month) for date in days)
                total += months[month][2] * weight
                count += weight
            average = rounded(total, count)
        years[year] = (min([low] + [months[month][0] for month in parts]),
                       max([high] + [months[month][1] for month in parts]), average)

    return {"today": today, "day": days, "month": months, "year": years}


def main():
    parser = argparse.ArgumentParser(
        description="Merges CSV files of save_history.py, each date only once.")
    parser.add_argument("files", nargs="*", default=["history_*.csv"],
                        help="CSV files, * is allowed (default: history_*.csv)")
    parser.add_argument("-o", "--output", default="temperature_history.csv",
                        help="result (default: temperature_history.csv)")
    parser.add_argument("--excel", action="store_true",
                        help="semicolon and decimal comma, for a German Excel")
    args = parser.parse_args()

    names = []
    for pattern in args.files:                  # Windows does not expand the *
        found = [pattern] if os.path.exists(pattern) else sorted(glob.glob(pattern))
        if not found:
            raise MergeError(f"No file found: {pattern}")
        names += [name for name in found if name not in names]

    files = []
    for name in names:
        data = read_file(name)
        latest = max([*data["day"], *data["today"]], default="")
        files.append((latest, os.path.getmtime(name), name, data))
    files.sort(key=lambda file: file[:3])       # the newest is the last

    result = merge([file[3] for file in files])
    write_file(args.output, result, args.excel)
    print(f"{len(files)} files -> {args.output}: {len(result['day'])} days, "
          f"{len(result['month'])} months, {len(result['year'])} years"
          + (f", {len(result['today'])} unfinished" if result["today"] else ""))


if __name__ == "__main__":
    try:
        main()
    except FileExistsError as error:
        sys.exit(f"Error: {error.filename} exists already. Give another name with -o.")
    except (MergeError, OSError, UnicodeDecodeError) as error:
        sys.exit(f"Error: {error}")
