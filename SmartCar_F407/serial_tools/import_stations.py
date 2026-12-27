"""Preview the last explicit rcheck in an ArmSerial UTF-8 log. No serial I/O."""
import argparse
import re
from pathlib import Path

HEADER = Path(__file__).resolve().parents[1] / "Core" / "Inc" / "stations.h"
SITES = ("tt", "rough", "stash", "stack")
ROW = re.compile(r"site (\w+) set low=(\d+,\d+,\d+,\d+) above=(\d+,\d+,\d+,\d+)\s*$")


def read_report(text):
    # Don't splice incomplete reports together or accept simulator output.
    marker = list(re.finditer(r"(?m)\[[\d:.]+\] TX rcheck[ \t]*\r?$", text))
    if not marker:
        raise ValueError("No TX rcheck. Run rcheck in the ArmSerial console.")
    report = []
    for line in text[marker[-1].end():].splitlines():
        if " TX " in line or "SmartCar F407 Unified" in line or "teach " in line:
            raise ValueError("Missing report or later command. Run rcheck again.")
        if "site " not in line:
            continue
        row = ROW.search(line)
        if not row or row[1] != SITES[len(report)]:
            raise ValueError("Missing, invalid or out-of-order site data")
        points = [tuple(int(x) for x in item.split(",")) for item in row.groups()[1:]]
        for p in points:
            if max(p[:3]) > 4095 or not 0 < p[3] <= 1023:
                raise ValueError("Invalid servo ticks for " + row[1])
        low, high = points
        if abs(low[0]-high[0]) > 32 or low[1:3] == high[1:3]:
            raise ValueError("Check low and above for " + row[1])
        report.append(points)
        if len(report) == len(SITES):
            return report
    raise ValueError("Incomplete last report. Run rcheck again.")


def render(header, report):
    for site, pair in zip(SITES, report):
        key = "SITE_" + site.upper()
        lo, hi = ["{{" + ", ".join(map(str, p)) + "}}" for p in pair]
        value = "{ .low = " + lo + ", .above = " + hi + " }"
        pattern = r"(\[" + key + r"\]\s*=\s*)\{ .low = .*? .above = .*? \}"
        header, count = re.subn(pattern, lambda m: m[1] + value, header)
        if count != 1:
            raise ValueError("Unexpected stations.h format: " + key)
    return header


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--write", action="store_true", help="Update stations.h only. No build or flash.")
    args = parser.parse_args()
    try:
        report = read_report(args.log.read_text(encoding="utf-8-sig"))
        data = render(HEADER.read_text(encoding="utf-8"), report)
        print(data)
        if args.write:
            tmp = HEADER.with_suffix(".h.tmp")
            tmp.write_bytes(data.encode("utf-8"))
            tmp.replace(HEADER)
            print("Updated", HEADER)
        else:
            print("Preview only. Review the values before using --write.")
    except (OSError, ValueError) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
