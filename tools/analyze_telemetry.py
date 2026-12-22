#!/usr/bin/env python3
"""Summarize best-effort CSV controller telemetry without third-party packages."""
import argparse
import collections
import csv
import math
import statistics

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture")
    args = parser.parse_args()
    states = collections.Counter()
    faults = collections.Counter()
    errors = []
    peak_pwm = 0.0
    n = 0
    with open(args.capture, encoding="utf-8", errors="replace") as source:
        for row in csv.reader(source):
            if len(row) != 11 or row[1] not in {
                "TRACK", "JUNCTION", "TURN", "RECOVER", "STOPPED", "FAULT", "CAL"
            }:
                continue
            try:
                int(row[0])
                int(row[2], 16)
                vals = [float(v) for v in row[3:10]]
                if not all(math.isfinite(v) for v in vals):
                    continue
            except ValueError:
                continue
            n += 1
            states[row[1]] += 1
            if row[1] == "TRACK":
                errors.append(abs(vals[0]))
            if row[1] == "FAULT":
                faults[row[-1]] += 1
            peak_pwm = max(peak_pwm, abs(vals[-2]), abs(vals[-1]))
    if not n:
        parser.exit(1, "No valid telemetry samples found. Enable TELEM ON and capture CSV output.\n")
    print(f"Samples: {n} | Peak commanded PWM: {peak_pwm:.0f}")
    print("Sample counts by state:", dict(states))
    print("Fault sample counts (not distinct events):", dict(faults))
    if errors:
        print(f"TRACK mean absolute error: {statistics.mean(errors):.3f}")
        print(f"TRACK RMS error: {math.sqrt(statistics.mean(e*e for e in errors)):.3f}")
        print(f"TRACK maximum absolute error: {max(errors):.3f}")
    print("Error is normalized sensor position, not measured lateral distance; sample counts are not exact durations.")

if __name__ == "__main__":
    main()
