#!/usr/bin/env python3
"""Estimate actual acceleration offline and insert/update it in the same CSV.

Fits local polynomials against real feedback timestamps. Each motor/trajectory
is processed separately, duplicate feedback timestamps share the same result,
and fits never bridge a gap larger than --max-gap-ms. Invalid/short segments get
an empty acceleration field. NumPy is the only third-party dependency.
"""

import argparse
from array import array
import csv
import fcntl
import math
import os
from pathlib import Path
import stat
import sys
import uuid

import numpy as np


def differentiate(times_us, values, window_ms, degree, max_gap_ms, derivative):
    """Return one estimate per input row, including repeated timestamp rows."""
    times_us = np.asarray(times_us, dtype=np.int64)
    values = np.asarray(values, dtype=float)
    if len(times_us) == 0:
        return np.empty(0)
    if np.any(np.diff(times_us) < 0):
        raise ValueError("Feedback timestamps decrease within one motor/trajectory")
    unique = np.r_[True, np.diff(times_us) != 0]
    inverse = np.cumsum(unique) - 1
    unique_times = times_us[unique]
    unique_values = values[unique]
    if np.any(values != unique_values[inverse]):
        raise ValueError("Repeated feedback timestamps have inconsistent measurements")
    result = np.full(len(unique_times), np.nan)
    boundaries = np.r_[0, np.flatnonzero(np.diff(unique_times) > max_gap_ms * 1000) + 1, len(unique_times)]
    half_window_s = window_ms / 2000.0
    for begin, end in zip(boundaries[:-1], boundaries[1:]):
        if end - begin < max(degree + 2, 7):
            continue
        times = (unique_times[begin:end] - unique_times[begin]).astype(float) * 1e-6
        segment = unique_values[begin:end]
        for i, center in enumerate(times):
            lower = np.searchsorted(times, center - half_window_s, side="left")
            upper = np.searchsorted(times, center + half_window_s, side="right")
            if upper - lower < max(degree + 2, 7):
                continue
            x = (times[lower:upper] - center) / half_window_s
            design = np.polynomial.polynomial.polyvander(x, degree)
            coefficients, _, rank, _ = np.linalg.lstsq(design, segment[lower:upper], rcond=None)
            if rank == degree + 1:
                result[begin + i] = math.factorial(derivative) * coefficients[derivative] / half_window_s ** derivative
    return result[inverse]


def process(path, window_ms=101.0, degree=3, max_gap_ms=20.0, source="velocity"):
    path = Path(path).resolve(strict=True)
    column = "acceleration_rad_s2"
    measurement = "velocity_rad_s" if source == "velocity" else "position_rad"
    derivative = 1 if source == "velocity" else 2
    if not math.isfinite(window_ms) or not math.isfinite(max_gap_ms) or window_ms <= 0 or max_gap_ms <= 0 or degree < derivative or degree > 5:
        raise ValueError("Positive windows/gaps and derivative <= degree <= 5 are required")
    temporary = path.with_name(f".{path.name}.acceleration-{uuid.uuid4().hex}.tmp")
    groups = {}
    total_rows = 0
    skipped_rows = 0
    try:
        with path.open("r", encoding="utf-8-sig", newline="") as original:
            try:
                fcntl.flock(original.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise ValueError("CSV is still being recorded or processed; run feedback_stop first") from error
            original_stat = os.fstat(original.fileno())
            reader = csv.DictReader(original)
            fields = reader.fieldnames
            if fields is None or len(fields) != len(set(fields)) or not {"monotonic_us", measurement}.issubset(fields):
                raise ValueError(f"CSV needs unique columns including monotonic_us and {measurement}")
            for row in reader:
                ordinal = total_rows
                total_rows += 1
                if None in row or any(value is None for value in row.values()):
                    raise ValueError(f"Malformed CSV at data row {total_rows}")
                if row.get("valid", "1") != "1":
                    skipped_rows += 1
                    continue
                try:
                    timestamp = int(row["monotonic_us"])
                    value = float(row[measurement])
                except (ValueError, TypeError) as error:
                    raise ValueError(f"Invalid measurement at data row {total_rows}") from error
                if timestamp <= 0 or not math.isfinite(value):
                    skipped_rows += 1
                    continue
                key = (row.get("index", "single"), row.get("trajectory_id", "0"))
                series = groups.setdefault(key, (array("q"), array("d"), array("Q")))
                series[0].append(timestamp)
                series[1].append(value)
                series[2].append(ordinal)
            acceleration = np.full(total_rows, np.nan)
            for times, values, ordinals in groups.values():
                acceleration[np.asarray(ordinals, dtype=np.int64)] = differentiate(
                    times, values, window_ms, degree, max_gap_ms, derivative)
            if not np.any(np.isfinite(acceleration)):
                raise ValueError("No segment has enough valid samples; original CSV was kept")
            output_fields = [name for name in fields if name != column]
            insert_at = output_fields.index("velocity_rad_s") + 1 if "velocity_rad_s" in output_fields else output_fields.index(measurement) + 1
            output_fields.insert(insert_at, column)
            original.seek(0)
            reader = csv.DictReader(original)
            with temporary.open("x", encoding="utf-8", newline="") as output:
                writer = csv.DictWriter(output, fieldnames=output_fields, lineterminator="\n")
                writer.writeheader()
                for ordinal, row in enumerate(reader):
                    value = acceleration[ordinal]
                    row[column] = format(value, ".10g") if np.isfinite(value) else ""
                    writer.writerow(row)
                output.flush()
                os.fsync(output.fileno())
                os.fchmod(output.fileno(), stat.S_IMODE(original_stat.st_mode))
            current = path.stat()
            if (current.st_ino, current.st_size, current.st_mtime_ns) != (
                    original_stat.st_ino, original_stat.st_size, original_stat.st_mtime_ns):
                raise ValueError("CSV changed while processing; original file was kept")
            os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
    return {"path": str(path), "rows": total_rows, "estimated": int(np.isfinite(acceleration).sum()),
            "empty": int(np.isnan(acceleration).sum()), "invalid_rows": skipped_rows,
            "source": measurement, "window_ms": window_ms, "degree": degree, "max_gap_ms": max_gap_ms}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--source", choices=["velocity", "position"], default="velocity")
    parser.add_argument("--window-ms", type=float, default=101.0)
    parser.add_argument("--degree", type=int, default=3)
    parser.add_argument("--max-gap-ms", type=float, default=20.0)
    args = parser.parse_args()
    try:
        result = process(args.csv, args.window_ms, args.degree, args.max_gap_ms, args.source)
    except (ValueError, OSError) as error:
        print(f"feedback_acceleration: {error}", file=sys.stderr)
        return 1
    print("Updated CSV in place:", result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
