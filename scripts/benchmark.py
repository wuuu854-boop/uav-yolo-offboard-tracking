#!/usr/bin/env python3
"""Summarise ``results/landing_error.csv`` into the table that goes in the README.

The CSV is written by the control node during a trial. This script is the only
thing allowed to turn those rows into a claim, so the statistic is defined here
once instead of being recomputed by hand in a chat window.

Latency is pooled from the summary's own sample file when it exists. Averaging per-trial
percentiles is not the same as the percentile of the run, and a p95 built that
way is meaningless — so the fallback says which source it used.

    python3 scripts/benchmark.py --csv results/landing_error.csv
    python3 scripts/benchmark.py --csv results/landing_error.csv --markdown
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from uav_tracking.result_files import raw_latency_path  # noqa: E402


def _measurement(value: str, field: str, path: Path, line: int) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        number = math.nan
    if not math.isfinite(number) or number < 0:
        raise ValueError(f"{path}:{line}: {field} must be finite and non-negative")
    return number


def load_rows(path: Path) -> list[dict]:
    rows = []
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if "error_m" not in (reader.fieldnames or []):
            raise ValueError(f"{path}: missing error_m column")
        for row in reader:
            if not row.get("error_m"):
                continue
            for field in ("error_m", "latency_p50_ms", "latency_p95_ms"):
                if row.get(field):
                    _measurement(row[field], field, path, reader.line_num)
            rows.append(row)
    return rows


def load_raw_latencies(path: Path, rows: list[dict] | None = None) -> list[float]:
    """Read samples, checking ownership and coverage when a trial summary is supplied."""
    if not path.exists():
        return []
    samples = []
    observed = set()
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if "latency_ms" not in (reader.fieldnames or []):
            raise ValueError(f"{path}: missing latency_ms column")
        for row in reader:
            if row.get("latency_ms") in (None, ""):
                continue
            samples.append(_measurement(row["latency_ms"], "latency_ms", path, reader.line_num))
            observed.add(row.get("trial"))
    if rows is not None:
        trials = {r.get("trial") for r in rows}
        required = {
            r.get("trial") for r in rows if r.get("latency_p50_ms") or r.get("latency_p95_ms")
        }
        if len(trials) != len(rows) or not all(trials):
            raise ValueError("pairing raw samples requires unique, non-empty trial IDs")
        if not required <= observed <= trials:
            raise ValueError(f"{path}: raw sample trial IDs do not match the summary")
    return samples


def percentile(values: list[float], q: float) -> float:
    """Linear-interpolated percentile; ``nan`` for an empty list.

    Interpolation rather than nearest-rank, to match what numpy and most
    dashboards report. Quoting a different definition than the tool a reviewer
    would check against is a good way to look wrong while being right.
    """
    return _percentile_sorted(sorted(values), q)


def _percentile_sorted(ordered: list[float], q: float) -> float:
    if not ordered:
        return float("nan")
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * q / 100.0
    lower, upper = math.floor(position), math.ceil(position)
    if lower == upper:
        return ordered[int(position)]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def _as_float(value: str) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def summarize(
    rows: list[dict],
    tolerance: float = 1.5,
    raw_latencies: list[float] | None = None,
) -> dict:
    errors = []
    by_target: dict[str, list[float]] = {}
    for row in rows:
        error = _as_float(row.get("error_m"))
        target = str(row.get("target_id", "?"))
        if error is not None:
            errors.append(error)
            by_target.setdefault(target, []).append(error)

    if raw_latencies:
        ordered = sorted(raw_latencies)
        latency_p50 = _percentile_sorted(ordered, 50)
        latency_p95 = _percentile_sorted(ordered, 95)
        latency_source = f"{len(raw_latencies)} raw samples"
    else:
        trial_medians = [
            value for row in rows if (value := _as_float(row.get("latency_p50_ms"))) is not None
        ]
        latency_p50 = percentile(trial_medians, 50)
        latency_p95 = float("nan")
        latency_source = "per-trial medians (no raw file)" if trial_medians else "none"

    errors.sort()
    successes = sum(1 for value in errors if value <= tolerance)
    return {
        "trials": len(errors),
        "successes": successes,
        "success_rate": (successes / len(errors)) if errors else float("nan"),
        "error_median_m": _percentile_sorted(errors, 50),
        "error_p95_m": _percentile_sorted(errors, 95),
        "latency_p50_ms": latency_p50,
        "latency_p95_ms": latency_p95,
        "latency_source": latency_source,
        "latency_samples": len(raw_latencies) if raw_latencies else 0,
        "tolerance_m": tolerance,
        "by_target": {
            target: {"trials": len(values), "error_median_m": percentile(values, 50)}
            for target, values in sorted(by_target.items())
        },
    }


def to_markdown(summary: dict) -> str:
    if not summary["trials"]:
        return "No trials recorded yet. Run `make e2e` and re-run this script."

    tolerance = summary["tolerance_m"]
    p50 = summary["latency_p50_ms"]
    p95 = summary["latency_p95_ms"]
    p50_text = "n/a" if math.isnan(p50) else f"{p50:.0f}"
    p95_text = "n/a" if math.isnan(p95) else f"{p95:.0f}"

    lines = [
        f"| trials | success (<= {tolerance:.1f} m) | error median (m) | error p95 (m) "
        f"| latency p50 (ms) | latency p95 (ms) |",
        "|---|---|---|---|---|---|",
        f"| {summary['trials']} | {summary['successes']}/{summary['trials']} "
        f"({summary['success_rate']:.0%}) | {summary['error_median_m']:.2f} "
        f"| {summary['error_p95_m']:.2f} | {p50_text} | {p95_text} |",
        "",
        f"Latency source: {summary['latency_source']}.",
        "",
        "| target | trials | error median (m) |",
        "|---|---|---|",
    ]
    for target, stats in summary["by_target"].items():
        lines.append(f"| {target} | {stats['trials']} | {stats['error_median_m']:.2f} |")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default="results/landing_error.csv")
    parser.add_argument(
        "--raw",
        help="sample CSV (default: latency_raw.csv for landing_error.csv, otherwise <stem>_latency_raw.csv)",
    )
    parser.add_argument("--tolerance", type=float, default=1.5, help="success threshold in metres")
    parser.add_argument(
        "--markdown", action="store_true", help="print a markdown table instead of JSON"
    )
    args = parser.parse_args()

    if not math.isfinite(args.tolerance) or args.tolerance < 0:
        parser.error("--tolerance must be finite and non-negative")
    path = Path(args.csv)
    raw_path = Path(args.raw) if args.raw else raw_latency_path(path)
    try:
        rows = load_rows(path)
        raw = load_raw_latencies(raw_path, rows)
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
    if args.raw and not raw:
        parser.error(f"no raw samples found in {raw_path}")
    summary = summarize(rows, tolerance=args.tolerance, raw_latencies=raw)
    if args.markdown:
        print(to_markdown(summary))
    else:
        # Keep NaN for numerical callers, but never emit non-standard JSON.
        report = {
            key: None if isinstance(value, float) and math.isnan(value) else value
            for key, value in summary.items()
        }
        print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
