"""Benchmark summary: the function that turns CSV rows into README claims."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from scripts.benchmark import (
    load_raw_latencies,
    load_rows,
    percentile,
    summarize,
    to_markdown,
)


def test_percentile_interpolates_between_neighbours():
    values = [1.0, 2.0, 3.0, 4.0]
    assert percentile(values, 50) == pytest.approx(2.5)
    assert percentile(values, 0) == pytest.approx(1.0)
    assert percentile(values, 100) == pytest.approx(4.0)


def test_percentile_of_one_value_is_that_value():
    assert percentile([7.0], 95) == pytest.approx(7.0)


def test_percentile_of_nothing_is_nan():
    assert math.isnan(percentile([], 50))


def test_summary_counts_successes_against_the_tolerance():
    rows = [
        {"trial": "1", "target_id": "0", "error_m": "0.5", "latency_p50_ms": "200"},
        {"trial": "2", "target_id": "0", "error_m": "1.0", "latency_p50_ms": "220"},
        {"trial": "3", "target_id": "1", "error_m": "2.0", "latency_p50_ms": "240"},
    ]
    summary = summarize(rows, tolerance=1.5)

    assert summary["trials"] == 3
    assert summary["successes"] == 2
    assert summary["error_median_m"] == pytest.approx(1.0)
    assert summary["error_p95_m"] == pytest.approx(1.9)
    assert summary["by_target"]["0"]["trials"] == 2


def test_raw_samples_are_pooled_before_the_percentile():
    # Per-trial medians are 100, 200, 300; their median is 200.
    # Pooled, the distribution is bimodal and the pooled p95 is 300.
    rows = [
        {"target_id": "0", "error_m": "0.5", "latency_p50_ms": "100"},
        {"target_id": "0", "error_m": "0.5", "latency_p50_ms": "200"},
        {"target_id": "0", "error_m": "0.5", "latency_p50_ms": "300"},
    ]
    raw = [100.0, 100.0, 100.0, 200.0, 200.0, 200.0, 300.0, 300.0, 300.0]

    summary = summarize(rows, raw_latencies=raw)

    assert summary["latency_p50_ms"] == pytest.approx(200.0)
    assert summary["latency_p95_ms"] == pytest.approx(300.0)
    assert summary["latency_source"] == "9 raw samples"


def test_without_raw_samples_the_source_is_stated_and_p95_is_nan():
    rows = [{"target_id": "0", "error_m": "0.5", "latency_p50_ms": "120"}]
    summary = summarize(rows)

    assert summary["latency_p50_ms"] == pytest.approx(120.0)
    assert math.isnan(summary["latency_p95_ms"])
    assert "per-trial medians" in summary["latency_source"]


def test_markdown_says_so_when_there_are_no_trials():
    assert "No trials recorded" in to_markdown(summarize([]))


def test_markdown_contains_the_numbers_and_the_latency_source():
    rows = [
        {"target_id": "0", "error_m": "0.4", "latency_p50_ms": "180"},
        {"target_id": "1", "error_m": "1.2", "latency_p50_ms": "200"},
    ]
    table = to_markdown(summarize(rows, raw_latencies=[150.0, 250.0]))

    assert "2/2" in table
    assert "| 0 | 1 |" in table
    assert "2 raw samples" in table


def test_load_rows_skips_empty_error_rows(tmp_path):
    path = tmp_path / "landing_error.csv"
    path.write_text(
        "trial,target_id,error_m,latency_p50_ms,latency_p95_ms,success,notes\n"
        "1,0,0.5,200,300,True,arrived\n"
        "2,,,,,,\n",
        encoding="utf-8",
    )
    rows = load_rows(path)
    assert len(rows) == 1
    assert rows[0]["error_m"] == "0.5"


def test_load_raw_latencies_reads_samples_and_tolerates_a_missing_file(tmp_path):
    missing = tmp_path / "latency_raw.csv"
    assert load_raw_latencies(missing) == []

    missing.write_text("trial,latency_ms\n1,101.5\n1,98.5\n", encoding="utf-8")
    assert load_raw_latencies(missing) == [101.5, 98.5]


def run_benchmark(path, *args):
    script = Path(__file__).resolve().parents[1] / "scripts" / "benchmark.py"
    return subprocess.run(
        [sys.executable, str(script), "--csv", str(path), *args],
        capture_output=True,
        text=True,
        cwd=script.parents[1],
        check=False,
    )


def test_cli_never_uses_the_baseline_for_an_unrelated_summary(tmp_path):
    summary = tmp_path / "second.csv"
    summary.write_text("trial,error_m,latency_p50_ms\n1,0.8,90\n", encoding="utf-8")
    (tmp_path / "latency_raw.csv").write_text("trial,latency_ms\n1,10\n", encoding="utf-8")

    result = run_benchmark(summary)
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["latency_p50_ms"] == 90
    assert report["latency_p95_ms"] is None
    assert "per-trial" in report["latency_source"]

    sidecar = tmp_path / "second_latency_raw.csv"
    sidecar.write_text("trial,latency_ms\n1,80\n1,100\n", encoding="utf-8")
    result = run_benchmark(summary)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["latency_p95_ms"] == pytest.approx(99.0)
    assert "2 raw samples" in run_benchmark(summary, "--markdown").stdout


def test_cli_uses_json_null_when_no_measurements_exist(tmp_path):
    summary = tmp_path / "landing_error.csv"
    summary.write_text("trial,error_m,latency_p50_ms\n", encoding="utf-8")
    result = run_benchmark(summary)
    assert result.returncode == 0, result.stderr
    assert "NaN" not in result.stdout
    report = json.loads(result.stdout)
    assert report["trials"] == 0
    assert report["success_rate"] is report["error_median_m"] is report["latency_p95_ms"] is None


def test_cli_checks_explicit_sample_files_and_their_trial_ids(tmp_path):
    summary = tmp_path / "second.csv"
    summary.write_text("trial,error_m,latency_p50_ms\n3,0.9,150\n4,0.1,\n", encoding="utf-8")
    raw = tmp_path / "legacy.csv"
    missing = run_benchmark(summary, "--raw", str(raw))
    assert missing.returncode != 0 and "legacy.csv" in missing.stderr
    raw.write_text("trial,latency_ms\n3,150\n8,20\n", encoding="utf-8")
    wrong = run_benchmark(summary, "--raw", str(raw))
    assert wrong.returncode != 0 and "trial" in wrong.stderr
    raw.write_text("trial,latency_ms\n3,150\n", encoding="utf-8")
    valid = run_benchmark(summary, "--raw", str(raw))
    assert valid.returncode == 0, valid.stderr
    assert json.loads(valid.stdout)["latency_p95_ms"] == 150
    summary.write_text("trial,error_m,latency_p50_ms\n3,0.9,150\n4,0.1,200\n", encoding="utf-8")
    partial = run_benchmark(summary, "--raw", str(raw))
    assert partial.returncode != 0 and "trial" in partial.stderr


def test_invalid_measurements_cannot_make_successes_or_nonstandard_json(tmp_path):
    summary = tmp_path / "landing_error.csv"
    for invalid in ("-1", "inf", "nan", "broken"):
        summary.write_text(f"trial,error_m\n1,{invalid}\n", encoding="utf-8")
        result = run_benchmark(summary)
        assert result.returncode != 0 and "error_m" in result.stderr
        assert "Traceback" not in result.stderr
    summary.write_text("trial,error_m\n1,1\n", encoding="utf-8")
    raw = tmp_path / "latency_raw.csv"
    raw.write_text("trial,latency_ms\n1,NaN\n", encoding="utf-8")
    result = run_benchmark(summary)
    assert result.returncode != 0 and "latency_ms" in result.stderr
    assert "Traceback" not in result.stderr
    assert "tolerance" in run_benchmark(summary, "--tolerance", "-1").stderr


def test_cli_reports_the_number_of_raw_samples_not_the_number_of_trial_medians(tmp_path):
    header = "trial,error_m,latency_p50_ms\n"
    (tmp_path / "landing_error.csv").write_text(header + "1,0.8,10\n2,0.4,50\n", encoding="utf-8")
    (tmp_path / "latency_raw.csv").write_text(
        "trial,latency_ms\n1,10\n1,10\n2,50\n", encoding="utf-8"
    )
    (tmp_path / "other.csv").write_text(header + "1,0.9,25\n", encoding="utf-8")
    baseline = json.loads(run_benchmark(tmp_path / "landing_error.csv").stdout)
    other = json.loads(run_benchmark(tmp_path / "other.csv").stdout)
    assert (baseline["trials"], baseline["latency_samples"]) == (2, 3)
    assert baseline["latency_p50_ms"] == 10
    assert baseline["latency_p95_ms"] == pytest.approx(46)
    assert (other["trials"], other["latency_samples"]) == (1, 0)
    assert other["latency_p50_ms"] == 25
    assert other["latency_p95_ms"] is None
