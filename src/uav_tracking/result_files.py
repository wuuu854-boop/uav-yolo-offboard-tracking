"""File pairing shared by the trial recorder and the offline benchmark."""

from pathlib import Path


def raw_latency_path(summary: Path) -> Path:
    """Keep the original baseline name and isolate other experiments by stem."""
    if summary.name == "landing_error.csv":
        return summary.with_name("latency_raw.csv")
    return summary.with_name(f"{summary.stem}_latency_raw.csv")
