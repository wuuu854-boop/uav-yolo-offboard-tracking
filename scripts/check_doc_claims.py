#!/usr/bin/env python3
"""Keep the test count quoted in the README equal to the real one.

A number in a README rots silently. This check makes the rot fail CI, so the
sentence "93 tests" cannot survive a commit that deletes or adds tests.

    python3 scripts/check_doc_claims.py

Count the items collected by pytest, including each parameter case and class
method. ROS integration tests have their own workflow and separate claims.
"""

from __future__ import annotations

import io
import re
import sys
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
README = REPO_ROOT / "README.md"
README_CLAIM = re.compile(r"`pytest` \((\d+) tests\)")
README_BADGE = re.compile(r"badge/tests-(\d+)-")


class _Collected:
    count = 0

    def pytest_collection_finish(self, session: pytest.Session) -> None:
        self.count = len(session.items)


def count_tests(root: Path = REPO_ROOT / "tests") -> int:
    """Count unit cases without executing them or parsing pytest's terminal output."""
    collector = _Collected()
    output = io.StringIO()
    args = ["--collect-only", "-q", "--ignore", str(root / "ros"), str(root)]
    with redirect_stdout(output), redirect_stderr(output):
        status = pytest.main(args, plugins=[collector])
    if status not in (pytest.ExitCode.OK, pytest.ExitCode.NO_TESTS_COLLECTED):
        raise RuntimeError(f"pytest collection failed:\n{output.getvalue()}")
    return collector.count


def claimed_tests(readme: Path = README) -> int | None:
    match = README_CLAIM.search(readme.read_text(encoding="utf-8"))
    return int(match.group(1)) if match else None


def claimed_badge(readme: Path = README) -> int | None:
    """The tests badge is a second place the same number can go stale."""
    match = README_BADGE.search(readme.read_text(encoding="utf-8"))
    return int(match.group(1)) if match else None


def main() -> int:
    try:
        actual = count_tests()
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    badge = claimed_badge()
    if badge is not None and badge != actual:
        print(f"README badge claims {badge} tests, pytest collected {actual}")
        return 1

    claimed = claimed_tests()
    if claimed is None:
        print("README does not state a test count; nothing to check")
        return 0
    if claimed != actual:
        print(f"README claims {claimed} tests, pytest collected {actual}")
        print("Update README.md (or add the tests) in the same commit.")
        return 1
    print(f"OK: README and pytest agree on {actual} unit tests")
    return 0


if __name__ == "__main__":
    sys.exit(main())
