#!/usr/bin/env python3
"""Unified single-command verification runner (Spectrum 3847 tools/check.py pattern)."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path


def _run(cmd: list[str], cwd: Path) -> int:
  print(f"+ {' '.join(cmd)}", flush=True)
  return subprocess.run(cmd, cwd=cwd, check=False).returncode


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="Run formatting, Gradle checks, and replay tool tests.")
  parser.add_argument("--fix", action="store_true", help="Apply Spotless formatting before checks.")
  parser.add_argument("--tools-only", action="store_true", help="Run only Python tool tests.")
  args = parser.parse_args(argv)

  repo_root = Path(__file__).resolve().parent.parent
  rc = _run([sys.executable, "-m", "unittest", "discover", "-s", "tools", "-p", "test_*.py", "-v"], repo_root)
  if rc != 0 or args.tools_only:
    return rc

  gradlew = "gradlew.bat" if os.name == "nt" else "./gradlew"
  gradle_tasks = ["spotlessApply", "check"] if args.fix else ["check"]
  return _run([gradlew, *gradle_tasks], repo_root)


if __name__ == "__main__":
  raise SystemExit(main())
