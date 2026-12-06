#!/usr/bin/env python3
"""CLI regression gate wrapper for Spectrum 3847 deterministic replay checks."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from replay_compare import (
    DEFAULT_MAX_HEADING_DRIFT_DEG,
    DEFAULT_MAX_OVERRUN_RATE_PCT,
    DEFAULT_MAX_POSE_DRIFT_METERS,
    compare_files,
)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="Assert deterministic replay tolerances.")
  parser.add_argument("baseline", type=Path, help="Baseline replay telemetry JSON")
  parser.add_argument("candidate", type=Path, help="Candidate replay telemetry JSON")
  parser.add_argument("--max-pose-m", type=float, default=DEFAULT_MAX_POSE_DRIFT_METERS)
  parser.add_argument("--max-heading-deg", type=float, default=DEFAULT_MAX_HEADING_DRIFT_DEG)
  parser.add_argument("--max-overrun-pct", type=float, default=DEFAULT_MAX_OVERRUN_RATE_PCT)
  args = parser.parse_args(argv)

  res = compare_files(
      args.baseline,
      args.candidate,
      max_pose_drift_meters=args.max_pose_m,
      max_heading_drift_deg=args.max_heading_deg,
      max_overrun_rate_pct=args.max_overrun_pct,
  )
  status = "PASS" if res.passed else "FAIL"
  print(
      f"[{status}] max_pose_drift={res.max_pose_drift_meters:.4f}m "
      f"max_heading_drift={res.max_heading_drift_deg:.3f}deg "
      f"overrun_rate={res.overrun_rate_pct:.2f}%"
  )
  for msg in res.failures:
    print(f"  - {msg}", file=sys.stderr)
  return 0 if res.passed else 1


if __name__ == "__main__":
  raise SystemExit(main())
