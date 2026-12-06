#!/usr/bin/env python3
"""Deterministic replay comparator enforcing Spectrum 3847 PR regression gates."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any


DEFAULT_MAX_POSE_DRIFT_METERS = 0.05
DEFAULT_MAX_HEADING_DRIFT_DEG = 2.0
DEFAULT_MAX_OVERRUN_RATE_PCT = 5.0


@dataclass(frozen=True)
class ComparisonResult:
  passed: bool
  max_pose_drift_meters: float
  max_heading_drift_deg: float
  overrun_rate_pct: float
  failures: tuple[str, ...]


def _wrap_deg(angle_deg: float) -> float:
  wrapped = (angle_deg + 180.0) % 360.0 - 180.0
  return wrapped


def compare_telemetry(
    baseline: dict[str, Any],
    candidate: dict[str, Any],
    *,
    max_pose_drift_meters: float = DEFAULT_MAX_POSE_DRIFT_METERS,
    max_heading_drift_deg: float = DEFAULT_MAX_HEADING_DRIFT_DEG,
    max_overrun_rate_pct: float = DEFAULT_MAX_OVERRUN_RATE_PCT,
) -> ComparisonResult:
  base_samples = baseline.get("samples", [])
  cand_samples = candidate.get("samples", [])
  failures: list[str] = []

  if len(base_samples) != len(cand_samples):
    failures.append(
        f"Sample count mismatch: baseline={len(base_samples)} candidate={len(cand_samples)}"
    )

  n = min(len(base_samples), len(cand_samples))
  max_pose = 0.0
  max_heading = 0.0
  overruns = 0

  for i in range(n):
    b = base_samples[i]
    c = cand_samples[i]
    dx = float(c["x"]) - float(b["x"])
    dy = float(c["y"]) - float(b["y"])
    pose_err = math.hypot(dx, dy)
    heading_err = abs(_wrap_deg(float(c["heading_deg"]) - float(b["heading_deg"])))
    max_pose = max(max_pose, pose_err)
    max_heading = max(max_heading, heading_err)
    if bool(c.get("loop_overrun", False)):
      overruns += 1

  overrun_pct = (100.0 * overruns / n) if n > 0 else 0.0

  if max_pose > max_pose_drift_meters:
    failures.append(
        f"Max pose drift {max_pose:.4f} m exceeds limit {max_pose_drift_meters:.4f} m"
    )
  if max_heading > max_heading_drift_deg:
    failures.append(
        f"Max heading drift {max_heading:.3f} deg exceeds limit {max_heading_drift_deg:.3f} deg"
    )
  if overrun_pct > max_overrun_rate_pct:
    failures.append(
        f"Loop overrun rate {overrun_pct:.2f}% exceeds limit {max_overrun_rate_pct:.2f}%"
    )

  return ComparisonResult(
      passed=len(failures) == 0,
      max_pose_drift_meters=max_pose,
      max_heading_drift_deg=max_heading,
      overrun_rate_pct=overrun_pct,
      failures=tuple(failures),
  )


def compare_files(
    baseline_path: Path,
    candidate_path: Path,
    *,
    max_pose_drift_meters: float = DEFAULT_MAX_POSE_DRIFT_METERS,
    max_heading_drift_deg: float = DEFAULT_MAX_HEADING_DRIFT_DEG,
    max_overrun_rate_pct: float = DEFAULT_MAX_OVERRUN_RATE_PCT,
) -> ComparisonResult:
  baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
  candidate = json.loads(candidate_path.read_text(encoding="utf-8"))
  return compare_telemetry(
      baseline,
      candidate,
      max_pose_drift_meters=max_pose_drift_meters,
      max_heading_drift_deg=max_heading_drift_deg,
      max_overrun_rate_pct=max_overrun_rate_pct,
  )
