#!/usr/bin/env python3
"""Unit tests for Spectrum 3847 replay comparator and CI assertion gates."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from ci_assert import main as ci_assert_main
from replay_compare import compare_telemetry


class ReplayCompareTest(unittest.TestCase):

  def test_passes_within_pose_heading_and_overrun_budgets(self) -> None:
    baseline = {
        "samples": [
            {"x": 1.0, "y": 2.0, "heading_deg": 179.5, "loop_overrun": False},
            {"x": 2.0, "y": 2.5, "heading_deg": 0.0, "loop_overrun": False},
        ]
    }
    candidate = {
        "samples": [
            {"x": 1.02, "y": 2.01, "heading_deg": -179.5, "loop_overrun": False},
            {"x": 2.01, "y": 2.52, "heading_deg": 1.2, "loop_overrun": False},
        ]
    }
    res = compare_telemetry(baseline, candidate)
    self.assertTrue(res.passed)
    self.assertLessEqual(res.max_pose_drift_meters, 0.05)
    self.assertAlmostEqual(res.max_heading_drift_deg, 1.2, places=6)

  def test_fails_when_pose_heading_or_overrun_exceeds_thresholds(self) -> None:
    baseline = {
        "samples": [
            {"x": 1.0, "y": 1.0, "heading_deg": 0.0, "loop_overrun": False},
            {"x": 2.0, "y": 1.0, "heading_deg": 0.0, "loop_overrun": False},
        ]
    }
    candidate = {
        "samples": [
            {"x": 1.08, "y": 1.0, "heading_deg": 3.5, "loop_overrun": True},
            {"x": 2.0, "y": 1.0, "heading_deg": 0.0, "loop_overrun": False},
        ]
    }
    res = compare_telemetry(baseline, candidate)
    self.assertFalse(res.passed)
    self.assertEqual(3, len(res.failures))

  def test_ci_assert_cli_returns_zero_on_pass_and_one_on_fail(self) -> None:
    with tempfile.TemporaryDirectory() as tmp:
      p_base = Path(tmp) / "base.json"
      p_good = Path(tmp) / "good.json"
      p_bad = Path(tmp) / "bad.json"
      p_base.write_text(json.dumps({"samples": [{"x": 0.0, "y": 0.0, "heading_deg": 0.0}]}))
      p_good.write_text(json.dumps({"samples": [{"x": 0.01, "y": 0.0, "heading_deg": 0.5}]}))
      p_bad.write_text(json.dumps({"samples": [{"x": 0.15, "y": 0.0, "heading_deg": 0.0}]}))
      self.assertEqual(0, ci_assert_main([str(p_base), str(p_good)]))
      self.assertEqual(1, ci_assert_main([str(p_base), str(p_bad)]))


if __name__ == "__main__":
  unittest.main()
