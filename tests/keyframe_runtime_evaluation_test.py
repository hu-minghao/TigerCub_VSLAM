#!/usr/bin/env python3
"""Cross-check the GUI's C++ evaluator against the independent Python report."""

import importlib.util
import json
import math
from pathlib import Path
import sys

module_path = Path(__file__).resolve().parents[1] / "scripts/evaluate_euroc.py"
spec = importlib.util.spec_from_file_location("euroc_evaluator", module_path)
evaluator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(evaluator)
dataset, directory = map(Path, sys.argv[1:3])
reference = evaluator.evaluate(
    dataset, directory / "trajectory.csv", rpe_interval_ns=2_000_000_000)
runtime = json.loads((directory / "runtime_evaluation.json").read_text())
for key, expected in {
        "frames": reference["output_frames"],
        "expected_frames": reference["expected_frames"],
        "truth_covered_frames": reference["truth_covered_frames"],
        "rpe_interval_s": reference["rpe_interval_s"],
        "pairs": reference["translation_rpe_m"]["samples"],
        "complete": reference["complete"],
        "final": True,
}.items():
    assert runtime[key] == expected, (key, runtime[key], expected)
for key, expected in {
        "translation_rpe_cm": reference["translation_rpe_m"]["rmse"] * 100,
        "rotation_rpe_deg": reference["rotation_rpe_deg"]["rmse"],
        "ate_cm": reference["ate_se3_m"]["rmse"] * 100,
}.items():
    assert math.isclose(runtime[key], expected, rel_tol=1e-8, abs_tol=1e-8), (
        key, runtime[key], expected)
print("Runtime RPE/ATE agree with the independent evaluator, including coverage and pair counts")
