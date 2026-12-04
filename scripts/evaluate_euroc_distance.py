#!/usr/bin/env python3
"""Fixed-distance EuRoC acceptance; evaluation only, never an estimator input."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from evaluate_euroc import (matrix, read_camera_times, read_estimates, read_truth,
                            rotation_from_matrix, summarize)


def interpolate_rotations(rotations, lower, upper, fraction):
    relative = np.swapaxes(rotations[lower], 1, 2) @ rotations[upper]
    increment = rotation_from_matrix(relative).as_rotvec() * fraction[:, None]
    from scipy.spatial.transform import Rotation
    return rotations[lower] @ matrix(Rotation.from_rotvec(increment))


def distance_errors(positions, rotations, truth_positions, truth_rotations, distance=1.0):
    """All overlapping starts, exact GT polyline distance, common interpolation.

    Both trajectories have already been sampled at the SAME image timestamps.
    There is no smoothing, scale fitting, low-speed filtering or nearest-endpoint
    pairing. SO(3) interpolation follows the shortest quaternion arc.
    """
    if not np.isfinite(distance) or distance <= 0:
        raise ValueError("Distance must be finite and positive")
    count = len(truth_positions)
    if count < 2 or any(len(x) != count for x in (positions, rotations, truth_rotations)):
        raise ValueError("Distance evaluation requires matching pose arrays")
    if not all(np.isfinite(x).all() for x in (positions, rotations, truth_positions, truth_rotations)):
        raise ValueError("Non-finite distance evaluation poses")
    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(truth_positions, axis=0), axis=1))]
    targets = path + distance
    upper = np.searchsorted(path, targets, side="left")
    starts = np.flatnonzero(upper < count)
    upper = upper[starts]
    lower = upper - 1
    if not len(starts):
        raise ValueError("Reference has no complete distance segments")
    fraction = (targets[starts] - path[lower]) / (path[upper] - path[lower])
    end_estimate = positions[lower] + fraction[:, None] * (positions[upper] - positions[lower])
    end_truth = truth_positions[lower] + fraction[:, None] * (truth_positions[upper] - truth_positions[lower])
    end_rotation = interpolate_rotations(rotations, lower, upper, fraction)
    end_truth_rotation = interpolate_rotations(truth_rotations, lower, upper, fraction)
    estimate_inverse = np.swapaxes(rotations[starts], 1, 2)
    truth_inverse = np.swapaxes(truth_rotations[starts], 1, 2)
    estimate_delta = np.einsum("nij,nj->ni", estimate_inverse, end_estimate - positions[starts])
    truth_delta = np.einsum("nij,nj->ni", truth_inverse, end_truth - truth_positions[starts])
    translation = np.linalg.norm(estimate_delta - truth_delta, axis=1) / distance * 100
    error_rotation = np.swapaxes(truth_inverse @ end_truth_rotation, 1, 2) @ (estimate_inverse @ end_rotation)
    rotation = np.rad2deg(np.linalg.norm(rotation_from_matrix(error_rotation).as_rotvec(), axis=1)) / distance
    return translation, rotation, starts, lower, upper, fraction, path


def evaluate(dataset, trajectory, distance=1.0):
    expected = read_camera_times(dataset)
    times, positions, rotations, valid, statuses = read_estimates(trajectory)
    coverage = np.array_equal(times, expected) and bool(valid.all())
    manifest = Path(trajectory).parent / "run.json"
    completed = not manifest.exists() or json.loads(manifest.read_text()).get("completed", False)
    result = {
        "passed": False, "complete": coverage, "run_completed": bool(completed),
        "expected_frames": len(expected), "output_frames": len(times),
        "valid_frames": int(valid.sum()), "distance_m": distance,
        "reference_sampling": "all cam0 image timestamps; linear position and SO(3) SLERP",
        "segment_selection": "all overlapping starts; exact reference camera polyline distance",
        "scale_alignment": False, "translation_limit_percent": 0.5,
        "rotation_limit_deg_per_m": 0.001,
        "statuses": {s: statuses.count(s) for s in sorted(set(statuses))},
    }
    if not coverage:
        result["failure"] = "Incomplete or invalid image trajectory; distance pairing was not redefined"
        return result, []
    overlap, truth_positions, truth_rotations = read_truth(dataset, expected)
    selected_times = times[overlap]
    t, r, starts, lower, upper, fraction, path = distance_errors(
        positions[overlap], rotations[overlap], truth_positions, truth_rotations, distance)
    result.update({"truth_covered_frames": int(overlap.sum()), "unscored_frames": int((~overlap).sum()),
                   "reference_path_m": float(path[-1]), "translation_rpe_percent": summarize(t),
                   "rotation_rpe_deg_per_m": summarize(r)})
    result["passed"] = bool(completed) and result["translation_rpe_percent"]["rmse"] < 0.5 and result["rotation_rpe_deg_per_m"]["rmse"] < 0.001
    segments = []
    for k, start in enumerate(starts):
        end = int(selected_times[lower[k]]) + int(round(fraction[k] * int(selected_times[upper[k]] - selected_times[lower[k]])))
        segments.append({"start_ns": int(selected_times[start]), "end_ns": end,
                         "duration_s": (end - int(selected_times[start])) * 1e-9,
                         "translation_percent": float(t[k]), "rotation_deg_per_m": float(r[k])})
    return result, segments


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--segments", type=Path)
    args = parser.parse_args()
    result, segments = evaluate(args.dataset, args.trajectory)
    report = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(report + "\n")
    if args.segments:
        with args.segments.open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=["start_ns", "end_ns", "duration_s", "translation_percent", "rotation_deg_per_m"])
            writer.writeheader()
            writer.writerows(segments)
    print(report)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
