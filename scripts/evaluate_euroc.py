#!/usr/bin/env python3
"""Independent, metric-scale EuRoC trajectory acceptance (never used by SLAM)."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def matrix(rotation):
    return rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()


def rotation_from_matrix(value):
    return Rotation.from_matrix(value) if hasattr(Rotation, "from_matrix") else Rotation.from_dcm(value)


def read_calibration(path):
    text = Path(path).read_text()
    start = text.index("[", text.index("T_BS:"))
    end = text.index("]", start)
    return np.fromstring(text[start + 1:end].replace(",", " "), sep=" ").reshape(4, 4)


def read_camera_times(dataset):
    with (dataset / "cam0/data.csv").open() as stream:
        return np.array([int(row[0]) for row in csv.reader(stream)
                         if row and not row[0].startswith("#")], dtype=np.int64)


def read_estimates(path):
    with Path(path).open() as stream:
        rows = list(csv.DictReader(stream))
    times = np.array([int(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    positions = np.array([[float(row[k]) for k in ("tx", "ty", "tz")] for row in rows])
    quaternions = np.array([[float(row[k]) for k in ("qx", "qy", "qz", "qw")]
                            for row in rows])
    valid = np.array([row.get("valid", "1") == "1" for row in rows])
    statuses = [row.get("status", "unknown") for row in rows]
    if len(times) == 0 or not np.all(np.isfinite(positions)):
        raise ValueError("Empty trajectory or non-finite positions")
    if not np.all(np.isfinite(quaternions)) or not np.allclose(
            np.linalg.norm(quaternions, axis=1), 1, atol=1e-5):
        raise ValueError("Non-finite or non-unit trajectory quaternion")
    if np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory timestamps must be strictly increasing")
    tum_path = Path(path).with_suffix(".tum")
    if tum_path.exists():
        validate_tum(tum_path, times, positions, quaternions)
    return times, positions, matrix(Rotation.from_quat(quaternions)), valid, statuses


def validate_tum(path, times, positions, quaternions):
    stamps, values = [], []
    for line in path.read_text().splitlines():
        if not line or line.startswith("#"):
            continue
        words = line.split(" ")
        if len(words) != 8 or any(not word for word in words):
            raise ValueError("TUM export must contain exactly eight single-space-separated fields")
        seconds, nanos = words[0].split(".")
        if len(nanos) != 9:
            raise ValueError("TUM export must preserve nanosecond timestamps")
        stamps.append(int(seconds) * 1_000_000_000 + int(nanos))
        values.append([float(word) for word in words[1:]])
    data = np.array(values)
    if not np.array_equal(stamps, times) or data.shape != (len(times), 7):
        raise ValueError("TUM export does not cover the CSV trajectory")
    if not np.isfinite(data).all() or not np.allclose(
            data, np.column_stack((positions, quaternions)), rtol=1e-13, atol=1e-13):
        raise ValueError("TUM export and CSV poses differ")


def read_truth(dataset, times):
    with (dataset / "state_groundtruth_estimate0/data.csv").open() as stream:
        rows = [row for row in csv.reader(stream) if row and not row[0].startswith("#")]
    stamps = np.array([int(row[0]) for row in rows], dtype=np.int64)
    values = np.array([[float(value) for value in row[1:8]] for row in rows])
    selected = (times >= stamps[0]) & (times <= stamps[-1])
    query = (times[selected] - stamps[0]).astype(float) * 1e-9
    source = (stamps - stamps[0]).astype(float) * 1e-9
    positions = np.column_stack([np.interp(query, source, values[:, i]) for i in range(3)])
    rotations = matrix(Slerp(source, Rotation.from_quat(values[:, [4, 5, 6, 3]]))(query))
    body_from_camera = read_calibration(dataset / "cam0/sensor.yaml")
    positions += np.einsum("nij,j->ni", rotations, body_from_camera[:3, 3])
    rotations = rotations @ body_from_camera[:3, :3]
    return selected, positions, rotations


def summarize(errors):
    if len(errors) == 0:
        raise ValueError("No error pairs: cannot report a passing metric")
    return {"rmse": float(np.sqrt(np.mean(errors ** 2))),
            "median": float(np.median(errors)), "p95": float(np.percentile(errors, 95)),
            "max": float(np.max(errors)), "samples": len(errors)}


def relative_errors(times, positions, rotations, truth_positions, truth_rotations,
                    interval_ns=1_000_000_000, tolerance_ns=1_000_000):
    ends = np.searchsorted(times, times + interval_ns)
    previous = np.maximum(ends - 1, 0)
    ends = np.minimum(ends, len(times) - 1)
    use_previous = abs(times[previous] - times - interval_ns) < abs(
        times[ends] - times - interval_ns)
    ends[use_previous] = previous[use_previous]
    starts = np.flatnonzero((ends > np.arange(len(times))) &
                           (abs(times[ends] - times - interval_ns) <= tolerance_ns))
    ends = ends[starts]
    rt = np.swapaxes(truth_rotations[starts], 1, 2)
    re = np.swapaxes(rotations[starts], 1, 2)
    truth_delta = np.einsum("nij,nj->ni", rt, truth_positions[ends] - truth_positions[starts])
    estimate_delta = np.einsum("nij,nj->ni", re, positions[ends] - positions[starts])
    translation = np.linalg.norm(estimate_delta - truth_delta, axis=1)
    rotation = np.swapaxes(rt @ truth_rotations[ends], 1, 2) @ (re @ rotations[ends])
    angles = np.rad2deg(np.linalg.norm(rotation_from_matrix(rotation).as_rotvec(), axis=1))
    return translation, angles


def evaluate(dataset, trajectory, *, rpe_interval_ns=1_000_000_000):
    expected = read_camera_times(dataset)
    times, positions, rotations, valid, statuses = read_estimates(trajectory)
    coverage = len(times) == len(expected) and np.array_equal(times, expected) and bool(valid.all())
    manifest = Path(trajectory).parent / "run.json"
    completed = not manifest.exists() or json.loads(manifest.read_text()).get("completed", False)
    overlap, truth_positions, truth_rotations = read_truth(dataset, times)
    selected = overlap & valid
    # Do not remove invalid interior frames and then form misleading frame-index pairs.
    if not np.array_equal(selected, overlap):
        raise ValueError("Invalid trajectory poses in the truth-covered interval")
    t, r = relative_errors(times[selected], positions[selected], rotations[selected],
                           truth_positions, truth_rotations, rpe_interval_ns)
    t_frame, r_frame = relative_errors(times[selected], positions[selected], rotations[selected],
                                       truth_positions, truth_rotations, 50_000_000)
    estimate = positions[selected]
    a = estimate - estimate.mean(axis=0)
    b = truth_positions - truth_positions.mean(axis=0)
    u, _, vt = np.linalg.svd(a.T @ b)
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u @ vt)
    alignment = u @ correction @ vt
    ate = np.linalg.norm(a @ alignment - b, axis=1)
    result = {
        "passed": bool(completed) and coverage and float(np.sqrt(np.mean(t ** 2))) < .02 and
        float(np.sqrt(np.mean(r ** 2))) < 2,
        "complete": coverage, "run_completed": bool(completed),
        "expected_frames": len(expected), "output_frames": len(times),
        "valid_frames": int(valid.sum()), "truth_covered_frames": int(selected.sum()),
        "unscored_frames": int((~overlap).sum()),
        "max_output_gap_s": float(np.max(np.diff(times)) * 1e-9) if len(times) > 1 else None,
        "statuses": {status: statuses.count(status) for status in sorted(set(statuses))},
        "rpe_interval_s": rpe_interval_ns / 1_000_000_000, "scale_alignment": False,
        "translation_rpe_m": summarize(t), "rotation_rpe_deg": summarize(r),
        "adjacent_translation_rpe_m": summarize(t_frame),
        "adjacent_rotation_rpe_deg": summarize(r_frame), "ate_se3_m": summarize(ate),
    }
    return result


def export_truth(dataset, trajectory, path):
    times, _, _, _, _ = read_estimates(trajectory)
    selected, positions, rotations = read_truth(dataset, times)
    quaternions = rotation_from_matrix(rotations).as_quat()
    with path.open("w") as stream:
        for timestamp, position, quaternion in zip(times[selected], positions, quaternions):
            seconds, nanos = divmod(int(timestamp), 1_000_000_000)
            values = " ".join(f"{value:.16g}" for value in [*position, *quaternion])
            stream.write(f"{seconds}.{nanos:09d} {values}\n")


def plot_report(dataset, trajectory, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times, positions, rotations, _, _ = read_estimates(trajectory)
    selected, truth, truth_rotations = read_truth(dataset, times)
    estimate = positions[selected]
    a, b = estimate - estimate.mean(axis=0), truth - truth.mean(axis=0)
    u, _, vt = np.linalg.svd(a.T @ b)
    sign = np.eye(3)
    sign[2, 2] = np.linalg.det(u @ vt)
    aligned = a @ (u @ sign @ vt) + truth.mean(axis=0)
    translation, rotation = relative_errors(times[selected], estimate, rotations[selected],
                                             truth, truth_rotations)
    figure, axes = plt.subplots(1, 3, figsize=(15, 4.5), constrained_layout=True)
    axes[0].plot(truth[:, 0], truth[:, 1], label="Ground truth", color="black", linewidth=1.4)
    axes[0].plot(aligned[:, 0], aligned[:, 1], label="Estimate (SE3 aligned)", linewidth=1)
    axes[0].set(xlabel="World x (m)", ylabel="World y (m)", title="Trajectory, XY view")
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].legend(fontsize=8)
    for axis, errors, limit, unit, title in zip(axes[1:], [translation * 100, rotation],
                                               [2, 2], ["cm", "degrees"], ["Translation", "Rotation"]):
        rmse = np.sqrt(np.mean(errors ** 2))
        axis.plot(errors, linewidth=.6)
        axis.axhline(limit, color="tab:red", linestyle="--", label="RMSE acceptance threshold")
        axis.set(xlabel="Overlapping 1-second pair index", ylabel=f"RPE ({unit})",
                 title=f"{title} RPE: RMSE {rmse:.4f} {unit}")
        axis.grid(alpha=.25)
        axis.legend(fontsize=7)
    figure.suptitle("EuRoC MH_01_easy — full stereo keyframe trajectory; no scale fitting")
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="EuRoC mav0 directory")
    parser.add_argument("trajectory", type=Path, help="trajectory.csv from the keyframe executable")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--export-truth", type=Path, help="Export camera-frame truth at scored timestamps for independent tools")
    parser.add_argument("--plot", type=Path, help="Save trajectory and RPE plots")
    args = parser.parse_args()
    result = evaluate(args.dataset, args.trajectory)
    report = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(report + "\n")
    if args.export_truth:
        export_truth(args.dataset, args.trajectory, args.export_truth)
    if args.plot:
        plot_report(args.dataset, args.trajectory, args.plot)
    print(report)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
