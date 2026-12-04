#!/usr/bin/env python3
"""Evaluation-only epipolar consistency diagnostic, never an estimator input.

These selected pair diagnostics do not replace the fixed-distance acceptance
metric, and cannot by themselves prove that the reference or calibration is bad.
"""
import argparse
import json
import struct
from pathlib import Path

import cv2
import numpy as np

from evaluate_euroc import read_camera_times, read_truth, read_calibration


def array(text, key):
    start = text.index("[", text.index(key + ":"))
    return np.fromstring(text[start + 1:text.index("]", start)].replace(",", " "), sep=" ")


def calibration(dataset):
    cameras = []
    for name in ("cam0", "cam1"):
        text = (dataset / name / "sensor.yaml").read_text()
        fx, fy, cx, cy = array(text, "intrinsics")
        cameras.append((np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]),
                        array(text, "distortion_coefficients")))
    relative = np.linalg.inv(read_calibration(dataset / "cam1/sensor.yaml")) @ read_calibration(dataset / "cam0/sensor.yaml")
    size = tuple(array((dataset / "cam0/sensor.yaml").read_text(), "resolution").astype(int))
    r, _, p, _, _, _, _ = cv2.stereoRectify(
        cameras[0][0], cameras[0][1], cameras[1][0], cameras[1][1], size,
        relative[:3, :3], relative[:3, 3], flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    return r, p[:3, :3]


def read_archive(path):
    observations, rotations, positions, timestamps = [], [], [], []
    with path.open("rb") as stream:
        version, count, points = struct.unpack("<QQQ", stream.read(24))
        if version != 0x53544552454F3032 or count > 1_000_000 or points > 10_000_000:
            raise ValueError("Expected a bounded version-2 stereo archive")
        stream.seek(points * 24, 1)
        dtype = np.dtype([("id", "<i4"), ("x", "<f4"), ("y", "<f4"),
                          ("ur", "<f4"), ("vr", "<f4"), ("weight", "<f4")])
        for _ in range(count):
            timestamp, _, _, _ = struct.unpack("<qiii", stream.read(20))
            pose = np.frombuffer(stream.read(96), dtype="<f8")
            rotation = pose[:9].reshape(3, 3)
            rotations.append(rotation.T)
            positions.append(-rotation.T @ pose[9:12])
            timestamps.append(timestamp)
            stream.seek(96, 1)
            length, = struct.unpack("<Q", stream.read(8))
            if length > 10000:
                raise ValueError("Invalid archived observation count")
            row = np.frombuffer(stream.read(length * 24), dtype=dtype)
            if len(row) != length:
                raise ValueError("Truncated stereo observations")
            observations.append(row)
    return np.array(timestamps, np.int64), np.array(rotations), np.array(positions), observations


def fundamental(rotation, translation, intrinsic):
    x, y, z = translation
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0.]])
    inverse = np.linalg.inv(intrinsic)
    return inverse.T @ skew @ rotation @ inverse


def sampson(f, a, b):
    forward, backward = a @ f.T, b @ f
    numerator = np.abs(np.sum(b * forward, axis=1))
    denominator = np.sqrt(np.sum(forward[:, :2] ** 2 + backward[:, :2] ** 2, axis=1))
    return numerator / np.maximum(1e-15, denominator)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    times, estimated_r, estimated_p, obs = read_archive(args.archive)
    if not np.array_equal(times, read_camera_times(args.dataset)):
        raise ValueError("Archive must cover all image timestamps")
    covered, truth_p, truth_r = read_truth(args.dataset, times)
    rectification, intrinsic = calibration(args.dataset)
    full_p, full_r = np.zeros_like(estimated_p), np.zeros_like(estimated_r)
    full_p[covered], full_r[covered] = truth_p, truth_r @ rectification.T
    output = {"diagnostic_only": True, "acceptance_metric_unchanged": True,
              "selection": "every 10th image; fixed 10/20/40-frame pairs; >=30 common points; GT baseline >=5cm",
              "limitations": "tracks were selected by estimator; errors can reflect tracking, calibration, timing or reference uncertainty; no accuracy floor is proven",
              "pairs": {}}
    for gap in (10, 20, 40):
        errors = {"estimated": [], "reference": [], "estimated_translation_reference_rotation": []}
        pairs = 0
        for i in range(0, len(times) - gap, 10):
            j = i + gap
            if not covered[i] or not covered[j] or np.linalg.norm(full_p[j] - full_p[i]) < .05:
                continue
            _, a, b = np.intersect1d(obs[i]["id"], obs[j]["id"], return_indices=True)
            if len(a) < 30:
                continue
            left = np.column_stack([obs[i]["x"][a], obs[i]["y"][a], np.ones(len(a))])
            right = np.column_stack([obs[j]["x"][b], obs[j]["y"][b], np.ones(len(b))])
            er = estimated_r[j].T @ estimated_r[i]
            et = estimated_r[j].T @ (estimated_p[i] - estimated_p[j])
            tr = full_r[j].T @ full_r[i]
            tt = full_r[j].T @ (full_p[i] - full_p[j])
            for label, r, t in (("estimated", er, et), ("reference", tr, tt),
                                ("estimated_translation_reference_rotation", tr, et)):
                errors[label].extend(sampson(fundamental(r, t, intrinsic), left, right).tolist())
            pairs += 1
        summaries = {}
        for label, values in errors.items():
            if values:
                v = np.array(values)
                summaries[label] = {"median_px": float(np.median(v)), "p95_px": float(np.percentile(v, 95)),
                                    "rmse_px": float(np.sqrt(np.mean(v * v))), "observations": len(v)}
        output["pairs"][str(gap)] = {"pair_count": pairs, "errors": summaries}
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n")
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
