#!/usr/bin/env python3
"""Run the isolated ORB-SLAM3 process; never load trajectory ground truth."""

import argparse
import csv
import hashlib
import json
import re
import subprocess
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def rotation_matrix(rotation):
    return rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()


def read_matrix(text, key):
    match = re.search(r"^" + re.escape(key) + r":.*?data:\s*\[([^]]+)\]", text,
                      re.MULTILINE | re.DOTALL)
    if not match:
        raise ValueError("Missing calibration matrix " + key)
    values = np.fromstring(match.group(1).replace(",", " "), sep=" ")
    return values.reshape((4, 4) if key == "Tbc" else (3, 3))


def convert_final(raw, times, rotation, physical_body, inertial, output):
    """Restore integer input times only; never synthesize a missing pose."""
    rows, used = [], set()
    for line in raw.read_text().splitlines():
        words = line.split()
        if not words:
            continue
        stamp = int(round(float(words[0])))
        index = int(np.searchsorted(times, stamp))
        candidates = [k for k in (index - 1, index) if 0 <= k < len(times)]
        index = min(candidates, key=lambda k: abs(int(times[k]) - stamp))
        if abs(int(times[index]) - stamp) > 2000 or index in used:
            raise ValueError("Unmatched or duplicate ORB export timestamp")
        used.add(index)
        pose = np.eye(4)
        pose[:3, :3] = rotation_matrix(Rotation.from_quat(np.array(words[4:8], float)))
        pose[:3, 3] = np.array(words[1:4], float)
        transform = physical_body if inertial else np.block(
            [[rotation, np.zeros((3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]])
        pose = pose @ transform
        r = Rotation.from_dcm(pose[:3, :3]) if not hasattr(Rotation, "from_matrix") else Rotation.from_matrix(pose[:3, :3])
        rows.append([int(times[index]), *pose[:3, 3], *r.as_quat(), 1, "orb_final"])
    rows.sort(key=lambda row: row[0])
    with output.open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "valid", "status"])
        writer.writerows(rows)
    return len(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("orb_root", type=Path)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--inertial", action="store_true")
    parser.add_argument("--original-extrinsic", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    source = args.orb_root / "Examples/Stereo-Inertial/EuRoC.yaml"
    text = source.read_text()
    rotation = read_matrix(text, "LEFT.R")
    physical_body = read_matrix(text, "Tbc")
    if args.inertial and not args.original_extrinsic:
        rectified = np.eye(4)
        rectified[:3, :3] = rotation.T
        calibrated = physical_body @ rectified
        data = ", ".join(format(x, ".15g") for x in calibrated.ravel())
        text = re.sub(r"(^Tbc:.*?data:\s*)\[[^]]+\]", lambda m: m[1] + "[" + data + "]",
                      text, count=1, flags=re.MULTILINE | re.DOTALL)
    settings = args.output.resolve() / "settings.yaml"
    settings.write_text(text)
    with (args.dataset / "cam0/data.csv").open() as stream:
        times = np.array([int(row[0]) for row in csv.reader(stream)
                          if row and not row[0].startswith("#")], dtype=np.int64)
    command = [str(args.binary.resolve()), str((args.orb_root / "Vocabulary/ORBvoc.txt").resolve()),
               str(settings), str(args.dataset.resolve()), str(args.output.resolve()),
               "inertial" if args.inertial else "stereo"]
    manifest = {"completed": False, "algorithm": "ORB-SLAM3", "command": command,
                "expected_frames": len(times), "ground_truth_input": False,
                "rectified_imu_extrinsic": args.inertial and not args.original_extrinsic,
                "shutdown": "unmodified external System::Shutdown; no claim of converged final GBA",
                "settings_sha256": hashlib.sha256(text.encode()).hexdigest()}
    path = args.output / "run.json"
    path.write_text(json.dumps(manifest, indent=2) + "\n")
    start = time.monotonic()
    with (args.output / "run.log").open("w") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    manifest.update(returncode=result.returncode, elapsed_s=time.monotonic() - start)
    if result.returncode == 0:
        manifest["exported_frames"] = convert_final(args.output / "orb_final.txt", times, rotation,
                                                     physical_body, args.inertial, args.output / "trajectory.csv")
        manifest["completed"] = True
    path.write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
