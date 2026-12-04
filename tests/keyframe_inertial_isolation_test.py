"""Real IMU solve and archive replay must not depend on reference availability."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

binary, dataset, output = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
stride = sys.argv[4] if len(sys.argv) > 4 else "1"
options = sys.argv[5:]
output.mkdir(parents=True, exist_ok=True)


def run(source, destination, extra):
    destination.mkdir(exist_ok=True)
    command = [str(binary), "--euroc-dir", str(source), "--output", str(destination),
               "--no-gui", "--max-frames", "96", "--global-iterations", "8", "--imu", "--imu-stride", stride, *options, *extra]
    with (destination / "test_run.log").open("w") as log:
        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
    manifest = json.loads((destination / "run.json").read_text())
    if not manifest["completed"] or not manifest["inertial_ba"] or manifest["frames"] != 96:
        raise AssertionError("Inertial solve did not complete every requested frame")
    with (destination / "trajectory.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != 96 or any(row["valid"] != "1" for row in rows):
        raise AssertionError("Inertial solve lost frame coverage")
    with (destination / "inertial_states.csv").open() as stream:
        states = list(csv.DictReader(stream))
    if len(states) != 96 or any(abs(np.linalg.norm([float(row[k]) for k in ["gx", "gy", "gz"]]) - 9.81) > 1e-8 for row in states):
        raise AssertionError("Gravity magnitude or dense inertial state coverage changed")
    return rows


reference_present = run(dataset, output / "reference_present", ["--save-map"])
with tempfile.TemporaryDirectory(prefix="keyframe_no_reference_") as temporary:
    no_reference = Path(temporary)
    for directory in ["cam0", "cam1", "imu0"]:
        (no_reference / directory).symlink_to(dataset / directory, target_is_directory=True)
    if (no_reference / "state_groundtruth_estimate0").exists():
        raise AssertionError("Isolation fixture unexpectedly contains a reference")
    absent = run(no_reference, output / "reference_absent",
                 ["--no-ba", "--refine-map", str(output / "reference_present/visual_map.bin")])
    if [r["timestamp_ns"] for r in reference_present] != [r["timestamp_ns"] for r in absent]:
        raise AssertionError("Archive replay changed image timestamps")
    def poses(rows):
        return np.array([[float(r[k]) for k in ["tx", "ty", "tz", "qx", "qy", "qz", "qw"]] for r in rows])
    error = float(np.max(np.abs(poses(reference_present) - poses(absent))))
    if error > 1e-8:
        raise AssertionError(f"Reference availability changed inertial estimates: {error}")
    (output / "comparison.json").write_text(json.dumps({"passed": True, "frames": 96,
        "reference_absent_in_replay": True, "max_pose_component_difference": error}, indent=2) + "\n")
    print(f"Raw IMU solve/replay independent of reference; max pose difference {error:.3g}")
