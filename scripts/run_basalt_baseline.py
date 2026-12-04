#!/usr/bin/env python3
"""Isolated Basalt benchmark and fixed-convention body-to-cam0 export.

The unmodified external example reads reference positions for its post-run ATE.
That path does not initialize or constrain the estimator; acceptance is separate.
"""
import argparse
import csv
import hashlib
import json
import subprocess
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_euroc import matrix, read_calibration, rotation_from_matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("basalt_root", type=Path)
    parser.add_argument("dataset", type=Path, help="Original EuRoC mav0 directory")
    parser.add_argument("output", type=Path)
    parser.add_argument("--gyro-noise", type=float)
    parser.add_argument("--accel-noise", type=float)
    parser.add_argument("--keyframes", type=int)
    parser.add_argument("--iterations", type=int)
    parser.add_argument("--visual-sigma", type=float)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    output = args.output.resolve()
    config = json.loads((args.basalt_root / "data/euroc_config.json").read_text())
    calibration = json.loads((args.basalt_root / "data/euroc_eucm_calib.json").read_text())
    for option, key in ((args.gyro_noise, "gyro_noise_std"), (args.accel_noise, "accel_noise_std")):
        if option is not None:
            if not np.isfinite(option) or option <= 0:
                raise ValueError("Noise must be finite and positive")
            calibration["value0"][key] = [option] * 3
    for option, key in ((args.keyframes, "config.vio_max_kfs"),
                         (args.iterations, "config.vio_max_iterations"),
                         (args.visual_sigma, "config.vio_obs_std_dev")):
        if option is not None:
            if not np.isfinite(option) or option <= 0:
                raise ValueError("Optimization settings must be finite and positive")
            config["value0"][key] = option
    (output / "settings.json").write_text(json.dumps(config, indent=2) + "\n")
    (output / "calibration.json").write_text(json.dumps(calibration, indent=2) + "\n")
    command = [str(args.binary.resolve()), "--cam-calib", str(output / "calibration.json"),
               "--dataset-path", str(args.dataset.resolve().parent), "--dataset-type", "euroc",
               "--config-path", str(output / "settings.json"), "--show-gui", "0",
               "--num-threads", "2", "--use-double", "1", "--use-imu", "1",
               "--save-trajectory", "euroc", "--save-groundtruth", "0"]
    manifest = {"completed": False, "algorithm": "Basalt", "command": command,
                "binary_sha256": hashlib.sha256(args.binary.read_bytes()).hexdigest(),
                "reference_use": "external post-run ATE only; estimator initialized with zero biases; independent acceptance uses original cam0 calibration"}
    (output / "run.json").write_text(json.dumps(manifest, indent=2) + "\n")
    start = time.monotonic()
    with (output / "run.log").open("w") as log:
        result = subprocess.run(command, cwd=output, stdout=log, stderr=subprocess.STDOUT)
    manifest.update(returncode=result.returncode, elapsed_s=time.monotonic() - start)
    if result.returncode == 0:
        body = output / "body_trajectory.csv"
        (output / "trajectory.csv").replace(body)
        body_camera = read_calibration(args.dataset / "cam0/sensor.yaml")
        with body.open() as stream:
            rows = list(csv.reader(stream))[1:]
        with (output / "trajectory.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(["timestamp_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "valid", "status"])
            for row in rows:
                values = np.array(row[1:8], float)
                rotation = matrix(Rotation.from_quat(values[[4, 5, 6, 3]]))
                position = values[:3] + rotation @ body_camera[:3, 3]
                quaternion = rotation_from_matrix(rotation @ body_camera[:3, :3]).as_quat()
                writer.writerow([int(row[0]), *position, *quaternion, 1, "basalt"])
        manifest.update(completed=True, exported_frames=len(rows))
    (output / "run.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
