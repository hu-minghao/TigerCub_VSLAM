#!/usr/bin/env python3
"""Apply a camera-only Kalibr chain without reading trajectory ground truth.

Keep raw stereo timestamps and default to the original cam0/body extrinsic.
An explicit option changes the estimator's IMU extrinsic, never the evaluator.
The resulting dataset must be tracked afresh: old rectified maps are invalid.
"""

import argparse
import hashlib
import json
from pathlib import Path
import zipfile

import numpy as np
import yaml


def prepare(dataset, archive, output, published_imu_extrinsic=False):
    if output.exists():
        raise ValueError("Output must be a new directory")
    member = "euroc/pinhole-equi/camchain-..cam_april.yaml"
    with zipfile.ZipFile(archive) as package:
        raw = package.read(member)
        imu_raw = package.read("euroc/pinhole-equi/camchain-imucam-..imu_april.yaml")
    chain = yaml.safe_load(raw)
    sensor = yaml.safe_load((dataset / "cam0/sensor.yaml").read_text())
    body = np.array(sensor["T_BS"]["data"]).reshape(4, 4)
    stereo = np.array(chain["cam1"]["T_cn_cnm1"], dtype=float)
    if published_imu_extrinsic:
        imu_chain = yaml.safe_load(imu_raw)
        if not np.allclose(stereo, imu_chain["cam1"]["T_cn_cnm1"], atol=1e-12):
            raise ValueError("Camera and camera/IMU stereo transforms disagree")
        body = np.linalg.inv(np.array(imu_chain["cam0"]["T_cam_imu"], dtype=float))
    for transform in (body, stereo):
        if (not np.isfinite(transform).all() or
                not np.allclose(transform[3], [0, 0, 0, 1]) or
                not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-8) or
                abs(np.linalg.det(transform[:3, :3]) - 1) > 1e-8):
            raise ValueError("Calibration is not a rigid transform")
    for index in range(2):
        camera = chain[f"cam{index}"]
        if camera["camera_model"] != "pinhole" or camera["distortion_model"] != "equidistant":
            raise ValueError("Expected published pinhole-equi camera chain")
        if len(camera["intrinsics"]) != 4 or len(camera["distortion_coeffs"]) != 4:
            raise ValueError("Invalid camera dimensions")
    output.mkdir(parents=True)
    for index in range(2):
        camera = chain[f"cam{index}"]
        directory = output / f"cam{index}"
        directory.mkdir()
        for name in ("data", "data.csv"):
            (directory / name).symlink_to((dataset / f"cam{index}" / name).resolve(strict=True))
        transform = body if index == 0 else body @ np.linalg.inv(stereo)
        lines = ["sensor_type: camera", "camera_model: pinhole", "distortion_model: equidistant",
                 "resolution: " + json.dumps(camera["resolution"]),
                 "intrinsics: " + json.dumps(camera["intrinsics"]),
                 "distortion_coefficients: " + json.dumps(camera["distortion_coeffs"]),
                 "T_BS:\n  cols: 4\n  rows: 4\n  data: " + json.dumps(transform.ravel().tolist())]
        (directory / "sensor.yaml").write_text("\n".join(lines) + "\n")
    (output / "imu0").symlink_to((dataset / "imu0").resolve(strict=True))
    (output / "source_camchain.yaml").write_bytes(raw)
    if published_imu_extrinsic:
        (output / "source_camchain_imucam.yaml").write_bytes(imu_raw)
    manifest = {
        "archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(), "member": member,
        "source_url": "https://cvg.cit.tum.de/_media/research/vslam/double-sphere/euroc.zip",
        "original_dataset": str(dataset.resolve()), "derived_dataset": str(output.resolve()),
        "left_body_extrinsic": ("inverse(published T_cam0_imu)" if published_imu_extrinsic
                                else "original fixed cam0 T_BS"),
        "right_body_extrinsic": "T_B_C0 * inverse(published T_C1_C0)",
        "export_frame": "physical cam0; evaluator always uses original fixed reference extrinsic",
        "groundtruth_input": False, "cached_map_reused": False,
    }
    (output / "calibration_provenance.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="Original mav0 directory")
    parser.add_argument("archive", type=Path, help="Author-published euroc.zip")
    parser.add_argument("output", type=Path, help="New mav0 directory, without reference data")
    parser.add_argument("--published-imu-extrinsic", action="store_true",
                        help="Use independent imu_april camera/IMU extrinsic in estimator only")
    args = parser.parse_args()
    print(json.dumps(prepare(args.dataset, args.archive, args.output,
                             args.published_imu_extrinsic), indent=2))


if __name__ == "__main__":
    main()
