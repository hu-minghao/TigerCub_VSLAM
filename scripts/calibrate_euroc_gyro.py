#!/usr/bin/env python3
"""Prior-constrained visual/gyro calibration, with no ground-truth input.

This is a staged calibration experiment, not a claim of full joint visual IMU
calibration. Frozen visual rotations have uncertainty and calibration is only
exported if held-out inertial rotation residuals improve over bias-only fitting.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def matrix(rotation):
    return rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()


def from_matrix(value):
    return Rotation.from_matrix(value) if hasattr(Rotation, "from_matrix") else Rotation.from_dcm(value)


def transform(path):
    text = path.read_text()
    start = text.index("[", text.index("T_BS:"))
    return np.fromstring(text[start + 1:text.index("]", start)].replace(",", " "), sep=" ").reshape(4, 4)


def gyro_matrix(parameters):
    d = parameters[3:9]
    # Symmetric scale/nonorthogonality model avoids a free gyro-frame rotation
    # that would be indistinguishable from camera/IMU extrinsic rotation.
    return np.eye(3) + np.array([[d[0], d[3], d[4]], [d[3], d[1], d[5]], [d[4], d[5], d[2]]])


class CalibrationProblem:
    sigma = .001  # radians; frozen visual relative rotations are uncertain
    prior = np.array([.2] * 3 + [.01] * 6 + [.005] * 3 + [.003])

    def __init__(self, times, rotations, imu_times, gyro, body_camera):
        starts = np.arange(0, len(times) - 10, 10)
        ends = starts + 10
        supported = (times[starts] >= imu_times[0] + .02) & (times[ends] <= imu_times[-1] - .02)
        starts, ends = starts[supported], ends[supported]
        self.times = times[starts]
        self.duration = times[ends] - times[starts]
        self.visual = rotations[starts].inv() * rotations[ends]
        self.imu_times, self.gyro = imu_times, gyro
        self.body_camera = body_camera
        self.grid = self.times[:, None] + self.duration[:, None] * (np.arange(100)[None, :] + .5) / 100
        if self.grid.min() - .02 < imu_times[0] or self.grid.max() + .02 > imu_times[-1]:
            raise ValueError("IMU does not cover the bounded time-offset search")
        # Alternating ten-second blocks prevent adjacent overlapping windows
        # from being counted as independent validation evidence.
        self.training = (np.floor((self.times - self.times[0]) / 10).astype(int) % 3) != 2
        if min(self.training.sum(), (~self.training).sum()) < 20:
            raise ValueError("Insufficient independent calibration/validation blocks")

    def errors(self, parameters):
        query = self.grid + parameters[12]
        measured = np.stack([np.interp(query, self.imu_times, self.gyro[:, k]) for k in range(3)], axis=-1)
        omega = (measured - parameters[:3]) @ gyro_matrix(parameters).T
        increments = omega * (self.duration[:, None, None] / 100)
        integrated = Rotation.from_quat(np.tile([0., 0., 0., 1.], (len(self.times), 1)))
        for k in range(100):
            integrated = integrated * Rotation.from_rotvec(increments[:, k, :])
        extrinsic = Rotation.from_rotvec(parameters[9:12]) * from_matrix(self.body_camera)
        observed = extrinsic * self.visual * extrinsic.inv()
        return (integrated.inv() * observed).as_rotvec()

    def fit(self):
        def objective(value):
            p = np.zeros(13)
            p[:len(value)] = value
            residual = self.errors(p)[self.training].ravel() / self.sigma
            return np.r_[residual, value / self.prior[:len(value)]]
        bias = least_squares(objective, np.zeros(3),
                             bounds=(-.2, .2), loss="huber", max_nfev=40)
        initial = np.zeros(13)
        initial[:3] = bias.x
        bounds = np.array([.2] * 3 + [.03] * 6 + [.03] * 3 + [.02])
        candidate = least_squares(objective, initial,
                                  bounds=(-bounds, bounds), loss="huber", max_nfev=60,
                                  x_scale=self.prior)
        baseline_errors = np.linalg.norm(self.errors(initial), axis=1)
        candidate_errors = np.linalg.norm(self.errors(candidate.x), axis=1)
        validation = ~self.training
        rms = lambda values: float(np.sqrt(np.mean(values ** 2)))
        before, after = rms(baseline_errors[validation]), rms(candidate_errors[validation])
        # Exclude regularization rows when diagnosing data observability.
        singular = np.linalg.svd(candidate.jac[:-13] * self.prior, compute_uv=False)
        accepted = bool(candidate.success and after < .98 * before and
                        singular[-1] > .2 and singular[0] / singular[-1] < 1e5 and
                        np.max(np.abs(candidate.x) / bounds) < .95)
        report = {"accepted": accepted, "ground_truth_input": False,
                  "visual_rotations_frozen": True, "intervals": len(self.times),
                  "training_intervals": int(self.training.sum()), "validation_intervals": int(validation.sum()),
                  "bias_only": initial.tolist(), "candidate": candidate.x.tolist(),
                  "gyro_correction_matrix": gyro_matrix(candidate.x).tolist(),
                  "heldout_rmse_deg_before": float(np.rad2deg(before)),
                  "heldout_rmse_deg_after": float(np.rad2deg(after)),
                  "data_singular_values_at_prior_scale": singular.tolist(),
                  "success": bool(candidate.success), "message": candidate.message,
                  "acceptance": "converged, heldout improvement >2%, observable at prior scale, no parameter near bound"}
        return candidate.x, report


def export_dataset(dataset, output, parameters):
    output.mkdir(parents=True, exist_ok=False)
    original = transform(dataset / "cam0/sensor.yaml")
    calibrated = original.copy()
    calibrated[:3, :3] = matrix(Rotation.from_rotvec(parameters[9:12])) @ original[:3, :3]
    rig_transform = calibrated @ np.linalg.inv(original)
    for camera in ("cam0", "cam1"):
        (output / camera).mkdir()
        for name in ("data", "data.csv"):
            (output / camera / name).symlink_to((dataset / camera / name).resolve())
        source = dataset / camera / "sensor.yaml"
        updated = rig_transform @ transform(source)
        text = re.sub(r"(T_BS:.*?data:\s*)\[[^]]+\]",
                      lambda m: m[1] + "[" + ", ".join(format(x, ".16g") for x in updated.ravel()) + "]",
                      source.read_text(), count=1, flags=re.DOTALL)
        (output / camera / "sensor.yaml").write_text(text)
    (output / "imu0").mkdir()
    scale = gyro_matrix(parameters)
    with (dataset / "imu0/data.csv").open() as source:
        raw = [row for row in csv.reader(source) if row and not row[0].startswith("#")]
    stamps = np.array([int(row[0]) for row in raw], np.int64)
    values = np.array([[float(v) for v in row[1:7]] for row in raw])
    values[:, :3] = values[:, :3] @ scale.T
    shifted = stamps - round(parameters[12] * 1e9)
    boundary = []
    # Time calibration can expose a tiny unmeasured boundary. Make the linear
    # sensor extrapolation explicit; never extrapolate a trajectory or GT pose.
    if shifted[0] > stamps[0]:
        extra = (int(shifted[0]) - int(stamps[0]))
        first = values[0] - (values[1] - values[0]) * extra / (shifted[1] - shifted[0])
        shifted = np.r_[stamps[0], shifted]
        values = np.vstack([first, values])
        boundary.append(extra)
    if shifted[-1] < stamps[-1]:
        extra = (int(stamps[-1]) - int(shifted[-1]))
        last = values[-1] + (values[-1] - values[-2]) * extra / (shifted[-1] - shifted[-2])
        shifted = np.r_[shifted, stamps[-1]]
        values = np.vstack([values, last])
        boundary.append(extra)
    with (output / "imu0/data.csv").open("w") as target:
        writer = csv.writer(target)
        writer.writerow(["#timestamp [ns]", "w_RS_S_x [rad s^-1]", "w_RS_S_y [rad s^-1]", "w_RS_S_z [rad s^-1]",
                         "a_RS_S_x [m s^-2]", "a_RS_S_y [m s^-2]", "a_RS_S_z [m s^-2]"])
        writer.writerows([int(stamp), *row] for stamp, row in zip(shifted, values))
    # A scalar noise model cannot represent transformed cross-covariances.
    # Conservatively inflate the existing density/walk by the largest gain.
    gain = max(1., float(np.linalg.svd(scale, compute_uv=False)[0]))
    text = (dataset / "imu0/sensor.yaml").read_text()
    for key in ("gyroscope_noise_density", "gyroscope_random_walk"):
        text = re.sub(r"(^" + key + r":\s*)([0-9.eE+-]+)",
                      lambda m: m[1] + format(float(m[2]) * gain, ".16g"), text, flags=re.MULTILINE)
    (output / "imu0/sensor.yaml").write_text(text)
    return boundary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("visual_trajectory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with args.visual_trajectory.open() as stream:
        rows = list(csv.DictReader(stream))
    if any(row.get("valid", "1") != "1" for row in rows):
        raise ValueError("Calibration requires a complete valid visual trajectory")
    stamps = np.array([int(row["timestamp_ns"]) for row in rows], np.int64)
    with (args.dataset / "cam0/data.csv").open() as stream:
        expected = np.array([int(row[0]) for row in csv.reader(stream)
                             if row and not row[0].startswith("#")], np.int64)
    if not np.array_equal(stamps, expected) or np.any(np.diff(stamps) <= 0):
        raise ValueError("Visual calibration must cover every input image in order")
    manifest = args.visual_trajectory.parent / "run.json"
    if manifest.exists() and json.loads(manifest.read_text()).get("inertial_ba", False):
        raise ValueError("Use an image-only trajectory for gyro calibration")
    times = (stamps - stamps[0]) * 1e-9
    rotations = Rotation.from_quat([[float(row[k]) for k in ("qx", "qy", "qz", "qw")] for row in rows])
    with (args.dataset / "imu0/data.csv").open() as stream:
        imu = [row for row in csv.reader(stream) if row and not row[0].startswith("#")]
    imu_times = (np.array([int(row[0]) for row in imu], np.int64) - stamps[0]) * 1e-9
    gyro = np.array([[float(x) for x in row[1:4]] for row in imu])
    problem = CalibrationProblem(times, rotations, imu_times, gyro,
                                 transform(args.dataset / "cam0/sensor.yaml")[:3, :3])
    parameters, report = problem.fit()
    report["visual_trajectory"] = str(args.visual_trajectory.resolve())
    report["dataset"] = str(args.dataset.resolve())
    if report["accepted"]:
        report["boundary_sensor_linear_extrapolation_ns"] = export_dataset(args.dataset, args.output / "mav0", parameters)
    (args.output / "calibration.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
