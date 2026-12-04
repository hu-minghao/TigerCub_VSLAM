"""Synthetic noncommuting gyro/rig calibration and degeneracy rejection."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from calibrate_euroc_gyro import CalibrationProblem, gyro_matrix, matrix, from_matrix


def angular_rate(time):
    return np.column_stack([.5 * np.sin(.71 * time) + .2 * np.cos(.17 * time),
                            .45 * np.cos(.53 * time), .35 * np.sin(.37 * time)])


dt = .005
times = np.arange(0., 60.0001, dt)
midpoint = angular_rate(times[:-1] + dt / 2)
poses = [Rotation.from_quat([0., 0., 0., 1.])]
for w in midpoint:
    poses.append(poses[-1] * Rotation.from_rotvec(w * dt))
body = Rotation.from_quat([r.as_quat() for r in poses[::10]])
camera_times = times[::10]
known = np.array([-.003, .02, .08, -.002, .002, .001, -.0005, .0002, -.002,
                  .0015, -.001, .0007, .001])
nominal = matrix(Rotation.from_rotvec([.2, -.1, .4]))
rig = Rotation.from_rotvec(known[9:12]) * from_matrix(nominal)
camera = body * rig
imu_times = np.arange(-.1, 60.101, dt)
gyro = angular_rate(imu_times - known[12]) @ np.linalg.inv(gyro_matrix(known)).T + known[:3]
problem = CalibrationProblem(camera_times, camera, imu_times, gyro, nominal)
estimated, report = problem.fit()
assert report["accepted"], report
assert np.max(abs(estimated[:3] - known[:3])) < 1e-4, estimated
assert np.max(abs(estimated[3:9] - known[3:9])) < 1e-3, estimated
assert np.linalg.norm(estimated[9:12] - known[9:12]) < 1e-3, estimated
assert abs(estimated[12] - known[12]) < 5e-4, estimated

stationary = Rotation.from_quat(np.tile([0., 0., 0., 1.], (len(camera_times), 1)))
constant = np.tile([-.003, .02, .08], (len(imu_times), 1))
degenerate = CalibrationProblem(camera_times, stationary, imu_times, constant, nominal)
_, rejected = degenerate.fit()
assert not rejected["accepted"], "A stationary sequence cannot calibrate all gyro axes, rig rotation and latency"
print("Synthetic gyro calibration recovers the rig/time/scale model and rejects degenerate excitation")
