"""Independent fixed-distance pairing, units, interpolation and coverage tests."""

from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import evaluate_euroc_distance as evaluator
import euroc_evaluation_test as fixtures


class DistanceTest(unittest.TestCase):
    def test_interpolated_endpoint_scale_and_rotation_units(self):
        x = np.array([0., .4, .9, 1.3, 1.8, 2.4])
        truth = np.column_stack((x, x * 0, x * 0))
        identity = np.repeat(np.eye(3)[None], len(x), axis=0)
        rotations = evaluator.matrix(Rotation.from_euler("z", x * .002, degrees=True))
        translation, rotation, starts, lower, upper, fraction, _ = evaluator.distance_errors(
            truth * 1.003, rotations, truth, identity)
        np.testing.assert_allclose(rotation, .002, atol=1e-12)
        # Translation includes the estimated start orientation, as SE(3) RPE requires.
        yaw = np.deg2rad(x[starts] * .002)
        expected = np.hypot(1.003 * np.cos(yaw) - 1, 1.003 * np.sin(yaw)) * 100
        np.testing.assert_allclose(translation, expected, atol=1e-10)
        self.assertEqual(len(starts), 4)
        self.assertAlmostEqual(fraction[0], .25)
        self.assertEqual((lower[0], upper[0]), (2, 3))

    def test_path_length_not_net_displacement_and_stationary_samples(self):
        x = np.array([0., 0., .6, 0., .6, 0., .6])
        truth = np.column_stack((x, x * 0, x * 0))
        identity = np.repeat(np.eye(3)[None], len(x), axis=0)
        t, r, starts, _, _, _, _ = evaluator.distance_errors(truth, identity, truth, identity)
        np.testing.assert_allclose(t, 0, atol=1e-12)
        np.testing.assert_allclose(r, 0, atol=1e-12)
        self.assertEqual(list(starts), [0, 1, 2, 3, 4])

    def test_rigid_transform_and_quaternion_branch(self):
        x = np.arange(15) * .19
        truth = np.column_stack((x, x * .3, np.sin(x) * .1))
        rotations = evaluator.matrix(Rotation.from_euler("z", 175 + x * 10, degrees=True))
        alignment = evaluator.matrix(Rotation.from_euler("xyz", [10, -20, 50], degrees=True))
        t, r, *_ = evaluator.distance_errors(truth @ alignment.T + [3, -8, 1], alignment @ rotations, truth, rotations)
        np.testing.assert_allclose(t, 0, atol=1e-12)
        np.testing.assert_allclose(r, 0, atol=1e-10)

    def test_no_complete_segment_cannot_pass(self):
        p = np.zeros((10, 3))
        r = np.repeat(np.eye(3)[None], 10, axis=0)
        with self.assertRaisesRegex(ValueError, "no complete"):
            evaluator.distance_errors(p, r, p, r)


class DistanceCoverageTest(unittest.TestCase):
    setUp = fixtures.EvaluationTest.setUp
    trajectory = fixtures.EvaluationTest.trajectory
    def test_distance_complete(self):
        result, segments = evaluator.evaluate(self.dataset, self.trajectory())
        self.assertTrue(result["passed"])
        self.assertGreater(len(segments), 1)

    def test_distance_missing_frame(self):
        result, segments = evaluator.evaluate(self.dataset, self.trajectory(indices=[i for i in range(65) if i != 32]))
        self.assertFalse(result["passed"])
        self.assertEqual(segments, [])

    def test_distance_invalid_frame(self):
        result, _ = evaluator.evaluate(self.dataset, self.trajectory(invalid=32))
        self.assertFalse(result["passed"])

    def test_distance_incomplete_run(self):
        (self.dataset / "run.json").write_text('{"completed":false}')
        result, _ = evaluator.evaluate(self.dataset, self.trajectory())
        self.assertFalse(result["passed"])


if __name__ == "__main__":
    unittest.main()
