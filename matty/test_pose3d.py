import math
import unittest
from datetime import timedelta
from unittest.mock import MagicMock

import numpy as np
from osgar.lib import quaternion as quat
from osgar.platforms.matty import RobotStatus

from matty.pose3d import Attitudes, MattyPose3D, PoseEstimator, angle_difference, planar_step


def config():
    return dict(wheel_order=[0, 1, 2, 3], front_axle=.16, rear_axle=.16, track=.315,
                housing_offset=[.21, 0, .16], front_from_fused=quat.identity(), rear_from_esp=quat.identity())


def rotation(angle):
    return np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])


def synthetic_distances(displacement, front_old, front, rear_old, rear):
    result = []
    for old, new, axle in [(front_old, front, .16), (rear_old, rear, -.16)]:
        mid = old + angle_difference(new, old) / 2
        forward = np.array([math.cos(mid), math.sin(mid)])
        for side in [.315 / 2, -.315 / 2]:
            lever = (rotation(new) - rotation(old)) @ [axle, side]
            result.append(float(forward @ (displacement + lever)))
    return result


class GeometryTest(unittest.TestCase):
    def test_forward_reverse_and_zero_heading(self):
        for distance in [.1, -.1, 0]:
            step, rms = planar_step([distance] * 4, 0, 0, 0, 0, .16, .16, .315)
            np.testing.assert_allclose(step, [distance, 0], atol=1e-12)
            self.assertLess(rms, 1e-12)

    def test_zero_propulsion_articulation_moves_joint_and_housing(self):
        # A symmetric articulation has zero mean rolling travel but a lateral
        # joint displacement to satisfy both axle nonholonomic constraints.
        front, rear = math.radians(15), -math.radians(15)
        lateral = -.32 * math.sin(front / 2) / math.cos(front / 2)
        expected = np.array([0, lateral])
        distances = synthetic_distances(expected, 0, front, 0, rear)
        self.assertAlmostEqual(sum(distances), 0)
        step, rms = planar_step(distances, 0, front, 0, rear, .16, .16, .315)
        np.testing.assert_allclose(step, expected, atol=1e-12)
        self.assertLess(rms, 1e-12)
        housing = step + rotation(front) @ [.21, 0]
        self.assertGreater(abs(housing[1]), .005)
        self.assertLess(abs(housing[1]), abs(.21 * math.sin(front)))

    def test_small_constant_joint_turn_and_wrap(self):
        # Constant-articulation circle: select the joint chord implied by both
        # axle constraints and independently generate wheel travel from it.
        for initial in [0, math.radians(179)]:
            f0, r0 = initial + .15, initial - .15
            f1, r1 = f0 + .04, r0 + .04
            matrix, values = [], []
            for old, new, axle in [(f0, f1, .16), (r0, r1, -.16)]:
                mid = old + .02
                lateral = np.array([-math.sin(mid), math.cos(mid)])
                matrix.append(lateral)
                values.append(-lateral @ ((rotation(new) - rotation(old)) @ [axle, 0]))
            expected = np.linalg.solve(matrix, values)
            distances = synthetic_distances(expected, f0, f1, r0, r1)
            step, rms = planar_step(distances, f0, (f1 + math.pi) % (2 * math.pi) - math.pi,
                                     r0, r1, .16, .16, .315)
            np.testing.assert_allclose(step, expected, atol=1e-12)
            self.assertLess(rms, 1e-12)

    def test_wheel_disagreement_is_reported_not_called_slip(self):
        _, rms = planar_step([.1, .1, .1, .2], 0, 0, 0, 0, .16, .16, .315)
        self.assertGreater(rms, .02)


class EstimatorTest(unittest.TestCase):
    def test_current_read_failure_preserves_travel_and_status(self):
        model = PoseEstimator(config())
        q = quat.identity()
        flags = RobotStatus.RUNNING.value | RobotStatus.ERROR_POWER.value
        model.update(1, [128, 140, 0, [0] * 4], q, q)
        for t, status, distance in [(1.1, flags, 14), (1.1004, 128, 28)]:
            out = model.update(t, [status, 140, 0, [distance] * 4], q, q)
            quality = out['pose_quality']
            self.assertEqual(quality['status_bits'], status)
            self.assertTrue(quality['integrated'])
            self.assertTrue(quality['translation_continuous'])
            self.assertAlmostEqual(out['pose3d'][0][0], distance / 1000)
        self.assertTrue(quality['batched_odometry'])

    def test_current_read_failure_does_not_mask_encoder_fault(self):
        model = PoseEstimator(config())
        q = quat.identity()
        flags = RobotStatus.RUNNING.value | RobotStatus.ERROR_POWER.value | RobotStatus.ERROR_ENCODER.value
        model.update(1, [128, 100, 0, [0] * 4], q, q)
        for t, status, distance, reason in [(1.1, flags, 10, 'encoder_error'),
                                            (1.2, 128, 20, 'after_encoder_error')]:
            out = model.update(t, [status, 100, 0, [distance] * 4], q, q)
            self.assertEqual(out['pose_quality']['reasons'], [reason])
            self.assertFalse(out['pose_quality']['integrated'])
            self.assertEqual(out['pose3d'][0][0], 0)

    def test_batched_odometry(self):
        q = quat.identity()
        for speed, delta in [(140, [14] * 4), (121, [13, 12, 9, 14]), (-142, [-15, -13, -13, -14])]:
            with self.subTest(speed=speed):
                model = PoseEstimator(config())
                model.update(1, [128, speed, 0, [0] * 4], q, q)
                counters = [d % 65536 for d in delta]
                result = model.update(1.0004, [128, speed, 0, counters], q, q)
                self.assertTrue(result['pose_quality']['batched_odometry'])
                self.assertTrue(result['pose_quality']['translation_continuous'])
                self.assertAlmostEqual(result['pose3d'][0][0], np.mean(delta) / 1000)
                final = model.update(1.1, [128, 0, 0, counters], q, q)
                self.assertEqual(final['pose3d'], result['pose3d'])

    def test_batched_odometry_rejects_faults_and_inconsistent_travel(self):
        q = quat.identity()
        for dt, flags, speed, counters in [
                (0, 128, 140, [14] * 4), (.0004, 0x90, 140, [14] * 4),
                (.0004, 128, 140, [14, 14, 14, 0]), (.0004, 128, -140, [14] * 4),
                (.0004, 128, 2000, [200] * 4)]:
            with self.subTest(dt=dt, flags=flags, speed=speed):
                model = PoseEstimator(config())
                model.update(1, [128, speed, 0, [0] * 4], q, q)
                result = model.update(1 + dt, [flags, speed, 0, counters], q, q)
                self.assertFalse(result['pose_quality']['integrated'])
                self.assertFalse(result['pose_quality']['translation_continuous'])

    def test_encoder_wrap_fault_rebase_and_continuity(self):
        model = PoseEstimator(config())
        q = quat.identity()
        model.update(1, [128, 0, 0, [65530] * 4], q, q)
        first = model.update(1.1, [128, 100, 0, [4] * 4], q, q)
        np.testing.assert_allclose(first['pose3d'][0], [.01, 0, 0])
        model.update(1.2, [0x90, 999, 0, [4000] * 4], q, q)
        recovery = model.update(1.3, [128, 100, 0, [4010] * 4], q, q)
        self.assertIn('after_encoder_error', recovery['pose_quality']['reasons'])
        final = model.update(1.4, [128, 100, 0, [4020] * 4], q, q)
        np.testing.assert_allclose(final['pose3d'][0], [.02, 0, 0])
        self.assertFalse(final['pose_quality']['translation_continuous'])

    def test_separate_front_rear_roll_and_housing_lever_arm(self):
        model = PoseEstimator(config())
        front = quat.euler_to_quaternion(0, 0, .3)
        rear = quat.euler_to_quaternion(0, 0, -.2)
        output = model.update(1, [128, 0, 0, [0] * 4], front, rear)
        self.assertAlmostEqual(quat.euler_zyx(output['pose3d'][1])[2], .3)
        self.assertAlmostEqual(quat.euler_zyx(output['rear_pose3d'][1])[2], -.2)
        np.testing.assert_allclose(output['housing_pose3d'][0], [.21, -.16 * math.sin(.3), .16 * math.cos(.3)])
        self.assertFalse(output['pose_quality']['z_observed'])

    def test_rear_yaw_drift_is_measured_but_does_not_move_joint(self):
        model = PoseEstimator(config())
        q = quat.identity()
        bundle = [128, 0, 0, [0] * 4]
        model.update(1, bundle, q, q)
        rear = quat.euler_to_quaternion(.3, .15, -.2)
        out = model.update(1.1, bundle, q, rear)
        np.testing.assert_allclose(quat.euler_zyx(out['rear_pose3d'][1]), [0, .15, -.2], atol=1e-12)
        np.testing.assert_allclose(out['pose3d'][0], [0, 0, 0], atol=1e-12)
        self.assertAlmostEqual(out['pose_quality']['projected_joint_yaw_residual_deg'], math.degrees(-.3))

    def test_joint_constraint_across_yaw_wrap(self):
        model = PoseEstimator(config())
        q = quat.identity()
        model.update(1, [128, 0, 0, [0] * 4], q, q)
        front = quat.euler_to_quaternion(math.radians(175), 0, 0)
        rear = quat.euler_to_quaternion(math.radians(-160), 0, 0)
        out = model.update(1.1, [128, 0, -2000, [0] * 4], front, rear)
        self.assertAlmostEqual(math.degrees(quat.heading(out['rear_pose3d'][1])), -165)
        self.assertAlmostEqual(out['pose_quality']['projected_joint_yaw_residual_deg'], -5)

    def test_initial_alignment_is_fixed_and_joint_not_added_twice(self):
        model = PoseEstimator(config())
        f = quat.euler_to_quaternion(1, 0, 0)
        r = quat.euler_to_quaternion(-2, 0, 0)
        out = model.update(1, [128, 0, 3000, [0] * 4], f, r)
        self.assertAlmostEqual(quat.heading(out['pose3d'][1]), math.radians(15))
        out = model.update(1.1, [128, 0, 3000, [0] * 4], f, r)
        self.assertAlmostEqual(quat.heading(out['pose3d'][1]), math.radians(15))


class SchedulingTest(unittest.TestCase):
    def test_shortest_quaternion_path_gap_and_clock_reset(self):
        buffer = Attitudes(.3)
        a = quat.euler_to_quaternion(math.radians(179), 0, 0)
        b = [-v for v in quat.euler_to_quaternion(math.radians(-179), 0, 0)]
        buffer.add(1, a)
        buffer.add(1.2, b)
        self.assertAlmostEqual(abs(quat.heading(buffer.at(1.1))), math.pi)
        self.assertIsNone(buffer.at(.9))
        self.assertIsNone(buffer.at(1.3))
        with self.assertRaises(ValueError):
            buffer.add(1.1, a)
        buffer.add(2, a)
        self.assertIsNone(buffer.at(1.5))

    def test_delayed_batch_processes_odometry_at_its_own_time(self):
        bus = MagicMock()
        node = MattyPose3D(config(), bus)
        node.time = timedelta(seconds=1)
        node.on_rotation([0, 0, 0])
        node.on_odometry(dict(status=128, speed=0, joint_angle=[1200], wheel_distances=[0] * 4))
        bus.publish_bundle.assert_not_called()
        node.time = timedelta(seconds=1.1)
        node.on_orientation_list([[.95, 0, 0, 0, 0, 1], [1.05, 0, 0, 0, 0, 1]])
        bus.publish_bundle.assert_called_once()
        name, result = bus.publish_bundle.call_args.args
        self.assertEqual(name, 'pose')
        self.assertEqual(result['data_time_us'], 1000000)
        quality = result['pose_quality']
        self.assertEqual(quality['joint_angle_cdeg'], 1200)
        self.assertEqual(quality['data_time_s'], 1)
        self.assertEqual(quality['publish_time_s'], 1.1)
        self.assertFalse(quality['usable_for_driving'])
        self.assertEqual(set(result),
                         {'pose3d', 'rear_pose3d', 'housing_pose3d', 'pose_quality', 'data_time_us'})

    def test_recording_seconds_are_independent_of_batch_delay(self):
        node = MattyPose3D(config(), MagicMock())
        node.time = timedelta(seconds=10)
        node.on_orientation_list([[2, 0, 0, 0, 0, 1], [2.01, 0, 0, 0, 0, 1]])
        np.testing.assert_allclose([t for t, _ in node.attitudes.samples], [2, 2.01])


if __name__ == '__main__':
    unittest.main()
