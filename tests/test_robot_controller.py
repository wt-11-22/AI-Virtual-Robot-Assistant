"""RobotController 纯数学与运动状态逻辑单元测试（不启动 PyBullet）。"""

import math
import sys
import unittest
from unittest import mock

from tests._stub import StubPyBullet


class RobotControllerLogicTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._patcher = mock.patch.dict(sys.modules, {"pybullet": StubPyBullet()})
        cls._patcher.start()
        from robot.robot_controller import RobotController
        cls.RobotController = RobotController

    @classmethod
    def tearDownClass(cls):
        cls._patcher.stop()

    def setUp(self):
        self.robot = self.RobotController()

    def test_smooth_step_bounds_and_midpoint(self):
        self.assertEqual(self.robot._smooth_step(-1.0), 0.0)
        self.assertEqual(self.robot._smooth_step(0.0), 0.0)
        self.assertEqual(self.robot._smooth_step(1.0), 1.0)
        self.assertEqual(self.robot._smooth_step(2.0), 1.0)
        self.assertAlmostEqual(self.robot._smooth_step(0.5), 0.5)
        # 单调递增
        values = [self.robot._smooth_step(i / 10.0) for i in range(11)]
        self.assertEqual(values, sorted(values))

    def test_leg_stride_factor_turn(self):
        self.assertEqual(self.robot._leg_stride_factor("FR", 0), 1.0)
        self.assertGreater(self.robot._leg_stride_factor("FR", 1), 1.0)
        self.assertLess(self.robot._leg_stride_factor("FL", 1), 1.0)
        self.assertGreater(self.robot._leg_stride_factor("FL", -1), 1.0)
        self.assertLess(self.robot._leg_stride_factor("FR", -1), 1.0)

    def test_stride_parameters_walk_turn_spin(self):
        stride, lift = self.robot._stride_parameters("FR", 1.0, 0, 0)
        self.assertAlmostEqual(stride, self.robot.STEP_LENGTH)
        self.assertAlmostEqual(lift, self.robot.STEP_HEIGHT)

        turn_stride, _ = self.robot._stride_parameters("FR", 1.0, 1, 0)
        self.assertAlmostEqual(
            turn_stride,
            self.robot.STEP_LENGTH * (1 + self.robot.TURN_GAIN) * 0.8,
        )

        spin_stride, spin_lift = self.robot._stride_parameters("FR", 1.0, 0, 1)
        self.assertAlmostEqual(spin_stride, self.robot.SPIN_STEP_LENGTH)
        self.assertAlmostEqual(spin_lift, self.robot.SPIN_STEP_HEIGHT)

    def test_step_direction_spin_is_unit_tangent(self):
        self.robot.forward_vector = [1.0, 0.0, 0.0]
        self.robot.lateral_vector = [0.0, 1.0, 0.0]
        self.robot.nominal_foot_positions = {
            "FR": [0.3, -0.2, 0.0],
            "FL": [0.3, 0.2, 0.0],
            "RR": [-0.3, -0.2, 0.0],
            "RL": [-0.3, 0.2, 0.0],
        }
        direction = self.robot._step_direction("FR", 1, 1)
        length = math.sqrt(sum(v * v for v in direction))
        self.assertAlmostEqual(length, 1.0)

        opposite = self.robot._step_direction("FR", -1, 1)
        self.assertAlmostEqual(
            sum(a * b for a, b in zip(direction, opposite)), -1.0
        )

    def test_set_motion_requires_start(self):
        with self.assertRaises(RuntimeError):
            self.robot.set_motion(walk=1)

    def test_set_motion_clamps_and_walk_overrides_spin(self):
        self.robot.started = True
        self.robot.set_motion(walk=5, turn=-3, spin=1)
        self.assertEqual(self.robot.walk_mode, 1)
        self.assertEqual(self.robot.turn_mode, -1)
        self.assertEqual(self.robot.spin_mode, 0)

        self.robot.set_motion(walk=0, turn=0, spin=-2)
        self.assertEqual(self.robot.spin_mode, -1)


if __name__ == "__main__":
    unittest.main()
