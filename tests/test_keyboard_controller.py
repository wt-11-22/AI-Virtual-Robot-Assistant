"""KeyboardController 的按键映射单元测试（纯逻辑，不依赖 PyBullet 运行）。"""

import sys
import unittest
from unittest import mock

from tests._stub import StubPyBullet


class KeyboardControllerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._patcher = mock.patch.dict(sys.modules, {"pybullet": StubPyBullet()})
        cls._patcher.start()
        from robot.keyboard_controller import KeyboardController
        cls.Controller = KeyboardController

    @classmethod
    def tearDownClass(cls):
        cls._patcher.stop()

    def setUp(self):
        self.stub = sys.modules["pybullet"]
        self.stub.keyboard_events = {}
        self.controller = self.Controller()

    def _press(self, *keys):
        self.stub.keyboard_events = {
            ord(key) if isinstance(key, str) else key: self.stub.KEY_IS_DOWN
            for key in keys
        }
        return self.controller.get_command()

    def test_idle_command(self):
        cmd = self.controller.get_command()
        self.assertEqual(cmd, {
            "walk": 0, "turn": 0, "spin": 0,
            "stop": False, "exit": False,
        })

    def test_w_forward_and_s_backward(self):
        self.assertEqual(self._press("w")["walk"], 1)
        self.controller = self.Controller()
        self.assertEqual(self._press("s")["walk"], -1)

    def test_wins_over_s(self):
        self.assertEqual(self._press("w", "s")["walk"], 1)

    def test_a_left_and_d_right(self):
        self.assertEqual(self._press("a")["turn"], 1)
        self.controller = self.Controller()
        self.assertEqual(self._press("d")["turn"], -1)

    def test_q_e_spin_only_when_not_walking(self):
        self.assertEqual(self._press("q")["spin"], 1)
        self.controller = self.Controller()
        self.assertEqual(self._press("e")["spin"], -1)
        self.controller = self.Controller()
        self.assertEqual(self._press("w", "q")["spin"], 0)
        self.assertEqual(self._press("w", "q")["walk"], 1)

    def test_space_stops_motion(self):
        cmd = self._press("w", " ")
        self.assertTrue(cmd["stop"])
        self.assertFalse(cmd["exit"])
        self.assertEqual(cmd["walk"], 0)

    def test_esc_exits(self):
        for esc_code in (27, 65307):
            cmd = self._press(esc_code)
            self.assertTrue(cmd["exit"])
            self.assertTrue(cmd["stop"])

    def test_key_release_clears_state(self):
        self._press("w")
        self.stub.keyboard_events = {ord("w"): self.stub.KEY_WAS_RELEASED}
        cmd = self.controller.get_command()
        self.assertEqual(cmd["walk"], 0)
        self.assertEqual(self.controller.pressed_keys, set())


if __name__ == "__main__":
    unittest.main()
