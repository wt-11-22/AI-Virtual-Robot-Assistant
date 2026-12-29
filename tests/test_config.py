"""config.py 资源路径与运行模式解析单元测试。"""

import importlib
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import config


class ConfigTests(unittest.TestCase):
    def test_pick_file_prefers_first_existing(self):
        with tempfile.TemporaryDirectory() as tmp:
            second = Path(tmp) / "second.txt"
            second.write_text("ok", encoding="utf-8")
            first = Path(tmp) / "missing.txt"
            self.assertEqual(config.pick_file([first, second]), second)

    def test_pick_file_falls_back_to_first_candidate(self):
        with tempfile.TemporaryDirectory() as tmp:
            first = Path(tmp) / "a.txt"
            second = Path(tmp) / "b.txt"
            self.assertEqual(config.pick_file([first, second]), first)

    def test_require_file_raises_for_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "nope.txt"
            with self.assertRaises(FileNotFoundError):
                config.require_file(missing, "测试资源")

    def test_require_file_accepts_existing(self):
        with tempfile.TemporaryDirectory() as tmp:
            existing = Path(tmp) / "ok.txt"
            existing.write_text("x", encoding="utf-8")
            config.require_file(existing, "测试资源")

    def test_use_gui_parsing(self):
        original = os.environ.get("ROBOT_GUI")
        try:
            for value, expected in [
                ("0", False), ("false", False), ("NO", False),
                ("1", True), ("true", True), ("", True),
            ]:
                with mock.patch.dict(os.environ, {"ROBOT_GUI": value}):
                    importlib.reload(config)
                    self.assertEqual(config.USE_GUI, expected, value)
        finally:
            if original is None:
                os.environ.pop("ROBOT_GUI", None)
            else:
                os.environ["ROBOT_GUI"] = original
            importlib.reload(config)

    def test_configure_stdio_reconfigures_non_utf8_stream(self):
        stream = mock.Mock()
        stream.encoding = "cp1252"
        with mock.patch.object(config.sys, "stdout", stream):
            config._configure_stdio()
        stream.reconfigure.assert_called_once_with(
            encoding="utf-8", errors="replace"
        )

    def test_describe_lists_key_paths(self):
        text = config.describe()
        for keyword in ("项目根目录", "地面模型", "Laikago 模型", "YOLO 模型", "显示模式"):
            self.assertIn(keyword, text)


if __name__ == "__main__":
    unittest.main()
