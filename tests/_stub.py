"""轻量 PyBullet 桩，供纯逻辑单元测试使用（无需安装 PyBullet / GUI）。"""

import sys
import types


class StubPyBullet(types.ModuleType):
    KEY_IS_DOWN = 1
    KEY_WAS_RELEASED = 2

    def __init__(self):
        super().__init__("pybullet")
        self.keyboard_events = {}

    def getKeyboardEvents(self):
        return self.keyboard_events

    def isConnected(self):
        return False


def install_stub():
    """把桩模块注入 sys.modules，返回该桩以便测试设置按键事件。"""
    stub = StubPyBullet()
    sys.modules["pybullet"] = stub
    return stub
