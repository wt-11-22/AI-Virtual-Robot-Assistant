
import sys
from pathlib import Path

import pybullet as p
import time

# 直接运行本脚本时也能导入项目根目录的 config
PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (
    LAIKAGO_URDF,
    PLANE_URDF,
    PYBULLET_DATA_DIR,
    USE_GUI,
    require_file,
)

# ==========================================
# 1. 创建 PyBullet 仿真环境
# ==========================================

physics_client = p.connect(
    p.GUI if USE_GUI else p.DIRECT
)

require_file(PLANE_URDF, "地面模型 plane.urdf")
require_file(LAIKAGO_URDF, "Laikago 模型 laikago_toes.urdf")
p.setAdditionalSearchPath(str(PYBULLET_DATA_DIR))

p.setGravity(0, 0, -9.8)
p.setTimeStep(1.0 / 240.0)
p.setRealTimeSimulation(0)

# 加载地面
plane = p.loadURDF(str(PLANE_URDF))

# ==========================================
# 2. 加载与 main.py 相同的 Laikago 模型
# ==========================================

robot = p.loadURDF(
    str(LAIKAGO_URDF),
    basePosition=[0, 0, 0.50],
    baseOrientation=p.getQuaternionFromEuler(
        [1.5707963, 0, 0]
    ),
    useFixedBase=False
)

print("\n========== Laikago 模型结构 ==========")

# ==========================================
# 3. 查看机身信息
# ==========================================

base_name = p.getBodyInfo(robot)[0].decode("utf-8")

print("\n机身 Base Link:")
print(base_name)

# ==========================================
# 4. 查看所有关节和连杆
# ==========================================

print("\n========== 关节与连杆列表 ==========")

for i in range(p.getNumJoints(robot)):

    joint_info = p.getJointInfo(robot, i)

    joint_name = joint_info[1].decode("utf-8")
    link_name = joint_info[12].decode("utf-8")

    print(
        f"关节编号: {i:2d} | "
        f"关节名称: {joint_name:20s} | "
        f"连杆名称: {link_name}"
    )

print("\n========== 检查完成 ==========")
print("请查看上面的机身、关节和连杆名称。")

# 保持仿真窗口打开
while p.isConnected():
    p.stepSimulation()
    time.sleep(1.0 / 240.0)
