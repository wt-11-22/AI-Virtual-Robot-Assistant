# AI-Virtual-Robot-Assistant

**English | [简体中文](#简体中文)**

An open-source virtual quadruped robot project built with Python and PyBullet.

The goal of this project is to develop an intelligent virtual robot dog with locomotion control, visual perception, voice interaction, and AI-powered conversation capabilities.

The project is currently under active development. The current implementation includes quadruped robot simulation, keyboard-based movement control, virtual camera sensing, depth image capture, and YOLO-based object detection.

## Current Features

### 1. Quadruped Robot Simulation

- Physics simulation using PyBullet
- Laikago quadruped robot model
- Basic standing posture control
- Experimental quadruped gait control
- Keyboard-based movement control
- Forward, backward, and turning commands
- Stop and return to standing posture using the Space key

### 2. Camera and Visual Perception

- Virtual camera based on PyBullet
- RGB image capture
- Depth image capture
- YOLOv8n object detection using ONNX Runtime
- Object detection in the simulated environment

### 3. 3D Environment Assets

- Plant model for the simulation environment
- OBJ and GLB model assets
- Material and texture resources

**Note:** The gait controller computes foot targets from the body position and a low-pass filtered body orientation, which keeps height/attitude self-correcting without injecting gait-frequency jitter into the feet. Swing trajectories use a cosine vertical profile with zero touchdown velocity to eliminate landing impacts. Forward, backward, turning and spinning have been validated in 30-second simulation runs. Gait parameters (`GAIT_PERIOD`, `STEP_LENGTH`, `STEP_HEIGHT`, `BACKWARD_STRIDE_SCALE`, `TURN_GAIN`, `ORIENTATION_FILTER`, PD gains) can be tuned in `robot/robot_controller.py`.

## Requirements

- Operating System: Windows
- Python: 3.10+
- Note: pinned dependencies require NumPy 2.x (needed by opencv-python 5.1.0.95 on Python 3.9+).
- Physics Simulation: PyBullet
- Computer Vision: OpenCV
- Numerical Computing: NumPy
- Model Inference: ONNX Runtime

## Installation

### 1. Clone the Repository

```bash
git clone https://github.com/wt-11-22/AI-Virtual-Robot-Assistant.git
cd AI-Virtual-Robot-Assistant
```

### 2. Create a Python Virtual Environment

```bash
python -m venv .venv
```

Activate the environment in Windows PowerShell:

```powershell
.\.venv\Scripts\Activate.ps1
```

### 3. Install Dependencies

```bash
python -m pip install -r requirements.txt
```

### 4. Run Automated Tests

```bash
python -m unittest discover -s tests -v
```

The unit tests use lightweight stubs and require no PyBullet installation or GUI window.

## Usage

The project currently provides two runnable simulation programs. Both programs support robot movement control.

### 1. Basic Robot Simulation

Run:

```bash
python main.py
```

Features:

- Laikago quadruped robot simulation
- Keyboard-based locomotion control
- Forward, backward, and turning movements
- Stop and return to standing posture

### 2. Robot Simulation with Visual Perception

Run:

```bash
python simulation/camera.py
```

Features:

- Laikago quadruped robot simulation
- Keyboard-based locomotion control
- RGB camera image capture
- Depth image capture
- YOLOv8n object detection using ONNX Runtime

The camera version provides the same basic robot movement control, with additional visual perception capabilities.

### Keyboard Controls

| Key | Action |
|---|---|
| W | Move Forward |
| S | Move Backward |
| A | Turn Left |
| D | Turn Right |
| Q | Spin in Place (Left) |
| E | Spin in Place (Right) |
| Space | Stop and Return to Standing Posture |
| ESC | Exit Simulation |

## Robot Model and Resource Paths

The simulation uses the Laikago URDF model provided by PyBullet. Resource paths are resolved centrally by `config.py`, in this order:

1. `ROBOT_*` environment variables
2. Resources bundled with the project (`assets/`, `vision/models/`)
3. Legacy Windows paths (`C:\pybullet_data`, `C:\robot_assets`)
4. The `pybullet_data` package directory

| Environment variable | Resource | Default |
|---|---|---|
| `ROBOT_PYBULLET_DATA` | PyBullet data directory | `C:\pybullet_data` or `pybullet_data.getDataPath()` |
| `ROBOT_PLANE_URDF` | Ground model | `plane.urdf` in the data directory |
| `ROBOT_LAIKAGO_URDF` | Laikago model | `laikago/laikago_toes.urdf` in the data directory |
| `ROBOT_PLANT_MODEL` | Plant mesh | `assets/plant/plant_pybullet.obj` |
| `ROBOT_YOLO_MODEL` | YOLO ONNX model | `vision/models/yolov8n.onnx` |
| `ROBOT_ASSET_CACHE` | ASCII cache for PyBullet meshes | `C:\Users\Public\AI-Virtual-Robot-Assistant` |

**Note:** On Windows, PyBullet cannot load meshes from paths containing non-ASCII characters (for example a Chinese username in the path). `config.py` automatically copies the plant mesh and its textures to an ASCII-only cache directory before loading. Set `ROBOT_ASSET_CACHE` to change that directory.

Example (PowerShell):

```powershell
$env:ROBOT_LAIKAGO_URDF = "D:\robot\laikago_toes.urdf"
python main.py
```

Run `python -c "import config; print(config.describe())"` to see the resolved paths.

Set `ROBOT_GUI=0` to run PyBullet in DIRECT mode without a GUI window (useful for automated tests).

## Project Structure

```text
AI-Virtual-Robot-Assistant/
│
├── assets/
│   └── plant/                  # 3D plant model and textures
│       ├── material.mtl
│       ├── material_0.png
│       ├── material_1.png
│       ├── plant.glb
│       ├── plant.obj
│       └── plant_pybullet.obj
│
├── robot/
│   ├── robot_controller.py     # Locomotion / IK / standing
│   └── keyboard_controller.py  # Unified keyboard interface
│
├── simulation/
│   ├── camera.py               # Simulation + camera + YOLO
│   └── inspect_robot_links.py  # Print robot link and joint info
│
├── vision/
│   ├── models/
│   │   └── yolov8n.onnx
│   └── object_detection.py     # Shared YOLO helpers
│
├── config.py                   # Centralized resource paths
├── main.py
├── test_robot_controller.py    # Manual keyboard demo
├── tests/                      # Automated unit tests（自动化测试）
├── requirements.txt
├── README.md
└── .gitignore
```

The `.venv` directory is a local Python virtual environment and is excluded from Git.

## Development Roadmap

### Phase 1: Basic Simulation

- [x] PyBullet simulation environment
- [x] Laikago robot model loading
- [x] Basic standing posture control
- [x] Keyboard movement control
- [x] Improve locomotion stability (validated in simulation)
- [ ] Add more movement modes
- [ ] Improve robot state monitoring

### Phase 2: Visual Perception

- [x] Virtual camera integration
- [x] RGB image capture
- [x] Depth image capture
- [x] YOLOv8n ONNX object detection
- [ ] Improve object recognition
- [ ] Integrate visual perception with robot behavior

### Phase 3: Voice Interaction

- [ ] Speech recognition
- [ ] Voice command processing
- [ ] Voice-based robot control
- [ ] Voice feedback

### Phase 4: AI-Powered Interaction

- [ ] Integrate a large language model (LLM)
- [ ] Natural language conversation
- [ ] Natural language robot control
- [ ] Connect vision, voice, and locomotion systems

## Contributing

Contributions are welcome!

You can contribute by:

- Opening an Issue to report bugs or suggest improvements
- Submitting a Pull Request with code improvements
- Improving quadruped locomotion algorithms
- Developing new vision, voice, and AI features

Let's work together to make this virtual robot dog smarter and more capable!

## License

Released under the [MIT License](LICENSE).

## Project Information

- **Project:** AI-Virtual-Robot-Assistant
- **Version:** v0.1.0
- **Status:** Early Development
- **Language:** Python
- **Simulation:** PyBullet

---

# 简体中文

一个基于 Python 和 PyBullet 开发的开源虚拟四足机器狗项目。

本项目旨在开发一只具有运动控制、视觉感知、语音交互和 AI 对话能力的智能虚拟机器狗。

项目目前仍处于积极开发阶段。现阶段已经实现四足机器人仿真、键盘运动控制、虚拟摄像头、深度图像获取以及基于 YOLO 的目标检测。

## 当前功能

### 1. 四足机器人仿真

- 使用 PyBullet 进行物理仿真
- 加载 Laikago 四足机器人模型
- 基础站立姿态控制
- 实验性的四足步态控制
- 键盘运动控制
- 前进、后退和转向控制
- 使用空格键停止运动并恢复站立姿态

### 2. 摄像头与视觉感知

- 基于 PyBullet 的虚拟摄像头
- RGB 彩色图像获取
- 深度图像获取
- 使用 ONNX Runtime 运行 YOLOv8n 目标检测模型
- 在仿真环境中进行物体识别

### 3. 三维环境资源

- 用于仿真环境的植物模型
- OBJ 和 GLB 三维模型资源
- 模型材质与纹理文件

**注意：** 当前步态基于机身位置与低通滤波后的机身姿态计算脚掌目标：既保留机身对落脚点的高度自校正，又不把步态频率的抖动注入脚掌。摆动相垂直方向采用余弦轨迹，落地瞬间速度为零，消除落地冲击。前进、后退、转向和原地旋转均已通过 30 秒连续仿真验证。步态参数（`GAIT_PERIOD`、`STEP_LENGTH`、`STEP_HEIGHT`、`BACKWARD_STRIDE_SCALE`、`TURN_GAIN`、`ORIENTATION_FILTER` 及 PD 增益）可在 `robot/robot_controller.py` 中调整。

## 环境要求

- 操作系统：Windows
- Python：3.10+
- 说明：依赖锁定版本要求 NumPy 2.x（Python 3.9+ 下 opencv-python 5.1.0.95 需要 NumPy 2.x）。
- 物理仿真：PyBullet
- 计算机视觉：OpenCV
- 数值计算：NumPy
- 模型推理：ONNX Runtime

## 安装步骤

### 1. 克隆项目仓库

```bash
git clone https://github.com/wt-11-22/AI-Virtual-Robot-Assistant.git
cd AI-Virtual-Robot-Assistant
```

### 2. 创建 Python 虚拟环境

```bash
python -m venv .venv
```

在 Windows PowerShell 中激活虚拟环境：

```powershell
.\.venv\Scripts\Activate.ps1
```

### 3. 安装项目依赖

```bash
python -m pip install -r requirements.txt
```

### 4. 运行自动化测试

```bash
python -m unittest discover -s tests -v
```

测试使用轻量桩模块，无需安装 PyBullet 或打开图形界面。

## 运行项目

目前项目提供两个可以独立运行的仿真程序，两个程序都支持机器人运动控制。

### 1. 基础机器人仿真

运行：

```bash
python main.py
```

主要功能：

- Laikago 四足机器人仿真
- 键盘运动控制
- 前进、后退和转向
- 停止运动并恢复站立姿态

### 2. 带视觉感知功能的机器人仿真

运行：

```bash
python simulation/camera.py
```

主要功能：

- Laikago 四足机器人仿真
- 键盘运动控制
- RGB 摄像头图像获取
- 深度图像获取
- 使用 YOLOv8n 进行物体检测

该版本同样支持机器人行走控制，并额外集成了视觉感知功能。

### 键盘控制说明

| 按键 | 功能 |
|---|---|
| W | 向前移动 |
| S | 向后移动 |
| A | 向左转向 |
| D | 向右转向 |
| Q | 原地左旋 |
| E | 原地右旋 |
| Space | 停止运动并恢复站立姿态 |
| ESC | 退出仿真 |

## 机器人模型与资源路径

项目使用 PyBullet 提供的 Laikago URDF 机器人模型。所有资源路径由 `config.py` 统一解析，优先级如下：

1. `ROBOT_*` 环境变量
2. 项目自带资源目录（`assets/`、`vision/models/`）
3. 历史 Windows 路径（`C:\pybullet_data`、`C:\robot_assets`）
4. `pybullet_data` 包自带目录

| 环境变量 | 对应资源 | 默认值 |
|---|---|---|
| `ROBOT_PYBULLET_DATA` | PyBullet 数据目录 | `C:\pybullet_data` 或 `pybullet_data.getDataPath()` |
| `ROBOT_PLANE_URDF` | 地面模型 | 数据目录下的 `plane.urdf` |
| `ROBOT_LAIKAGO_URDF` | Laikago 模型 | 数据目录下的 `laikago/laikago_toes.urdf` |
| `ROBOT_PLANT_MODEL` | 盆栽模型 | `assets/plant/plant_pybullet.obj` |
| `ROBOT_YOLO_MODEL` | YOLO ONNX 模型 | `vision/models/yolov8n.onnx` |
| `ROBOT_ASSET_CACHE` | PyBullet 网格的英文路径缓存目录 | `C:\Users\Public\AI-Virtual-Robot-Assistant` |

**注意：** Windows 版 PyBullet 无法读取含中文等非 ASCII 字符路径下的网格文件（例如用户名含中文）。`config.py` 会自动把盆栽模型及其贴图复制到纯英文缓存目录后再加载，可通过 `ROBOT_ASSET_CACHE` 修改该目录。

示例（PowerShell）：

```powershell
$env:ROBOT_LAIKAGO_URDF = "D:\robot\laikago_toes.urdf"
python main.py
```

运行 `python -c "import config; print(config.describe())"` 可以查看当前解析到的路径。

设置 `ROBOT_GUI=0` 可使用 PyBullet 的 DIRECT 模式运行（无图形窗口），适合自动化测试。

## 项目目录结构

```text
AI-Virtual-Robot-Assistant/
│
├── assets/
│   └── plant/                  # 盆栽 3D 模型与贴图
│       ├── material.mtl
│       ├── material_0.png
│       ├── material_1.png
│       ├── plant.glb
│       ├── plant.obj
│       └── plant_pybullet.obj
│
├── robot/
│   ├── robot_controller.py     # 运动控制 / 逆运动学 / 站立
│   └── keyboard_controller.py  # 统一键盘接口
│
├── simulation/
│   ├── camera.py               # 仿真 + 摄像头 + YOLO
│   └── inspect_robot_links.py  # 打印关节与连杆信息
│
├── vision/
│   ├── models/
│   │   └── yolov8n.onnx
│   └── object_detection.py     # 可复用的 YOLO 检测模块
│
├── config.py                   # 资源路径统一配置
├── main.py
├── test_robot_controller.py    # 键盘控制测试脚本
├── requirements.txt
├── README.md
└── .gitignore
```

`.venv` 是本地 Python 虚拟环境目录，不会上传到 GitHub。

## 后续开发计划

### 第一阶段：基础仿真

- [x] PyBullet 仿真环境
- [x] Laikago 机器人模型加载
- [x] 基础站立姿态控制
- [x] 键盘运动控制
- [x] 提高机器人行走稳定性（已在仿真中验证）
- [ ] 增加更多运动模式
- [ ] 完善机器人状态监测

### 第二阶段：视觉感知

- [x] 集成虚拟摄像头
- [x] RGB 图像获取
- [x] 深度图像获取
- [x] YOLOv8n ONNX 目标检测
- [ ] 优化物体识别效果
- [ ] 将视觉感知与机器人行为控制结合

### 第三阶段：语音交互

- [ ] 集成语音识别
- [ ] 实现语音指令处理
- [ ] 通过语音控制机器人
- [ ] 实现语音反馈

### 第四阶段：AI 智能交互

- [ ] 集成大语言模型（LLM）
- [ ] 实现自然语言对话
- [ ] 实现自然语言机器人控制
- [ ] 打通视觉、语音和运动控制系统

## 参与贡献

欢迎开发者参与本项目！

你可以通过以下方式帮助项目发展：

- 提交 Issue，反馈问题或提出改进建议
- 提交 Pull Request，贡献代码
- 改进四足机器人运动控制算法
- 开发新的视觉、语音和 AI 功能

让我们一起让这只虚拟机器狗变得更加智能、更加有趣！

## 开源许可证

项目采用 [MIT 许可证](LICENSE)。

## 项目信息

- **项目名称：** AI-Virtual-Robot-Assistant
- **版本：** v0.1.0
- **项目状态：** 早期开发阶段
- **开发语言：** Python
- **仿真平台：** PyBullet
