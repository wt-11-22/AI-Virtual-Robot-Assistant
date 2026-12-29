"""项目路径与运行模式配置。

外部资源按以下优先级解析：
1. 环境变量（ROBOT_ 前缀，详见 README）
2. 项目自带资源目录
3. 历史 Windows 绝对路径（兼容旧开发环境）
4. pybullet_data 包自带目录

这样同一份代码无需修改源码即可在不同机器上运行。
"""

from pathlib import Path
import os
import shutil
import sys


def _configure_stdio():
    """确保中文提示在英文 Windows 的 cp1252 控制台也能输出而不崩溃。"""
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is None:
            continue
        try:
            if (stream.encoding or "").lower().replace("-", "") != "utf8":
                reconfigure(encoding="utf-8", errors="replace")
        except (OSError, ValueError):
            pass


_configure_stdio()

PROJECT_ROOT = Path(__file__).resolve().parent


def _expand(value):
    return Path(value).expanduser()


def _candidates(env_name, *defaults):
    """按优先级生成候选路径。"""
    paths = []

    value = os.environ.get(env_name)
    if value:
        env_path = _expand(value)
        if not env_path.exists():
            print(
                "[config] 警告：环境变量 {} 指向的路径不存在: {}".format(
                    env_name, env_path
                )
            )
        paths.append(env_path)

    paths.extend(_expand(path) for path in defaults)
    return paths


def _pybullet_data_dir():
    value = os.environ.get("ROBOT_PYBULLET_DATA")
    if value and _expand(value).is_dir():
        return _expand(value)

    legacy = Path(r"C:\pybullet_data")
    if legacy.is_dir():
        return legacy

    try:
        import pybullet_data

        return Path(pybullet_data.getDataPath())
    except Exception:
        return legacy


def pick_file(paths):
    """返回第一个存在的文件；都不存在时返回第一个候选，便于报错定位。"""
    for path in paths:
        if path.is_file():
            return path

    return paths[0]


PYBULLET_DATA_DIR = _pybullet_data_dir()

PLANE_URDF = pick_file(
    _candidates(
        "ROBOT_PLANE_URDF",
        PYBULLET_DATA_DIR / "plane.urdf",
        Path(r"C:\pybullet_data\plane.urdf"),
    )
)

LAIKAGO_URDF = pick_file(
    _candidates(
        "ROBOT_LAIKAGO_URDF",
        PYBULLET_DATA_DIR / "laikago" / "laikago_toes.urdf",
        Path(r"C:\pybullet_data\laikago\laikago_toes.urdf"),
    )
)

PLANT_MODEL = pick_file(
    _candidates(
        "ROBOT_PLANT_MODEL",
        PROJECT_ROOT / "assets" / "plant" / "plant_pybullet.obj",
        Path(r"C:\robot_assets\plant\plant_pybullet.obj"),
    )
)

YOLO_MODEL = pick_file(
    _candidates(
        "ROBOT_YOLO_MODEL",
        PROJECT_ROOT / "vision" / "models" / "yolov8n.onnx",
    )
)

# ROBOT_GUI=0 / false / no 可关闭图形界面，用于无显示器环境下的测试
USE_GUI = os.environ.get("ROBOT_GUI", "1").strip().lower() not in (
    "0",
    "false",
    "no",
)


def require_file(path, description):
    """在加载资源前给出清晰的错误提示。"""
    if not path.is_file():
        raise FileNotFoundError(
            "找不到{}: {}\n"
            "请检查文件是否存在，或通过对应的 ROBOT_ 环境变量指定路径。".format(
                description, path
            )
        )


def _ascii_cache_dir():
    """寻找一个可写的纯英文目录，作为 PyBullet 模型的缓存位置。"""
    candidates = []

    configured = os.environ.get("ROBOT_ASSET_CACHE")
    if configured:
        candidates.append(Path(configured).expanduser())

    public_dir = Path(r"C:\Users\Public")
    if public_dir.is_dir():
        candidates.append(public_dir / "AI-Virtual-Robot-Assistant")

    for candidate in candidates:
        if not str(candidate).isascii():
            continue

        try:
            candidate.mkdir(parents=True, exist_ok=True)
            return candidate
        except OSError:
            continue

    raise RuntimeError(
        "PyBullet 在 Windows 下无法读取含中文的路径，"
        "请设置 ROBOT_ASSET_CACHE 指向一个纯英文的可写目录。"
    )


def pybullet_asset_path(path):
    """返回 PyBullet 可读取的模型路径。

    PyBullet 的 Windows 版本使用 ANSI 接口读取网格文件，含中文的路径会被
    错误解码，导致模型虽然返回了 shape id 但实际未加载。此处在必要时把
    模型及其材质、贴图复制到纯英文缓存目录。
    """
    path = Path(path)

    if os.name != "nt" or str(path).isascii():
        return path

    cache_dir = _ascii_cache_dir() / path.parent.name
    cache_dir.mkdir(parents=True, exist_ok=True)

    for source in path.parent.iterdir():
        if source.suffix.lower() not in (".obj", ".mtl", ".png"):
            continue

        target = cache_dir / source.name
        if (
            not target.is_file()
            or target.stat().st_size != source.stat().st_size
        ):
            shutil.copy2(source, target)

    cached_model = cache_dir / path.name
    print("模型已复制到英文缓存目录:", cached_model)
    return cached_model


def describe():
    """返回当前解析到的配置，便于排查路径问题。"""
    return "\n".join(
        [
            "项目根目录: {}".format(PROJECT_ROOT),
            "PyBullet 数据目录: {}".format(PYBULLET_DATA_DIR),
            "地面模型: {}".format(PLANE_URDF),
            "Laikago 模型: {}".format(LAIKAGO_URDF),
            "盆栽模型: {}".format(PLANT_MODEL),
            "YOLO 模型: {}".format(YOLO_MODEL),
            "显示模式: {}".format("GUI" if USE_GUI else "DIRECT（无界面）"),
        ]
    )
