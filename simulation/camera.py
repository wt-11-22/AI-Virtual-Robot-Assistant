from pathlib import Path
import sys
import time
import threading
import queue

import pybullet as p
import cv2
import numpy as np


# ==========================================
# 1. 添加项目根目录
# ==========================================

PROJECT_ROOT = Path(__file__).resolve().parents[1]

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


# ==========================================
# 2. 导入统一控制接口与共享视觉模块
# ==========================================

from config import PLANT_MODEL, pybullet_asset_path, require_file
from robot.robot_controller import RobotController
from robot.keyboard_controller import KeyboardController
from vision.object_detection import (
    CLASSES as YOLO_CLASSES,
    detect_objects,
    draw_detections,
    get_session,
)


# ==========================================
# 3. YOLO 模型初始化
# ==========================================

get_session()
print("YOLO 模型加载成功")


# ==========================================
# 4. 启动机器人和键盘控制器
# ==========================================

robot = RobotController()
keyboard_controller = KeyboardController()

robot.start()

robot_id = robot.robot_id

print("Laikago 机器人启动成功")


# ==========================================
# 5. 查看机器人各部分质量
# ==========================================

total_mass = 0.0

for link_index in range(-1, p.getNumJoints(robot_id)):

    dynamics = p.getDynamicsInfo(robot_id, link_index)

    mass = dynamics[0]
    total_mass += mass

    print(
        "Link:", link_index,
        "质量:", mass, "kg"
    )

print("=" * 40)
print("机器人总质量:", total_mass, "kg")
print("=" * 40)


# ==========================================
# 6. 加载真实盆栽模型
# ==========================================

plant_model_file = pybullet_asset_path(PLANT_MODEL)

if not plant_model_file.is_file():
    robot.close()
    require_file(plant_model_file, "盆栽模型 plant_pybullet.obj")

plant_visual = p.createVisualShape(
    shapeType=p.GEOM_MESH,
    fileName=str(plant_model_file),
    meshScale=[0.8, 0.8, 0.8],
    rgbaColor=[1, 1, 1, 1]
)

if plant_visual < 0:
    robot.close()
    raise RuntimeError("盆栽 OBJ 模型加载失败！")

plant = p.createMultiBody(
    baseMass=0,
    baseVisualShapeIndex=plant_visual,
    basePosition=[0, -2.0, 0]
)

print("盆栽模型加载成功，模型ID:", plant)


# YOLO 类别、预处理、检测与绘制已统一由 vision/object_detection.py 提供。
# 本文件只负责仿真中的摄像头采集、距离估算与结果展示。


# ==========================================
# 7. 摄像头参数
# ==========================================

IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480

FOV = 70
NEAR = 0.05
FAR = 10.0

projection_matrix = p.computeProjectionMatrixFOV(
    fov=FOV,
    aspect=IMAGE_WIDTH / IMAGE_HEIGHT,
    nearVal=NEAR,
    farVal=FAR
)

CAMERA_OFFSET = [0.0, 0.0, 0.25]

CAMERA_FORWARD = [0.0, 0.0, 1.0]

CAMERA_UP = [0.0, 1.0, 0.0]


# ==========================================
# 12. 根据机身姿态计算摄像头位置
# ==========================================

def get_camera_matrices():

    base_position, base_orientation = (
        p.getBasePositionAndOrientation(robot_id)
    )

    rotation = p.getMatrixFromQuaternion(
        base_orientation
    )

    rotation = np.array(rotation).reshape(3, 3)

    offset = rotation @ np.array(CAMERA_OFFSET)

    camera_position = (
        np.array(base_position) + offset
    )

    forward = rotation @ np.array(CAMERA_FORWARD)
    up = rotation @ np.array(CAMERA_UP)

    camera_target = camera_position + forward

    view_matrix = p.computeViewMatrix(
        cameraEyePosition=camera_position.tolist(),
        cameraTargetPosition=camera_target.tolist(),
        cameraUpVector=up.tolist()
    )

    return view_matrix


# ==========================================
# 13. RGB 和深度摄像头
# ==========================================

def capture_camera():

    view_matrix = get_camera_matrices()

    image = p.getCameraImage(
        width=IMAGE_WIDTH,
        height=IMAGE_HEIGHT,
        viewMatrix=view_matrix,
        projectionMatrix=projection_matrix,
        renderer=p.ER_TINY_RENDERER
    )

    rgba = np.asarray(
        image[2],
        dtype=np.uint8
    ).reshape(
        IMAGE_HEIGHT,
        IMAGE_WIDTH,
        4
    )

    rgb = cv2.cvtColor(
        rgba,
        cv2.COLOR_RGBA2BGR
    )

    depth_buffer = np.asarray(
        image[3],
        dtype=np.float32
    ).reshape(
        IMAGE_HEIGHT,
        IMAGE_WIDTH
    )

    depth = FAR * NEAR / (
        FAR - (FAR - NEAR) * depth_buffer
    )

    return rgb, depth


# ==========================================
# 14. 物体距离估算
# ==========================================

def estimate_object_distance(depth_image, box):

    x, y, width, height = box

    roi = depth_image[
        y:y + height,
        x:x + width
    ]

    valid_depths = roi[
        (roi > NEAR) &
        (roi < FAR * 0.98)
    ]

    if len(valid_depths) == 0:
        return None

    distance = float(np.median(valid_depths))

    return distance


# ==========================================
# 15. 视觉线程：YOLO 后台检测
# ==========================================

# 队列最多保留一张待检测图片。
# 如果旧图片还没有处理完，就用最新图片替换。
yolo_queue = queue.Queue(maxsize=1)

yolo_stop_event = threading.Event()

# 保存最新检测结果及其对应的深度图
yolo_result_lock = threading.Lock()

shared_detection_data = {
    "results": [],
    "depth": None,
    "timestamp": 0.0,
    "version": 0
}


def yolo_worker():

    print("YOLO 后台检测线程启动")

    while not yolo_stop_event.is_set():

        try:
            image, depth_image = yolo_queue.get(timeout=0.1)

        except queue.Empty:
            continue

        try:

            # YOLO 推理只在后台线程执行
            results = detect_objects(image)

            # 计算每个目标的距离
            for result in results:

                distance = estimate_object_distance(
                    depth_image,
                    result["box"]
                )

                result["distance"] = distance

            # 更新共享检测结果
            with yolo_result_lock:

                shared_detection_data["results"] = results
                shared_detection_data["depth"] = depth_image
                shared_detection_data["timestamp"] = time.time()
                shared_detection_data["version"] += 1

            if len(results) == 0:

                print("YOLO：当前没有检测到目标")

            else:

                for result in results:

                    class_name = YOLO_CLASSES[
                        result["class_id"]
                    ]

                    distance = result.get("distance")

                    if distance is None:
                        distance_text = "未知"

                    else:
                        distance_text = "{:.2f} 米".format(
                            distance
                        )

                    print(
                        "检测目标：{} | 置信度：{:.2f} | 距离：{}".format(
                            class_name,
                            result["confidence"],
                            distance_text
                        )
                    )

        except Exception as error:

            print("YOLO 检测线程发生错误:", error)

        finally:
            yolo_queue.task_done()

    print("YOLO 后台检测线程退出")


# ==========================================
# 16. 启动 YOLO 后台线程
# ==========================================

yolo_thread = threading.Thread(
    target=yolo_worker,
    name="YOLO-Worker",
    daemon=True
)

yolo_thread.start()


# ==========================================
# 17. 运行参数
# ==========================================

# 每隔多少次机器人控制循环采集一次摄像头
CAMERA_INTERVAL = 4

# 两次 YOLO 图片提交之间至少间隔多少秒
DETECTION_INTERVAL_SECONDS = 0.5

frame_count = 0

last_detection_submit_time = 0.0

display_results = []

last_result_version = 0

last_rgb = None
last_depth = None


# ==========================================
# 18. 键盘控制说明
# ==========================================

print("\n========== AI Virtual Robot Assistant ==========")
print("W：前进")
print("S：后退")
print("A：左转")
print("D：右转")
print("Q：原地左旋转")
print("E：原地右旋转")
print("SPACE：停止")
print("ESC：退出")
print("-----------------------------------------------")
print("RGB 摄像头：已启用")
print("深度摄像头：已启用")
print("YOLO 目标检测：后台线程运行")
print("注意：操作时让 PyBullet 窗口处于焦点状态")
print("================================================")


# ==========================================
# 19. 主循环：机器人运动优先
# ==========================================

try:

    while p.isConnected():

        # ----------------------------------
        # A. 读取键盘
        # ----------------------------------

        command = keyboard_controller.get_command()

        if command["exit"]:
            break

        if command["stop"]:

            robot.stop()

        else:

            robot.set_motion(
                walk=command["walk"],
                turn=command["turn"],
                spin=command["spin"]
            )

        # ----------------------------------
        # B. 优先更新机器人
        # ----------------------------------

        robot.update()

        frame_count += 1

        # ----------------------------------
        # C. 定期采集摄像头
        # ----------------------------------

        if frame_count % CAMERA_INTERVAL == 0:

            rgb_image, depth_image = capture_camera()

            last_rgb = rgb_image
            last_depth = depth_image

            # ----------------------------------
            # D. 定期向 YOLO 后台线程提交图片
            # ----------------------------------

            current_time = time.time()

            if (
                current_time - last_detection_submit_time
                >= DETECTION_INTERVAL_SECONDS
            ):

                image_copy = rgb_image.copy()
                depth_copy = depth_image.copy()

                try:

                    # 尝试直接放入队列
                    yolo_queue.put_nowait(
                        (image_copy, depth_copy)
                    )

                    last_detection_submit_time = current_time

                except queue.Full:

                    # 如果旧图片还没处理完，丢弃旧图片
                    # 优先保留最新摄像头画面
                    try:
                        yolo_queue.get_nowait()
                        yolo_queue.task_done()

                    except queue.Empty:
                        pass

                    try:

                        yolo_queue.put_nowait(
                            (image_copy, depth_copy)
                        )

                        last_detection_submit_time = current_time

                    except queue.Full:
                        pass

        # ----------------------------------
        # E. 读取后台线程的最新检测结果
        # ----------------------------------

        with yolo_result_lock:

            if (
                shared_detection_data["version"]
                != last_result_version
            ):

                display_results = [
                    dict(item)
                    for item in shared_detection_data["results"]
                ]

                last_result_version = (
                    shared_detection_data["version"]
                )

        # ----------------------------------
        # F. 显示 RGB 和 YOLO 检测窗口
        # ----------------------------------

        if last_rgb is not None:

            display_image = last_rgb.copy()

            display_image = draw_detections(
                display_image,
                display_results
            )

            cv2.imshow(
                "Robot RGB + YOLO Detection",
                display_image
            )

        # ----------------------------------
        # G. 显示深度图
        # ----------------------------------

        if last_depth is not None:

            depth_display = np.clip(
                last_depth / FAR * 255,
                0,
                255
            ).astype(np.uint8)

            depth_display = cv2.applyColorMap(
                depth_display,
                cv2.COLORMAP_JET
            )

            cv2.imshow(
                "Robot Depth Camera",
                depth_display
            )

        # ----------------------------------
        # H. 处理 OpenCV 窗口事件
        # ----------------------------------

        cv2.waitKey(1)

        # ----------------------------------
        # I. 控制循环休眠
        # ----------------------------------

        time.sleep(1.0 / 240.0)


except KeyboardInterrupt:

    print("\n用户中断仿真。")


except Exception as error:

    print("\n主程序发生错误:", error)


finally:

    # ======================================
    # 20. 安全关闭程序
    # ======================================

    print("\n正在关闭视觉系统...")

    yolo_stop_event.set()

    if yolo_thread.is_alive():

        yolo_thread.join(timeout=2.0)

    cv2.destroyAllWindows()

    robot.close()

    print("机器人仿真已关闭。")
    print("视觉系统已关闭。")
