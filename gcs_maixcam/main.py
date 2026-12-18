# -*- coding: utf-8 -*-
"""
MaixCAM2：USB 摄像头(HOST) + YOLO11 识别 + WiFi 无线图传

功能：
  1. USB 口切 HOST，读取外接 USB 摄像头（标准 UVC）
  2. YOLO11 推理 + 画框标记（类别 分数 中心坐标）
  3. 本地屏幕显示 + WiFi MJPEG 图传
     - http://<设备IP>:8000/stream  带识别框的实时画面

模型：/root/models/gongchuang_v4/model.mud（16类，含 dblue/lblue/purple）
      三尺度 4D 输出，输入 320x256。
"""
import math
import json
import os
import time as pytime
from collections import deque

import cv2
import numpy as np
from maix import app, image, display, nn, http

# ==================== 纯采集模式 ====================
# 设备上存在此文件时不加载YOLO、不跑扫码，只推纯原图（无识别框），
# 专门用于数据集采集。删掉该文件即恢复正常识别模式。
CAPTURE_FLAG = "/root/capture_raw_mode"


# ==================== 模型参数 ====================
MODEL_PATH = None
MODEL_CANDIDATES = (
    # 新训练模型（15类，640输入，优先使用）
    "/root/models/gongchuang_v4/model.mud",
    "/root/models/gongchuang_new_v3.0/model.mud",
    # 系统模型目录不会被 MaixVision 运行时同步覆盖。
    "/root/models/maixcam2-9181/model_9181.mud",
    # 原始模型（备用）
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "model_9181.mud"),
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "deploy_model", "original", "model_9181.mud"),
    "/maixapp/apps/w1/model_9181.mud",
    "/maixapp/apps/w1/deploy_model/original/model_9181.mud",
    "/root/models/model_9181.mud",
    "/root/model_9181.mud",
)
# 检测阈值：降低以捕捉低置信度目标
YOLO_CONF = 0.15          # 模型推理阶段的原始阈值
YOLO_IOU = 0.45
YOLO_DUAL_BUFF = False
MATERIAL_MIN_SCORE = 0.40  # 新目标的最小置信度
OCCLUDED_MIN_SCORE = 0.20
OCCLUDED_MAX_AGE = 0.65
RING_MIN_SCORE = 0.25

# 任务码颜色编号 → MaixCAM 模型类别名。
RAW_COLOR_LABELS = {1: "red", 2: "yellow", 3: "dblue",
                    4: "green", 5: "black", 6: "lblue"}
RING_LABELS = ("circle1", "circle2", "circle3")
ALL_LABELS = (
    "circle1", "circle2", "circle3", "red", "yellow", "dblue", "green",
    "black", "lblue", "cirred", "ciryel", "cirdbl", "cirgre", "cirbla",
    "cirlbl", "purple",
)
BOX_BGR = {
    "red": (0, 0, 255), "yellow": (0, 255, 255), "dblue": (180, 40, 0),
    "green": (0, 220, 0), "black": (0, 0, 0), "lblue": (255, 230, 0),
    "circle1": (255, 220, 0), "circle2": (255, 0, 255), "circle3": (0, 160, 255),
    "cirred": (0, 0, 200), "ciryel": (0, 200, 200), "cirdbl": (120, 30, 0),
    "cirgre": (0, 180, 0), "cirbla": (100, 100, 100), "cirlbl": (200, 200, 0),
    "purple": (200, 0, 200),
}
MATERIAL_LABELS = set(RAW_COLOR_LABELS.values())
BLUE_LABELS = {"lblue", "dblue"}
STAGE3_HISTORY_FRAMES = 120
BLUE_CONFIG_PATH = "/root/wifi1-blue-hsv.json"
BLUE_DEFAULTS = {"lblue": [81, 101, 55, 165, 32, 246], "dblue": [103, 123, 155, 255, 32, 246],
                 "ratio": 72, "yolo_keep": 60}
_blue_config = BLUE_DEFAULTS
_blue_config_check = 0.0
_blue_config_stamp = None


def validate_config(config):
    result = {}
    labels = ("lblue", "dblue") + tuple(label for label in ("red", "yellow", "green", "black") if label in config)
    for label in labels:
        values = config[label]
        if len(values) != 6 or any(type(value) is not int for value in values):
            raise ValueError("HSV ranges require six integers per colour")
        for i, maximum in enumerate((179, 255, 255)):
            lo, hi = values[2*i:2*i+2]
            wrap_red = label == "red" and i == 0 and 0 <= hi < lo <= maximum
            if not wrap_red and not 0 <= lo <= hi <= maximum:
                raise ValueError("Invalid HSV range")
        result[label] = values
    for field, lo, hi in (("ratio", 50, 100), ("yolo_keep", 40, 100)):
        value = config[field]
        if type(value) is not int or not lo <= value <= hi:
            raise ValueError("Invalid " + field)
        result[field] = value
    return result


def blue_config():
    global _blue_config, _blue_config_check, _blue_config_stamp
    now = pytime.monotonic()
    if now >= _blue_config_check:
        _blue_config_check = now + 0.5
        try:
            stamp = os.stat(BLUE_CONFIG_PATH).st_mtime_ns
            if stamp != _blue_config_stamp:
                with open(BLUE_CONFIG_PATH, encoding="utf-8") as stream:
                    _blue_config = validate_config(json.load(stream))
                _blue_config_stamp = stamp
        except FileNotFoundError:
            _blue_config, _blue_config_stamp = BLUE_DEFAULTS, None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print("[HSV] 配置未生效:", exc)
    return _blue_config
KNOWN_LABELS = set(ALL_LABELS)

USB_ROLE_PATH = "/sys/class/usb_role/8000000.dwc3-role-switch/role"
USB_DEVICE_PATH = None
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
STREAM_EVERY = 2

# FUNC 使用 MaixPy 默认退出行为。扫码由 STM32 请求或定时模式触发。
_QR_REQUEST = {"flag": False}


def model_files_present(path):
    """Reject empty or incomplete model copies before the NPU is initialized."""
    import configparser
    try:
        if not os.path.isfile(path) or os.path.getsize(path) == 0:
            return False
        cfg = configparser.ConfigParser(interpolation=None)
        with open(path, encoding="utf-8-sig") as model:
            cfg.read_file(model)
        basic = cfg["basic"]
        if not basic.get("type"):
            return False
        files = [basic.get(key, "").strip() for key in ("model", "model_npu", "model_vnpu")]
        files = [os.path.join(os.path.dirname(path), name) for name in files if name]
        return bool(files) and all(os.path.isfile(name) and os.path.getsize(name) > 0 for name in files)
    except (OSError, ValueError, KeyError, configparser.Error):
        return False


def find_model_path():
    if MODEL_PATH:
        if model_files_present(MODEL_PATH):
            return MODEL_PATH
        raise FileNotFoundError("指定的 YOLO11 模型不存在或文件不完整: " + MODEL_PATH)
    for path in MODEL_CANDIDATES:
        if model_files_present(path):
            return path
    raise FileNotFoundError("找不到完整的 YOLO11 模型，请安装 wifi1 应用包或设置 MODEL_PATH")


class LegacyRingDetector:
    """Run the original 9181 model with native NHWC tensor input."""

    def __init__(self, path):
        from maix import tensor
        from types import SimpleNamespace
        self.tensor = tensor
        self.detection = SimpleNamespace
        self.net = nn.NN(path)
        layer = self.net.inputs_info()[0]
        self.input_name = layer.name
        _, self.height, self.width, channels = layer.shape
        if channels != 3 or layer.dtype != tensor.DType.UINT8:
            raise RuntimeError("9181 requires a UINT8 NHWC input")
        self.box_name, self.score_name = [
            next(output.name for output in self.net.outputs_info() if len(output.shape) == rank)
            for rank in (4, 3)
        ]
        with open(path, encoding="utf-8") as model:
            labels = next(line for line in model if line.startswith("labels ="))
        self.labels = [label.strip() for label in labels.split("=", 1)[1].split(",")]
        grids = []
        for stride in (8, 16, 32):
            y, x = np.mgrid[:self.height // stride, :self.width // stride]
            grids.append(np.stack((x.ravel(), y.ravel(), np.full(x.size, stride)), axis=1))
        self.grid = np.concatenate(grids)

    def input_width(self):
        return self.width

    def input_height(self):
        return self.height

    def detect(self, img, conf_th, iou_th):
        rgb = np.ascontiguousarray(image.image2cv(img, ensure_bgr=False))
        value = self.tensor.tensor_from_numpy_uint8(rgb[None, ...])
        inputs = self.tensor.Tensors()
        inputs.add_tensor(self.input_name, value, True, False)
        outputs = self.net.forward(inputs)
        scores = self.tensor.tensor_to_numpy_float32(outputs[self.score_name])[0]
        distances = self.tensor.tensor_to_numpy_float32(outputs[self.box_name]).reshape(4, -1)
        classes = scores.argmax(axis=0)
        confidence = scores.max(axis=0)
        selected = np.flatnonzero(confidence >= conf_th)
        x, y, stride = self.grid[selected].T
        left, top, right, bottom = distances[:, selected]
        boxes = np.stack(((x + 0.5 - left) * stride, (y + 0.5 - top) * stride,
                          (left + right) * stride, (top + bottom) * stride), axis=1)
        class_boxes = boxes.copy()
        class_boxes[:, :2] += classes[selected, None] * (2 * max(self.width, self.height))
        kept = cv2.dnn.NMSBoxes(class_boxes.tolist(), confidence[selected].tolist(), conf_th, iou_th)
        return [self.detection(x=boxes[i, 0], y=boxes[i, 1], w=boxes[i, 2], h=boxes[i, 3],
                               class_id=classes[selected[i]], score=confidence[selected[i]])
                for i in np.asarray(kept).reshape(-1).astype(int)]


def load_detector():
    path = find_model_path()
    print("      使用模型:", path)
    if os.path.basename(path) == "model_9181.mud":
        detector = LegacyRingDetector(path)
    else:
        detector = nn.YOLO11(model=path, dual_buff=YOLO_DUAL_BUFF)
    labels = list(detector.labels)
    core = MATERIAL_LABELS | set(RING_LABELS)
    missing = core.difference(labels)
    if missing:
        raise RuntimeError("模型缺少核心类别: " + ", ".join(sorted(missing)))
    print("      模型类别数:", len(labels), labels)
    print("      input:", detector.input_width(), "x", detector.input_height())

    # 预热：nn.YOLO11 首次 detect() 会返回空结果，必须先跑几次丢弃。
    try:
        mw, mh = detector.input_width(), detector.input_height()
        warm_rgb = cv2.cvtColor(
            cv2.resize(np.zeros((mh, mw, 3), dtype=np.uint8), (mw, mh)),
            cv2.COLOR_BGR2RGB)
        warm_img = image.cv2image(warm_rgb, bgr=False)
        for _ in range(3):
            detector.detect(warm_img, conf_th=0.25, iou_th=YOLO_IOU)
        print("      模型预热完成")
    except Exception as exc:
        print("      预热跳过:", exc)
    return detector, labels


def blue_hsv_detection(frame, x0, y0, x1, y1, config):
    """Require blue surface support, then refine the YOLO proposal with HSV."""
    mx, my = (x1 - x0) // 4, (y1 - y0) // 4
    patch = frame[y0 + my:y1 - my:2, x0 + mx:x1 - mx:2]
    if patch.size < 36:
        return None
    hue, saturation, value = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3).T
    valid = (hue >= 75) & (hue <= 132) & (saturation >= 40) & (value >= 25) & (value < 250)
    total = np.count_nonzero(valid)
    if total < max(8, 0.45 * hue.size):
        return None
    matches = []
    for label in ("lblue", "dblue"):
        h0, h1, s0, s1, v0, v1 = config[label]
        match = valid & (hue >= h0) & (hue <= h1) & (saturation >= s0) & (saturation <= s1) & (value >= v0) & (value <= v1)
        if np.count_nonzero(match) * 100 >= config["ratio"] * total:
            matches.append(label)
    label = matches[0] if len(matches) == 1 else None
    roi = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    box_mask = cv2.inRange(roi, (75, 40, 25), (132, 255, 249))
    contours, _ = cv2.findContours(box_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        x, y, w, h = cv2.boundingRect(max(contours, key=cv2.contourArea))
        width, height = x1 - x0, y1 - y0
        if w >= 0.4 * width and h >= 0.4 * height:
            x1 -= round(0.30 * (width - x - w))
            y1 -= round(0.30 * (height - y - h))
            x0 += round(0.30 * x)
            y0 += round(0.30 * y)
    return label, (x0, y0, x1, y1)


def material_matches_hsv(frame, x0, y0, x1, y1, limits, ratio):
    mx, my = (x1 - x0) // 4, (y1 - y0) // 4
    roi = frame[y0 + my:y1 - my:2, x0 + mx:x1 - mx:2]
    if roi.size < 36:
        return False
    lo, hi = tuple(limits[::2]), tuple(limits[1::2])
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    if lo[0] > hi[0]:
        mask = cv2.bitwise_or(cv2.inRange(hsv, lo, (179, hi[1], hi[2])),
                              cv2.inRange(hsv, (0, lo[1], lo[2]), hi))
    else:
        mask = cv2.inRange(hsv, lo, hi)
    return cv2.countNonZero(mask) * 100 >= mask.size * ratio


def yolo_detections(detector, labels, frame, tracked_label=None):
    fh, fw = frame.shape[:2]
    mw, mh = detector.input_width(), detector.input_height()
    work = frame if (fw, fh) == (mw, mh) else cv2.resize(frame, (mw, mh))
    rgb = cv2.cvtColor(work, cv2.COLOR_BGR2RGB)
    model_img = image.cv2image(rgb, bgr=False)
    objects = detector.detect(model_img, conf_th=YOLO_CONF, iou_th=YOLO_IOU)
    sx, sy = fw / float(mw), fh / float(mh)
    result = []
    hsv_settings = blue_config()
    for obj in objects:
        class_id = int(obj.class_id)
        if not 0 <= class_id < len(labels):
            continue
        label = labels[class_id]
        if label not in KNOWN_LABELS:
            continue
        score = float(obj.score)
        threshold = MATERIAL_MIN_SCORE if label in MATERIAL_LABELS else RING_MIN_SCORE
        if label == tracked_label:
            threshold = YOLO_CONF if label == "circle3" else OCCLUDED_MIN_SCORE
        if score < threshold:
            continue
        x0 = max(0, min(fw - 1, int(round(obj.x * sx))))
        y0 = max(0, min(fh - 1, int(round(obj.y * sy))))
        x1 = max(x0 + 1, min(fw, int(round((obj.x + obj.w) * sx))))
        y1 = max(y0 + 1, min(fh, int(round((obj.y + obj.h) * sy))))
        blue_hint = None
        if label in BLUE_LABELS:
            fused = blue_hsv_detection(frame, x0, y0, x1, y1, hsv_settings)
            if fused is None:
                continue
            blue_hint, (x0, y0, x1, y1) = fused
        elif label in MATERIAL_LABELS and label in hsv_settings and not material_matches_hsv(
            frame, x0, y0, x1, y1, hsv_settings[label], hsv_settings["ratio"]
        ):
            continue
        result.append({
            "label": label, "score": score, "blue_hint": blue_hint,
            "x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0,
            "cx": (x0 + x1) // 2, "cy": (y0 + y1) // 2,
        })
    # Class-aware YOLO NMS can emit the same block as both blue shades.
    kept = []
    for box in sorted(result, key=lambda item: -item["score"]):
        if box["label"] in BLUE_LABELS and any(
            prior["label"] in BLUE_LABELS and blue_box_overlap(box, prior) > 0.65 for prior in kept
        ):
            continue
        kept.append(box)
    return kept


def blue_box_overlap(a, b):
    w = max(0, min(a["x"] + a["w"], b["x"] + b["w"]) - max(a["x"], b["x"]))
    h = max(0, min(a["y"] + a["h"], b["y"] + b["h"]) - max(a["y"], b["y"]))
    return w * h / (a["w"] * a["h"] + b["w"] * b["h"] - w * h)


class DetectionBoxFilter:
    """Associate blue shades by position and vote within each physical track."""

    def __init__(self):
        self.tracks = []
        self.blue_settings = blue_config()

    def update(self, detections, now):
        settings = blue_config()
        reset_blue_votes = settings != self.blue_settings
        self.blue_settings = settings
        previous = [track for track in self.tracks
                    if now - track[3] <= (0.55 if track[0]["label"] in BLUE_LABELS else 0.25)]
        candidates = []
        for i, box in enumerate(detections):
            for j, (prior, samples, _, _, _) in enumerate(previous):
                blue = box["label"] in BLUE_LABELS and prior["label"] in BLUE_LABELS
                if box["label"] != prior["label"] and not blue:
                    continue
                distance = math.hypot(box["cx"] - prior["cx"], box["cy"] - prior["cy"])
                if distance <= max(12.0, 0.55 * min(box["w"], box["h"], prior["w"], prior["h"])):
                    if blue and len(samples) >= 2:
                        a, b = samples[-2:]
                        vx = 0.5 * (b[0] + b[2] - a[0] - a[2])
                        vy = 0.5 * (b[1] + b[3] - a[1] - a[3])
                        distance += 0.5 * math.hypot(box["cx"] - prior["cx"] - vx,
                                                     box["cy"] - prior["cy"] - vy)
                    candidates.append((distance, i, j))
        matches, used = {}, set()
        for _, i, j in sorted(candidates):
            if i not in matches and j not in used:
                matches[i] = previous[j]
                used.add(j)

        tracks = [track for j, track in enumerate(previous) if j not in used]
        result = []
        for i, box in enumerate(detections):
            x, y, w, h = (box[key] for key in ("x", "y", "w", "h"))
            edges = (x, y, x + w, y + h)
            history, smoothed = [edges], edges
            votes = None
            if i in matches:
                prior, samples, old, _, votes = matches[i]
                history = samples[-2:] + [edges]
                moving = False
                if len(history) == 3:
                    a, b, c = history
                    previous_dx = (b[0] + b[2] - a[0] - a[2]) / 2
                    previous_dy = (b[1] + b[3] - a[1] - a[3]) / 2
                    dx = (c[0] + c[2] - b[0] - b[2]) / 2
                    dy = (c[1] + c[3] - b[1] - b[3]) / 2
                    moving = previous_dx * dx + previous_dy * dy > max(5.0, 0.12 * min(w, h)) ** 2
                # Two consistent steps follow motion. A single jump goes through the median.
                target = edges if moving or len(history) < 3 else tuple(
                    sorted(values)[1] for values in zip(*history))
                alpha = 0.85 if moving else 0.45
                smoothed = tuple(a + alpha * (b - a) for a, b in zip(old, target))
            if box["label"] in BLUE_LABELS:
                if votes is None or reset_blue_votes:
                    votes = deque(maxlen=STAGE3_HISTORY_FRAMES)
                blue_vote = box.get("blue_hint")
                if blue_vote is not None:
                    votes.append(blue_vote == "lblue")
                conflict = (blue_vote is not None and blue_vote != box["label"] and
                            box["score"] * 100 >= settings["yolo_keep"])
                if not votes or (conflict and len(votes) < 3):
                    tracks.append((box, history, smoothed, now, votes))
                    continue
                light = sum(votes)
                label = ("lblue" if light * 2 > len(votes) else "dblue" if light * 2 < len(votes)
                         else prior["label"])
                box = dict(box, label=label)
            tracks.append((box, history, smoothed, now, votes))
            x0, y0, x1, y1 = map(round, smoothed)
            x1, y1 = max(x0 + 1, x1), max(y0 + 1, y1)
            result.append(dict(box, x=x0, y=y0, w=x1 - x0, h=y1 - y0,
                               cx=(x0 + x1) // 2, cy=(y0 + y1) // 2,
                               observed_edges=edges))
        self.tracks = tracks
        return result


def draw_detection(show, det, selected=False):
    """按原工程逻辑画识别框、中心十字和标签（黑色物体额外白边）。"""
    label = det["label"]
    color = BOX_BGR.get(label, (0, 255, 255))
    x, y, w, h = det["x"], det["y"], det["w"], det["h"]
    if label == "black":
        cv2.rectangle(show, (x, y), (x + w, y + h), (255, 255, 255), 5)
        cv2.drawMarker(show, (det["cx"], det["cy"]), (255, 255, 255),
                       cv2.MARKER_CROSS, 20, 4)
    cv2.rectangle(show, (x, y), (x + w, y + h), color, 3 if selected else 2)
    cv2.drawMarker(show, (det["cx"], det["cy"]), color, cv2.MARKER_CROSS, 16, 2)
    if label == "black":
        cv2.circle(show, (det["cx"], det["cy"]), 3, (255, 255, 255), -1)
    text = "{} {:.2f} ({},{})".format(label, det["score"], det["cx"], det["cy"])
    pos = (x, max(18, y - 6))
    cv2.putText(show, text, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.50,
                (0, 0, 0) if label != "black" else (255, 255, 255), 4)
    cv2.putText(show, text, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.50, color, 2)


def switch_usb_to_host():
    if not os.path.exists(USB_ROLE_PATH):
        return
    try:
        with open(USB_ROLE_PATH, "w") as f:
            f.write("host")
    except Exception:
        pass


# ==================== 二维码扫码（板载摄像头）====================
# 分辨率策略：从低到高。640x480 识别最快（约4倍于1280x720），
# 二维码在画面中足够大时低分辨率完全够用；反光问题用二值化+手动曝光解决。
QR_RESOLUTIONS = [(640, 480), (1280, 720)]
QR_WARMUP_FRAMES = 8       # 打开板载相机后丢弃的预热帧：自动曝光未稳定时前几帧读不出码
# ★ 扫码超时（秒）必须与 STM32 的扫码等待窗口一致（base_task.c 里 30000ms）。
#   两边不一致时：STM32 先超时离开扫码点，MaixCAM 仍在扫描并持续下发移动指令，
#   车就会在后续每个任务点都缓慢移动。
QR_SCAN_TIMEOUT_S = 28      # 略小于 STM32 的 30 秒，确保 MaixCAM 先退出
REPLY_QR = 0x09            # 二维码回传类型
QR_EXPOSURE_US = 3000      # 手动曝光(微秒)，降低曝光压制反光高光（0=自动）
QR_BINARY_ENABLE = True    # 二值化：把反光灰阶压成纯黑白，提升对比度
QR_RESEND_MS = 500         # 同一结果重发间隔

# ===== 多曝光兜底（方案B）=====
# 塑封膜镜面反光会覆盖二维码。用多个曝光值各拍一帧，
# 短曝光压掉高光、长曝光提亮暗部，任一帧能识别即成功。
MULTI_EXPOSURE_ENABLE = True
MULTI_EXPOSURES = [1200, 3000, 8000]   # 短/中/长（微秒）
_qr_cam = None             # 扫码相机引用（供多曝光切换）

# 自动补光：MaixCAM2 板载 LED（PWM/B25）。
# 画面暗→补光；画面过亮(反光)→关灯。闭环每 0.3 秒调一次。
AUTO_LIGHT = True
LIGHT_DUTY_MIN = 10        # 最低亮度%
LIGHT_DUTY_MAX = 55        # 最高亮度%（>70 会加速 LED 老化）
LIGHT_TARGET_MEAN = 110    # 目标平均亮度 0~255
_light = None

# 扫码前视觉对中：车可能没精确到点，码会偏在画面一侧。
# 打开后先小步把码移到画面中央，再开始走镜扫描，避免一上来就把码扫出视野。
ENABLE_CENTER_ALIGN = True


def parse_task_code(payload):
    """
    解析任务码 "452+321+254+312" -> [4,5,2,3,2,1,2,5,4,3,1,2]
    格式: 4组三位数用+连接, 共15字符。不合法返回 None。
    """
    if payload is None or len(payload) != 15:
        return None
    if payload[3] != '+' or payload[7] != '+' or payload[11] != '+':
        return None
    digits = []
    for i, ch in enumerate(payload):
        if i in (3, 7, 11):
            continue
        if not '1' <= ch <= '6':
            return None
        digits.append(int(ch))
    for group in range(4):
        values = digits[3 * group:3 * group + 3]
        if len(set(values)) != 3 or (group % 2 and max(values) > 3):
            return None
    return digits


def qr_result_to_frame(digits):
    """
    把12位数字打包成13字节内容（不含帧头帧尾）：
      [0x09, d1..d12]  → 实际发送时会再加 CHK 和 0x77
    返回字节列表。
    """
    return [REPLY_QR] + list(digits)


# ==================== UART 通信（双串口，与原工程一致）====================
# 协议与 STM32 gcs 工程 bsp_vision.c 严格一致：
#   [0x66][0x09][d1..d12][CHK][0x77]  共16字节
#   CHK = 从 0x09 起累加到 d12，取低8位
#
# ★ 双串口分工（照抄原工程 双串口_YOLO11_深浅蓝通用目标版.py）：
#   发送 TX：MaixCAM2 A21 / UART4_TX / /dev/ttyS4  → STM32 RX
#   接收 RX：MaixCAM2 U0R / UART0_RX / /dev/ttyS0 ← STM32 TX
UART_TX_PIN    = "A21"
UART_TX_DEVICE = "/dev/ttyS4"
UART_RX_PIN    = "U0R"
UART_RX_DEVICE = "/dev/ttyS0"
UART_BAUD = 115200
FRAME_HEAD = 0x66
FRAME_TAIL = 0x77
CAMERA_READY_TYPE = 0x10
CAMERA_READY_MAGIC = 0xA5
CAMERA_READY_VERSION = 1
CAMERA_READY_INTERVAL_S = 0.25

_uart = None       # 发送用（UART4/A21/ttyS4）
_uart_rx = None    # 接收用（UART0/U0R/ttyS0）
_camera_ready_at = None


def uart_init():
    """初始化双串口：UART4 发送任务码，UART0 接收 STM32 命令。"""
    global _uart, _uart_rx
    try:
        from maix import uart, pinmap, err
        # UART0 使用板载 U0R 的默认复用。
        try:
            err.check_raise(pinmap.set_pin_function(UART_TX_PIN, "UART4_TX"),
                            "A21 映射失败")
        except Exception as exc:
            print("      引脚映射跳过（可能已由系统配置）:", exc)

        _uart = uart.UART(UART_TX_DEVICE, UART_BAUD)
        print("      发送串口就绪: %s (%s) @ %d"
              % (UART_TX_DEVICE, UART_TX_PIN, UART_BAUD))

        try:
            _uart_rx = uart.UART(UART_RX_DEVICE, UART_BAUD)
            print("      接收串口就绪: %s (%s) @ %d"
                  % (UART_RX_DEVICE, UART_RX_PIN, UART_BAUD))
        except Exception as exc:
            print("      接收串口打开失败（收不到STM32命令）:", exc)
            _uart_rx = None
        return _uart
    except Exception as exc:
        print("      UART 初始化失败（扫码结果无法发给STM32）:", exc)
        _uart = None
        _uart_rx = None
        return None


def uart_camera_ready_tick():

    """Keep the STM32's boot-console TX gate open only while this app runs."""

    global _camera_ready_at

    if _uart is None or _uart_rx is None:

        return

    now = pytime.monotonic()

    if _camera_ready_at is not None and now - _camera_ready_at < CAMERA_READY_INTERVAL_S:

        return

    body = [CAMERA_READY_TYPE, CAMERA_READY_MAGIC, CAMERA_READY_VERSION, 1]

    try:

        _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))

        if _camera_ready_at is None:

            print("      [UART] 视觉程序就绪，等待 STM32 指令")

        _camera_ready_at = now

    except Exception:

        pass  # Retry on the next loop. STM32 expires the heartbeat if it is lost.





def uart_camera_not_ready():

    global _camera_ready_at

    if _uart is not None and _camera_ready_at is not None:

        body = [CAMERA_READY_TYPE, CAMERA_READY_MAGIC, CAMERA_READY_VERSION, 0]

        try:

            _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))

        except Exception:

            pass

    _camera_ready_at = None





def uart_send_qr(digits):

    """发送二维码帧给 STM32：16字节 [66][09][d1..d12][CHK][77]。"""

    if _uart is None:

        return False

    body = qr_result_to_frame(digits)

    chk = sum(body) & 0xFF

    frame = bytes([FRAME_HEAD] + body + [chk, FRAME_TAIL])

    try:

        _uart.write(frame)

        print("      [UART] 发送任务码帧: %s (共%d字节)"

              % ("".join(map(str, digits)), len(frame)))

        return True

    except Exception as exc:

        print("      [UART] 发送失败:", exc)

        return False





# ===== 接收 STM32 模式命令：[66][mode][target][CHK][77] =====

CMD_MODE_IDLE = 0x00

CMD_MODE_RING = 0x03

CMD_MODE_RING_NEAREST = 0x04  # 放料对中：取最靠近手眼标定中心的圆环（不限 circle1/2/3）

CMD_MODE_QR = 0x01         # STM32 请求扫码（原工程 main6 协议）

CMD_CAMERA_GYRO = 0x0E     # 姿态确认：摄像机三轴角速度模长，单位 0.01°/s

CMD_STAGE3 = 0x0F          # 阶段三：同一数据包发送物料偏差及摄像机陀螺仪

CMD_STAGE3_OBJECTS = 0x11   # 同帧最多三个物料，附采集时间供 OPS 和编码器补偿

_cmd_rx = bytearray()

_camera_imu = None

_camera_imu_initialized = False

_camera_imu_calibrated = False

_camera_imu_retry_at = 0.0





def uart_poll_command():

    """Return the latest valid (mode, target) from UART0/U0R, if any."""

    if _uart_rx is None:

        return None

    try:

        data = _uart_rx.read()

        if data:

            _cmd_rx.extend(data)

    except Exception:

        return None



    latest = None

    while len(_cmd_rx) >= 5:

        head, mode, target, checksum, tail = _cmd_rx[:5]

        if (head != FRAME_HEAD or tail != FRAME_TAIL

                or checksum != ((head + mode + target) & 0xFF)):

            del _cmd_rx[0]

            continue

        del _cmd_rx[:5]

        if mode in (CMD_MODE_IDLE, CMD_MODE_QR, CMD_MODE_RING, CMD_MODE_RING_NEAREST,

                    RAW_TYPE, RAW_TYPE_V, CMD_CAMERA_GYRO, CMD_STAGE3, CMD_STAGE3_OBJECTS):

            latest = (mode, target)

    return latest





def read_camera_gyro():
    global _camera_imu, _camera_imu_initialized, _camera_imu_calibrated, _camera_imu_retry_at
    valid = rate = 0
    try:
        if not _camera_imu_initialized:
            now = pytime.monotonic()
            if now < _camera_imu_retry_at:
                return valid, rate
            _camera_imu_retry_at = now + 1.0
            from maix.ext_dev import imu
            _camera_imu = imu.IMU("default")
            if _camera_imu.calib_gyro_exists():
                _camera_imu.load_calib_gyro()
                _camera_imu_calibrated = True
            _camera_imu_initialized = True
        if _camera_imu is not None:
            sample = _camera_imu.read_all(calib_gryo=_camera_imu_calibrated, radian=False).gyro
            magnitude = math.sqrt(sample.x ** 2 + sample.y ** 2 + sample.z ** 2)
            if math.isfinite(magnitude):
                valid, rate = 1, min(65535, round(100 * magnitude))
    except Exception as exc:
        print("[IMU] 读取失败:", exc)
    return valid, rate


def uart_send_camera_gyro():
    valid, rate = read_camera_gyro()
    if _uart is not None:
        body = [CMD_CAMERA_GYRO, valid, rate >> 8, rate & 0xFF]
        try:
            _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))
        except Exception:
            pass


def uart_flush_rx():
    """丢弃接收缓冲中所有未处理命令。

    ★ 必须清：STM32 在扫码窗口内每秒重发一次 MODE_QR，而 MaixCAM 在
      qr_scan_loop 里不读串口，这些请求会全堆在缓冲里。扫完回到 USB 后，
      主循环一读就拿到一堆旧 MODE_QR，又被拖回扫码模式（表现为"一直卡在扫码"）。
    """
    global _cmd_rx
    if _uart_rx is None:
        return
    try:
        while True:
            d = _uart_rx.read()
            if not d:
                break
    except Exception:
        pass
    _cmd_rx = bytearray()


# ===== 低速扫描移动：MaixCAM 让 STM32 缓慢移动，边走边扫避开反光 =====
SCAN_TYPE = 0x0B          # MaixCAM -> STM32 低速扫描移动指令
# 帧: [66][0B][vx][vy][t][CHK][77]
#   vx,vy = int8 车体系速度(mm/s)，缓慢建议 ±20~40
#   t     = uint8 时长，0.1秒单位（20=2秒）

# 扫描方向：车体平移，不改变航向。
# 扫码未命中时只沿实车前进方向分段移动。
QR_SEARCH_FORWARD_VX = -30  # 实车扫码前进方向
QR_SEARCH_MAX_STEPS = 3
SCAN_STEP_T = 20         # 每步移动时长（0.1s单位）= 2秒
RESET_TYPE = 0x0D        # 复位指令：回到扫描起点

# ===== 视觉对中（扫码前先把码移到画面中央）=====
CENTER_TOL_PX = 40       # 码中心与画面中心的允许偏差（像素），小于它算已对中
CENTER_KP = 0.35         # 像素偏差 → 车速(mm/s) 的比例系数
CENTER_VMAX = 35         # 对中移动速度上限 mm/s（慢速接近，避免冲过头）
CENTER_VMIN = 12         # 对中移动速度下限 mm/s（太小走不动）
CENTER_STEP_T = 3        # 每次对中指令时长（0.1s单位）= 0.3秒，小步逼近
CENTER_MAX_ITERS = 40    # 对中最多迭代次数，防卡死
CENTER_SETTLE_S = 0.25   # 每步对中后等待稳定再取下一帧


def uart_send_scan(vx, vy, t=SCAN_STEP_T):
    """
    发低速扫描移动指令给 STM32（非阻塞，发完立即返回，边走边扫）。
    vx,vy: 车体系速度(mm/s)，int8；t: 时长(0.1s单位)。
    """
    if _uart is None:
        return False
    vx = max(-127, min(127, int(vx)))
    vy = max(-127, min(127, int(vy)))
    t = max(1, min(255, int(t)))
    body = [SCAN_TYPE, vx & 0xFF, vy & 0xFF, t]
    chk = sum(body) & 0xFF
    frame = bytes([FRAME_HEAD] + body + [chk, FRAME_TAIL])
    try:
        _uart.write(frame)
        return True
    except Exception as exc:
        print("      [扫描移动] 发送失败:", exc)
        return False


def uart_scan_stop():
    """立即停止小车移动（vx=vy=0, t=0）。"""
    return uart_send_scan(0, 0, 0)


# ===== 原料区物料识别帧（模式2，MaixCAM -> STM32）=====
# 帧: [66][02][FLAGS][dxH][dxL][dyH][dyL][CHK][77]  共9字节
RAW_TYPE = 0x02
RAW_TYPE_V = 0x0C     # 带帧间运动量的物料帧（本工程扩展，13 字节）
RAW_NEAREST = 7       # 固定姿态取料，按到手眼标定点的距离选物料
RAW_FLAG_FOUND   = 0x01
RAW_FLAG_STATIC  = 0x02
RAW_FLAG_ALIGNED = 0x04
RAW_FLAG_AUX_PREDICTION = 0x08
RAW_FLAG_AUX_SINGLE = 0x10
RAW_COLOR_SHIFT = 5
RAW_STATUS_MASK = (1 << RAW_COLOR_SHIFT) - 1

# ===== 手眼标定基准（爪心在图像中的像素坐标，640x480 归一化） =====
# 原工程标定为 (356,237)：相机与爪子不同轴，物块中心落在这个点上时爪子正好在物块正上方。
RAW_REF_X_640 = 367.6   # 手眼标定实测爪心（docs/handeye.json, 2026-12-13）
RAW_REF_Y_640 = 222.7   # 同上：物料夹在爪子里时的中心
# 当前正在追踪的颜色类别；None 表示不追踪
# until: 安全过期时间，避免 car 走开后还在发
_raw_watch = {"color": 0, "label": None, "until": 0.0, "aux_anchor": None, "aux_single": None,
              "motion": False,          # True = 回 13 字节带运动量的帧
              "last_cx": None, "last_cy": None,   # 上一帧物料中心
              "du": 0.0, "dv": 0.0}               # 低通后的帧间位移（px/帧）


def raw_watch_set(watch, color, motion, now):
    label = RAW_COLOR_LABELS.get(color)
    if label is None:
        color = 0
    if watch["color"] != color:
        watch.update(aux_anchor=None, aux_single=None, last_cx=None, last_cy=None,
                     du=0.0, dv=0.0, trusted=None, weak=None,
                     crop_index=0, crop_at=0.0, crop_candidate=None)
    watch.update(color=color, label=label, motion=motion,
                 until=now + 60.0 if color else 0.0)


def raw_aux_position(watch, detections, primary, now):
    """Estimate the missing primary from two uniquely identifiable companions."""
    known_labels = RAW_COLOR_LABELS.values()
    unique = {}
    duplicate = set()
    for item in detections:
        label = item["label"]
        if label == watch["label"] or label not in known_labels or item["score"] < 0.65:
            continue
        if label in unique:
            duplicate.add(label)
        unique[label] = (item["cx"], item["cy"])
    for label in duplicate:
        del unique[label]

    if primary is not None:
        target = (primary["cx"], primary["cy"])
        watch["aux_single"] = (unique, target, now) if unique else None
        watch["aux_anchor"] = None
        if len(unique) == 2:
            labels = tuple(sorted(unique))
            first, second = (unique[label] for label in labels)
            if math.hypot(second[0] - first[0], second[1] - first[1]) >= 30.0:
                watch["aux_anchor"] = (labels, first, second, target, now)
        return None

    anchor = watch["aux_anchor"]
    if anchor is not None:
        labels, first, second, target, observed_at = anchor
        if now - observed_at < 1.9 and all(label in unique for label in labels):
            current_first, current_second = (unique[label] for label in labels)
            ax, ay = second[0] - first[0], second[1] - first[1]
            bx = current_second[0] - current_first[0]
            by = current_second[1] - current_first[1]
            length = math.hypot(ax, ay)
            current_length = math.hypot(bx, by)
            if 0.85 * length <= current_length <= 1.15 * length:
                # The companion vector gives the rotation independently of camera translation.
                denom = length * current_length
                cosine = (ax * bx + ay * by) / denom
                sine = (ax * by - ay * bx) / denom
                offset_x, offset_y = target[0] - first[0], target[1] - first[1]
                x = current_first[0] + cosine * offset_x - sine * offset_y
                y = current_first[1] + sine * offset_x + cosine * offset_y
                if math.hypot(x - target[0], y - target[1]) <= 145.0:
                    return x, y, RAW_FLAG_AUX_PREDICTION

    single = watch["aux_single"]
    if single is not None:
        observations, target, observed_at = single
        if now - observed_at < 0.4:
            for label, current in unique.items():
                if label in observations:
                    previous = observations[label]
                    dx, dy = current[0] - previous[0], current[1] - previous[1]
                    if math.hypot(dx, dy) <= 40.0:
                        return target[0] + dx, target[1] + dy, RAW_FLAG_AUX_SINGLE
    return None


def uart_send_raw(color, flags, dx, dy, du=0, dv=0, motion=False):
    """发送物料识别帧给 STM32。

    9 字节（原工程模式2，向后兼容）：
        [66][02][FLAGS][XH][XL][YH][YL][CHK][77]
    13 字节（带帧间运动量，本工程扩展）：
        [66][0C][FLAGS][XH][XL][YH][YL][UH][UL][VH][VL][CHK][77]

      FLAGS bit0=看到目标色 bit1=转盘静止 bit2=已对准
            bit3/4=辅助预测 bit5–7=请求目标（1–6 指定颜色，7 最近物料）
      dX/dY = 物块相对爪心基准的像素偏差（dX 右正, dY 下正）
      dU/dV = 物块中心相对上一帧的位移（像素/帧，16位补码）
              dU>0 向右移动，dV>0 向下移动
    """
    if _uart is None or not (color in RAW_COLOR_LABELS or (motion and color == RAW_NEAREST)):
        return False
    flags = (flags & RAW_STATUS_MASK) | (color << RAW_COLOR_SHIFT)
    dx &= 0xFFFF
    dy &= 0xFFFF
    if motion:
        du &= 0xFFFF
        dv &= 0xFFFF
        body = [RAW_TYPE_V, flags & 0xFF,
                (dx >> 8) & 0xFF, dx & 0xFF,
                (dy >> 8) & 0xFF, dy & 0xFF,
                (du >> 8) & 0xFF, du & 0xFF,
                (dv >> 8) & 0xFF, dv & 0xFF]
    else:
        body = [RAW_TYPE, flags & 0xFF,
                (dx >> 8) & 0xFF, dx & 0xFF, (dy >> 8) & 0xFF, dy & 0xFF]
    chk = sum(body) & 0xFF
    frame = bytes([FRAME_HEAD] + body + [chk, FRAME_TAIL])
    try:
        _uart.write(frame)
        return True
    except Exception:
        return False


def uart_send_ring(detections, width, height, ring):
    target = max((item for item in detections if item["label"] == RING_LABELS[ring - 1]),
                 key=lambda item: item["score"], default=None)
    dx = dy = 0
    if target is not None:
        # Use the measured hand-eye reference and the mode 3 half-resolution offsets.
        dx = round((target["cx"] * 640.0 / width - RAW_REF_X_640) / 2)
        dy = round((target["cy"] * 480.0 / height - RAW_REF_Y_640) / 2)
    found = int(target is not None)
    angle = 0
    flags = found
    if ring == 2:
        candidates = [item for item in detections if item["label"] in RING_LABELS]
        if candidates:
            flags |= 0x10
        if any(x0 <= 24 or y0 <= 24 or x1 >= width - 24 or y1 >= height - 24
               for x0, y0, x1, y1 in (item["observed_edges"] for item in candidates)):
            flags |= 0x08
        centers = [max((item for item in detections if item["label"] == label),
                       key=lambda item: item["score"], default=None)
                   for label in RING_LABELS]
        if len(candidates) == 3 and not all(centers):
            left, middle, right = sorted(candidates, key=lambda item: item["cx"])
            ab = middle["cx"] - left["cx"]
            bc = right["cx"] - middle["cx"]
            if (middle["label"] == "circle2" and min(ab, bc) >= width * 0.05
                    and max(ab, bc) <= 1.5 * min(ab, bc)
                    and abs(middle["cy"] - (left["cy"] + right["cy"]) / 2) <= height * 0.03):
                centers = [left, middle, right]
                target = middle
                dx = round((target["cx"] * 640.0 / width - RAW_REF_X_640) / 2)
                dy = round((target["cy"] * 480.0 / height - RAW_REF_Y_640) / 2)
                found = 1
                flags |= 1
        if all(center is not None for center in centers):
            flags |= 0x04
        angles = []
        for a, b in zip(centers, centers[1:]):
            if a is None or b is None:
                continue
            x = (b["cx"] - a["cx"]) * 640.0 / width
            y = (b["cy"] - a["cy"]) * 480.0 / height
            if abs(x) < 32.0:
                continue
            line = (math.degrees(math.atan2(y, x)) + 90.0) % 180.0 - 90.0
            if abs(line) <= 40.0:
                angles.append(line)
        if angles and max(angles) - min(angles) <= 5.0:
            flags |= 0x02
            angle = round(10 * sum(angles) / len(angles))
    body = [CMD_MODE_RING, flags, ring if found else 0,
            (dx >> 8) & 0xFF, dx & 0xFF,
            (dy >> 8) & 0xFF, dy & 0xFF, (angle >> 8) & 0xFF, angle & 0xFF]
    if _uart is not None:
        try:
            _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))
        except Exception:
            pass
    return target


def uart_send_ring_nearest(detections, width, height):
    """放料对中：在 circle1/2/3 中取圆心最靠近手眼标定基准的那个，不按编号挑选。"""
    target = min(
        (item for item in detections if item["label"] in RING_LABELS),
        key=lambda item: (
            (item["cx"] * 640.0 / width - RAW_REF_X_640) ** 2 +
            (item["cy"] * 480.0 / height - RAW_REF_Y_640) ** 2,
            -item["score"]),
        default=None)
    dx = dy = 0
    ring_id = 0
    if target is not None:
        ring_id = RING_LABELS.index(target["label"]) + 1
        dx = round((target["cx"] * 640.0 / width - RAW_REF_X_640) / 2)
        dy = round((target["cy"] * 480.0 / height - RAW_REF_Y_640) / 2)
    flags = int(target is not None)
    body = [CMD_MODE_RING_NEAREST, flags, ring_id,
            (dx >> 8) & 0xFF, dx & 0xFF,
            (dy >> 8) & 0xFF, dy & 0xFF, 0, 0]
    if _uart is not None:
        try:
            _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))
        except Exception:
            pass
    return target


def raw_select_target(watch, detections, now, rx, ry):
    candidates = [item for item in detections if item["label"] == watch["label"]]
    best = min((item for item in candidates if item["score"] >= MATERIAL_MIN_SCORE),
               key=lambda item: math.hypot(item["cx"] - rx, item["cy"] - ry), default=None)
    if best is not None:
        watch.update(trusted=(best, now), weak=None)
        return best

    trusted = watch.get("trusted")
    if not trusted or now - trusted[1] > OCCLUDED_MAX_AGE:
        watch["weak"] = None
        return None
    prior, observed = trusted
    radius = max(18.0, min(55.0, 0.7 * max(prior["w"], prior["h"])))
    nearby = [item for item in candidates
              if item["score"] >= OCCLUDED_MIN_SCORE and
              0.12 <= item["w"] * item["h"] / (prior["w"] * prior["h"]) <= 1.5 and
              math.hypot(item["cx"] - prior["cx"], item["cy"] - prior["cy"]) <= radius]
    if not nearby:
        watch["weak"] = None
        return None
    weak = max(nearby, key=lambda item: item["score"])
    prev = watch.get("weak")
    watch["weak"] = (weak["cx"], weak["cy"], now)
    if not prev or now - prev[2] > 0.18 or math.hypot(weak["cx"] - prev[0], weak["cy"] - prev[1]) > 25:
        return None
    # A partial box can be biased toward the exposed edge.
    return dict(weak, cx=round(0.65 * prior["cx"] + 0.35 * weak["cx"]),
                cy=round(0.65 * prior["cy"] + 0.35 * weak["cy"]))


def recover_cropped_target(detector, labels, frame, watch, now):
    """Run one zoomed view at a time when the full image misses the target."""
    if not watch["label"] or now > watch["until"] or now - watch.get("crop_at", 0.0) < 0.10:
        return None
    watch["crop_at"] = now
    h, w = frame.shape[:2]
    cw, ch = round(w * 0.60), round(h * 0.60)
    index = watch.get("crop_index", 0)
    origins = ((0.20, 0.375), (0.20, 0.31), (0.40, 0.31), (0.0, 0.31))
    xin, yin = origins[index]
    x0, y0 = round(w * xin), round(h * yin)
    crop = frame[y0:y0 + ch, x0:x0 + cw]
    candidate = None
    for box in yolo_detections(detector, labels, crop):
        if box["label"] != watch["label"]:
            continue
        if min(box["x"], box["y"], cw - box["x"] - box["w"],
               ch - box["y"] - box["h"]) < 4:
            continue
        box = dict(box, x=box["x"] + x0, y=box["y"] + y0,
                   cx=box["cx"] + x0, cy=box["cy"] + y0)
        # Require surrounding neutral turntable pixels to reject the red table edge.
        pad = max(12, round(0.35 * max(box["w"], box["h"])))
        outer = frame[max(0, box["y"] - pad):box["y"] + box["h"] + pad:3,
                      max(0, box["x"] - pad):box["x"] + box["w"] + pad:3]
        levels = outer.astype(np.int16)
        neutral = (np.min(levels, axis=2) > 112) & (np.ptp(levels, axis=2) < 35)
        if np.mean(neutral) < 0.20:
            continue
        if candidate is None or box["score"] > candidate["score"]:
            candidate = box
    if candidate is None:
        watch.update(crop_index=(index + 1) % len(origins), crop_candidate=None)
        return None
    prev = watch.get("crop_candidate")
    watch["crop_candidate"] = (candidate["cx"], candidate["cy"], now)
    if prev and now - prev[2] <= 0.35 and math.hypot(candidate["cx"] - prev[0], candidate["cy"] - prev[1]) <= 30:
        return candidate
    return None


def raw_send_nearest(detections, width, height):
    def offsets(item):
        return (item["cx"] * 640.0 / width - RAW_REF_X_640,
                item["cy"] * 480.0 / height - RAW_REF_Y_640)

    target = min((item for item in detections
                  if item["label"] in MATERIAL_LABELS and item["score"] >= MATERIAL_MIN_SCORE),
                 key=lambda item: math.hypot(*offsets(item)), default=None)
    if target is None:
        uart_send_raw(RAW_NEAREST, 0, 0, 0, motion=True)
    else:
        dx, dy = offsets(target)
        uart_send_raw(RAW_NEAREST, RAW_FLAG_FOUND, round(dx), round(dy), motion=True)
    return target


def raw_watch_send(watch, detections, width, height, now):
    if not watch["color"] or now > watch["until"]:
        return None
    rx = RAW_REF_X_640 * width / 640.0
    ry = RAW_REF_Y_640 * height / 480.0
    color, motion = watch["color"], watch["motion"]
    best = raw_select_target(watch, detections, now, rx, ry)
    aux = raw_aux_position(watch, detections,
                           best if best and best["score"] >= MATERIAL_MIN_SCORE else None, now)
    if best is None:
        watch.update(last_cx=None, last_cy=None, du=0.0, dv=0.0)
        if aux is not None and motion:
            x, y, flags = aux
            uart_send_raw(color, flags, int(round(x - rx)), int(round(y - ry)),
                          motion=True)
        else:
            uart_send_raw(color, 0, 0, 0, motion=motion)
        return None

    dx, dy = int(round(best["cx"] - rx)), int(round(best["cy"] - ry))
    flags = RAW_FLAG_FOUND | RAW_FLAG_STATIC
    if best["score"] >= MATERIAL_MIN_SCORE and abs(dx) <= 4 and abs(dy) <= 4:
        flags |= RAW_FLAG_ALIGNED
    du = dv = 0.0
    if watch["last_cx"] is not None:
        du = 0.6 * (best["cx"] - watch["last_cx"]) + 0.4 * watch["du"]
        dv = 0.6 * (best["cy"] - watch["last_cy"]) + 0.4 * watch["dv"]
    watch.update(last_cx=best["cx"], last_cy=best["cy"], du=du, dv=dv)
    uart_send_raw(color, flags, dx, dy, int(round(du)), int(round(dv)), motion=motion)
    return best


def stage3_send(watch, detections, frame, captured, mode):
    now = pytime.monotonic()
    if not watch["color"] or now > watch["until"]:
        return None, []
    height, width = frame.shape[:2]
    candidates = [item for item in detections if item["label"] in MATERIAL_LABELS and
                  item["score"] >= MATERIAL_MIN_SCORE]
    target = min((item for item in candidates if item["label"] == watch["label"]),
                 key=lambda item: (item["cx"] * 640.0 / width - RAW_REF_X_640) ** 2 +
                                  (item["cy"] * 480.0 / height - RAW_REF_Y_640) ** 2,
                 default=None)
    dx = dy = 0
    if target is not None:
        x0, y0, x1, y1 = target["observed_edges"]
        dx = round((x0 + x1) * 320.0 / width - RAW_REF_X_640) & 0xFFFF
        dy = round((y0 + y1) * 240.0 / height - RAW_REF_Y_640) & 0xFFFF
    gyro_ok, rate = read_camera_gyro()
    flags = (watch["color"] << 5) | int(target is not None) | (gyro_ok << 1)
    body = [CMD_STAGE3, flags, dx >> 8, dx & 0xFF, dy >> 8, dy & 0xFF,
            rate >> 8, rate & 0xFF]
    objects = []
    if mode == CMD_STAGE3_OBJECTS:
        colors = {label: index for index, label in RAW_COLOR_LABELS.items()}
        ordered = ([target] if target is not None else []) + sorted(
            (item for item in candidates if item is not target), key=lambda item: -item["score"])
        distinct = {}
        for item in ordered:
            distinct.setdefault(item["label"], item)
        ordered = list(distinct.values())
        body = [mode, flags, rate >> 8, rate & 0xFF, 0, 0, min(3, len(ordered))]
        for item in ordered[:3]:
            x0, y0, x1, y1 = item["observed_edges"]
            x = round((x0 + x1) * 320.0 / width - RAW_REF_X_640)
            y = round((y0 + y1) * 240.0 / height - RAW_REF_Y_640)
            # Clipped boxes are still valid direct detections. Exclude them from
            # circle geometry because their center and apparent scale are biased.
            size = 0 if x0 <= 2 or y0 <= 2 or x1 >= width - 2 or y1 >= height - 2 else min(
                255, round(min((x1 - x0) * 640.0 / width, (y1 - y0) * 480.0 / height)))
            color = colors[item["label"]]
            objects.append((color, x, y, size))
            body.extend((color, (x >> 8) & 255, x & 255, (y >> 8) & 255, y & 255, size))
        body.extend([0] * (6 * (3 - len(objects))))
    if mode == CMD_STAGE3_OBJECTS:
        age = min(65535, round(1000 * (pytime.monotonic() - captured)))
        body[4], body[5] = age >> 8, age & 255
    if _uart is not None:
        try:
            _uart.write(bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL]))
        except Exception:
            pass
    return target, objects


# ===== 仿真主循环（车不上电时台架联调）=====
# 不打开相机，直接对 STM32 的命令给出合成响应：
#   MODE_QR(0x01)      -> 1.5 秒后回任务码 156+123+516+231
#   VIS_RAW(0x02)      -> 回一串模式2帧，偏差从大到小收敛到 0
SIM_MODE = False
SIM_TASK_CODE = [1, 5, 6, 1, 2, 3, 5, 1, 6, 2, 3, 1]


def sim_loop():
    """仿真：不开相机，用合成数据响应 STM32。"""
    print("=" * 56)
    print("*** MaixCAM2 仿真模式：不打开相机，合成数据响应 STM32 ***")
    print("    扫码请求 -> 回任务码 156+123+516+231")
    print("    模式2请求 -> 回偏差收敛的模式2帧")
    print("=" * 56)

    active = None
    frame_index = 0
    while not app.need_exit():
        uart_camera_ready_tick()
        command = uart_poll_command()
        if command is not None:
            mode, color = command
            if mode == CMD_MODE_QR:
                active = None
                print("[SIM] 收到扫码请求 -> 1.5s 后回任务码")
                pytime.sleep(1.5)
                for _ in range(5):
                    uart_send_qr(SIM_TASK_CODE)
                    pytime.sleep(0.06)
                print("[SIM] 任务码已回传: 156+123+516+231")
            elif ((mode in (RAW_TYPE, RAW_TYPE_V) and color in RAW_COLOR_LABELS) or
                  (mode == RAW_TYPE_V and color == RAW_NEAREST)):
                if active is None or active[1] != color:
                    frame_index = 0
                    print("[SIM] 收到原料区识别请求 color=%d" % color)
                active = command
            else:
                active = None

        if active is not None:
            mode, color = active
            dx = int(18 * (1.0 - frame_index / 8.0)) if frame_index < 8 else 0
            dy = int(-10 * (1.0 - frame_index / 8.0)) if frame_index < 8 else 0
            flags = RAW_FLAG_FOUND
            if frame_index >= 3:
                flags |= RAW_FLAG_STATIC
            if abs(dx) <= 4 and abs(dy) <= 4:
                flags |= RAW_FLAG_ALIGNED
            uart_send_raw(color, flags, dx, dy, motion=mode == RAW_TYPE_V)
            frame_index = min(frame_index + 1, 8)

        pytime.sleep(0.04)


def uart_scan_reset(dx, dy, chunk=100):
    """
    发复位指令：让小车相对当前位置移动 (dx,dy) 回到扫描起点。
    dx,dy: 相对位移(mm)，是"回到起点"需要走的量。

    注意 int8 只能装 ±127，位移较大时分多段发送，每段不超过 chunk(默认100mm)，
    否则会被截断成错误值、回不到原位。
    """
    if _uart is None:
        return False

    dx = int(dx)
    dy = int(dy)
    ok = True

    while dx != 0 or dy != 0:
        sx = max(-chunk, min(chunk, dx))
        sy = max(-chunk, min(chunk, dy))
        dx -= sx
        dy -= sy

        body = [RESET_TYPE, sx & 0xFF, sy & 0xFF, 0]
        chk = sum(body) & 0xFF
        frame = bytes([FRAME_HEAD] + body + [chk, FRAME_TAIL])
        try:
            _uart.write(frame)
        except Exception as exc:
            print("      [复位] 发送失败:", exc)
            return False

        # 给底盘执行这段位移的时间（按 30mm/s 保守估算，加 0.2s 余量）
        pytime.sleep(max(abs(sx), abs(sy)) / 30.0 + 0.2)

    print("      [复位] 已回到扫描起点")
    return ok


def light_init():
    """初始化板载补光灯（B25/PWM6），默认关闭。失败不影响主流程。"""
    global _light
    if not AUTO_LIGHT:
        return None
    try:
        from maix import pwm, pinmap
        pinmap.set_pin_function("B25", "PWM6")   # cam_light_io=B25
        _pwm = pwm.PWM(6, 10000, 0)              # 10kHz，占空比0=关
        _light = {"pwm": _pwm, "duty": 0.0}
        print("      板载补光灯就绪（PWM6/B25，自动模式）")
    except Exception as exc:
        print("      补光灯不可用（忽略）:", exc)
        _light = None
    return _light


def light_adjust(img):
    """
    根据画面亮度自动调节补光灯（PWM 占空比）。
      - 画面偏暗 → 提高占空比
      - 画面过亮（反光/过曝）→ 降低占空比
    """
    if _light is None:
        return
    try:
        arr = image.image2cv(img, ensure_bgr=False, copy=False)
        mean = float(arr.mean())
    except Exception:
        try:
            g = img.to_format(image.Format.FMT_GRAYSCALE)
            arr = image.image2cv(g, ensure_bgr=False, copy=False)
            mean = float(arr.mean())
        except Exception:
            return

    try:
        cur = _light["duty"]
        if mean < LIGHT_TARGET_MEAN - 25:
            new = min(LIGHT_DUTY_MAX, cur + 8)        # 偏暗→加亮
        elif mean > LIGHT_TARGET_MEAN + 25:
            new = max(0.0, cur - 8)                   # 过亮(反光)→减亮
        else:
            new = cur
        if abs(new - cur) >= 3:
            _light["pwm"].duty(new)
            _light["duty"] = new
            print("      [补光] 亮度=%.0f → duty=%.0f%%" % (mean, new))
    except Exception:
        pass


def light_off():
    if _light is not None:
        try:
            _light["pwm"].duty(0)
            _light["duty"] = 0.0
        except Exception:
            pass


def show_qr_unavailable(disp, stream):
    """板载相机不可用时刷一张明确的提示画面。

    背景：若只是停在 USB 摄像头的最后一帧，屏幕上还是"物料识别画面"，
    现场会误判成"MaixCAM2 没跳到扫码状态"。这里画一张带文字的提示图，
    同时推给图传，屏幕上立刻能看出是相机问题而不是流程没触发。
    """
    try:
        w, h = 640, 480
        if disp is not None:
            w, h = disp.width(), disp.height()
        tip = image.Image(w, h, image.Format.FMT_RGB888, bg=image.COLOR_BLACK)
        tip.draw_string(20, 40, "QR MODE", image.COLOR_YELLOW, scale=2.0)
        tip.draw_string(20, 120, "BOARD CAM FAILED", image.COLOR_RED, scale=1.4)
        tip.draw_string(20, 190, "check MIPI camera", image.COLOR_WHITE, scale=1.0)
        if disp is not None:
            disp.show(tip)
        if stream is not None:
            stream.write(tip.to_format(image.Format.FMT_JPEG).to_bytes())
    except Exception as exc:
        print("      提示画面绘制失败:", exc)


def open_qr_camera():
    """打开板载摄像头用于扫码，从低分辨率开始（快），并设置手动曝光压制反光。

    关键：camera.Camera() 构造成功不代表能真正取到帧。
    之前只判断构造是否抛异常，导致板载相机实际打不开时，
    屏幕一直停留在 USB 摄像头的最后一帧，看起来像"没跳到扫码状态"。
    所以这里必须真正 read() 几帧验证，出不了图就换分辨率/返回 None。
    """
    from maix import camera
    for w, h in QR_RESOLUTIONS:
        uart_camera_ready_tick()
        if app.need_exit():
            return None
        try:
            cam = camera.Camera(w, h)
        except Exception as exc:
            print("      扫码相机 %dx%d 打开失败: %s" % (w, h, exc))
            continue

        # 真正读几帧验证：能构造 != 能出图
        got = False
        for _ in range(QR_WARMUP_FRAMES):
            uart_camera_ready_tick()
            if app.need_exit():
                break
            frame = cam.read(block=True, block_ms=300)
            if frame is not None and frame.width() > 0:
                got = True
        if not got:
            print("      扫码相机 %dx%d 打开后取不到图像，换下一档" % (w, h))
            try:
                cam.close()
            except Exception:
                pass
            continue

        # 手动曝光：降低曝光值可压制靶子纸反光造成的高光过曝
        if QR_EXPOSURE_US > 0:
            try:
                cam.exposure(QR_EXPOSURE_US)
                print("      扫码相机: %dx%d 曝光=%dus（手动，压制反光）"
                      % (w, h, QR_EXPOSURE_US))
            except Exception as exc:
                print("      扫码相机: %dx%d（曝光设置失败，用自动: %s）" % (w, h, exc))
        else:
            print("      扫码相机: %dx%d（自动曝光）" % (w, h))
        return cam
    print("      板载摄像头全部分辨率都不可用")
    return None


def _qr_try_detect(img, level=0):
    """
    二维码检测，按 level 分级处理：
      level 0 - 快速：原图直接识别（640x480 下很快）
      level 1 - 二值化：灰度+binary，压制反光灰阶
      level 2 - 灰度：仅灰度化
    返回 (payload, qr_obj) 或 (None, None)。
    注意：不再用"放大2倍"，那是帧率低的元凶。
    """
    # level 0：原图直接识别（最快）
    if level <= 0:
        try:
            qrs = img.find_qrcodes()
            if qrs:
                return qrs[0].payload(), qrs[0]
        except Exception:
            pass
        return None, None

    # level 1：抗反光多策略（反光严重时启用）
    if level == 1:
        # 策略a：灰度图（find_qrcodes 内部自带 Otsu 二值化，对反光有一定抑制）
        try:
            g = img.to_format(image.Format.FMT_GRAYSCALE)
            qrs = g.find_qrcodes()
            if qrs:
                return qrs[0].payload(), qrs[0]
        except Exception:
            pass
        # 策略b：显式二值化后再识别（阈值 128，亮区白/暗区黑）
        try:
            g = img.to_format(image.Format.FMT_GRAYSCALE)
            bw = g.binary([[128, 255]], invert=False, copy=True)
            qrs = bw.find_qrcodes()
            if qrs:
                return qrs[0].payload(), qrs[0]
        except Exception:
            pass
        return None, None

    return None, None


def _qr_multi_exposure_detect(cam):
    """
    多曝光兜底：依次用不同曝光值拍帧识别。
    塑封膜反光在不同曝光下表现不同——短曝光高光不过曝，
    往往能露出被亮斑覆盖的二维码。任一曝光识别成功即返回。
    返回 (payload, qr_obj, frame) 或 (None, None, None)。
    """
    if not MULTI_EXPOSURE_ENABLE or cam is None:
        return None, None, None
    orig = None
    try:
        orig = cam.exposure()      # 记住原曝光
    except Exception:
        pass
    try:
        for ev in MULTI_EXPOSURES:
            uart_camera_ready_tick()
            if app.need_exit():
                return None, None, None
            try:
                cam.exposure(int(ev))
                pytime.sleep(0.06)     # 等曝光生效+ISP稳定
                img = cam.read()
                if img is None:
                    continue
                # 先用快速识别，再试二值化
                payload, qr = _qr_try_detect(img, level=0)
                if not payload:
                    payload, qr = _qr_try_detect(img, level=1)
                if payload:
                    print("      [多曝光] 曝光 %dus 识别成功" % ev)
                    return payload, qr, img
            except Exception:
                continue
    finally:
        # 恢复原曝光
        if orig is not None:
            try:
                cam.exposure(int(orig))
            except Exception:
                pass
    return None, None, None


def qr_center_align(cam_qr, disp, stream, timeout_s=12.0, on_result=None):
    """
    扫码前的视觉对中 + 同步扫码：把二维码移动到画面正中央。

    背景：车可能没能精确到达扫码任务点，码会偏在画面一侧。
    直接在偏的位置开始大幅扫描容易把码扫出视野，所以先小步对准。
    对齐过程中【同时持续解码】——码本来就看得清时，不必等对齐完，
    直接就能拿到任务码。

    做法（闭环）：
      1. 每帧找码并尝试解码；解出有效任务码 → 立刻停、回起点、返回
      2. 否则算码中心与画面中心的像素偏差 (dx, dy)
      3. 偏差 > CENTER_TOL_PX 时，按比例换算成低速平移指令发给 STM32
         小步逼近（CENTER_STEP_T = 0.3s一次），避免冲过头
      4. 偏差进入容差 → 返回 True（已对中，交给后续扫描）
      5. 一直找不到码 → 返回 False，交给后续扫描

    dx>0 码偏画面右侧 → 车右移 → vy 取负（vy正=车左移）
    dy>0 码偏画面下方 → 车后退 → vx 取负（vx正=前进）

    返回 (digits, aligned)：
      digits 非 None = 对中过程中已读到任务码（应直接结束扫码）
      aligned=True  = 已把码摆到中央，可以开始扫描
      aligned=False = 没找到码/放弃，交给普通扫描流程
    """
    if not ENABLE_CENTER_ALIGN:
        return None, False

    print("      [对中] 检查二维码是否在画面中央（对中同时解码）...")
    t0 = pytime.monotonic()
    cand = None
    cand_cnt = 0

    for _ in range(CENTER_MAX_ITERS):
        uart_camera_ready_tick()
        if pytime.monotonic() - t0 > timeout_s:
            print("      [对中] 超时，转普通扫描")
            return None, False

        img = cam_qr.read()
        if img is None:
            pytime.sleep(0.01)
            continue

        payload, qr = _qr_try_detect(img, level=0)
        if qr is None:
            payload, qr = _qr_try_detect(img, level=1)

        # ---- 对齐过程中同步解码：连续2帧相同任务码即认定成功 ----
        digits = parse_task_code(payload) if payload else None
        if digits:
            if digits == cand:
                cand_cnt += 1
            else:
                cand = digits
                cand_cnt = 1
            if cand_cnt >= 2:
                print("      [对中] 对中过程已读到任务码: %s"
                      % "".join(map(str, digits)))
                uart_scan_stop()
                # 对中已经移动过的话，这里由调用方统一回起点
                return digits, True
        else:
            cand_cnt = 0

        if qr is None:
            print("      [对中] 视野内未找到二维码，转普通扫描")
            return None, False

        w, h = img.width(), img.height()
        cx_img, cy_img = w // 2, h // 2
        try:
            qcx = qr.x() + qr.w() // 2
            qcy = qr.y() + qr.h() // 2
        except Exception:
            return None, False

        err_x = qcx - cx_img     # >0 码偏右
        err_y = qcy - cy_img     # >0 码偏下

        # 画面显示：中心十字 + 码中心连线
        try:
            img.draw_line(cx_img - 20, cy_img, cx_img + 20, cy_img,
                          image.COLOR_RED, 1)
            img.draw_line(cx_img, cy_img - 20, cx_img, cy_img + 20,
                          image.COLOR_RED, 1)
            img.draw_line(cx_img, cy_img, qcx, qcy, image.COLOR_GREEN, 2)
            img.draw_rect(qr.x(), qr.y(), qr.w(), qr.h(), image.COLOR_GREEN, 2)
        except Exception:
            pass

        if disp is not None:
            try:
                if (w, h) != (disp.width(), disp.height()):
                    disp.show(img.resize(disp.width(), disp.height()))
                else:
                    disp.show(img)
            except Exception:
                pass
        if stream is not None:
            try:
                stream.write(img.to_format(image.Format.FMT_JPEG).to_bytes())
            except Exception:
                pass

        if abs(err_x) <= CENTER_TOL_PX and abs(err_y) <= CENTER_TOL_PX:
            print("      [对中] 已居中（偏差 x=%+d y=%+d px）" % (err_x, err_y))
            uart_scan_stop()
            return None, True

        # 按比例换算速度：码偏右(err_x>0) → 车右移 → vy<0
        vy = -CENTER_KP * err_x
        vx = -CENTER_KP * err_y

        def _clamp(v):
            if v > CENTER_VMAX:
                v = CENTER_VMAX
            elif v < -CENTER_VMAX:
                v = -CENTER_VMAX
            if 0.0 < v < CENTER_VMIN:
                v = CENTER_VMIN
            elif -CENTER_VMIN < v < 0.0:
                v = -CENTER_VMIN
            return v

        vx = _clamp(vx)
        vy = _clamp(vy)

        # 单轴死区：该轴已进入容差就不用动
        if abs(err_y) <= CENTER_TOL_PX:
            vx = 0.0
        if abs(err_x) <= CENTER_TOL_PX:
            vy = 0.0

        print("      [对中] 偏差 x=%+d y=%+d px → vx=%+.0f vy=%+.0f mm/s"
              % (err_x, err_y, vx, vy))
        uart_send_scan(int(vx), int(vy), CENTER_STEP_T)

        pytime.sleep(CENTER_STEP_T * 0.1 + CENTER_SETTLE_S)

    print("      [对中] 达到迭代上限，转普通扫描")
    uart_scan_stop()
    return None, False


def qr_scan_loop(cam_qr, disp, stream, on_result=None, timeout_s=60,
                 enable_move=True, still_s=4.0):
    """
    扫码循环（视觉对中 → 静止扫描 → 前后左右走镜扫描 → 多曝光兜底）：

    策略：
      0. 先做视觉对中：码不在画面中央就先小步挪过去；
         对中过程同步解码，码本来清晰时可直接拿到任务码
      1. 对中完成后每帧分级识别（原图 → 灰度 → 二值化）
      2. 连续失败 → 触发多曝光兜底（短/中/长曝光各拍一帧）
      3. 静止扫 still_s 秒仍失败 → 前后左右平移往复，全程持续扫码
         （方向顺序：前进→后退→左移→右移，四个方向都覆盖）
      4. 扫到码 → 立即停止 + 复位回起点 + 投屏任务码
    """
    print("      扫码模式（开镜扫描）：对准二维码 ...（最多 %d 秒）"
          % timeout_s)
    t0 = pytime.monotonic()
    cand = None
    cand_cnt = 0
    fail_streak = 0
    last_show = 0.0
    last_light = 0.0
    scan_step = 0          # 当前扫描步序号
    still_start = pytime.monotonic()   # 本轮静止扫描起点
    scan_phase = 0         # 0=先静止扫 still_s 秒；1=前后左右往复
    move_end = 0.0         # 当前这段移动的结束时刻
    last_multi = 0.0       # 上次多曝光尝试时刻（限速）

    # ===== 步骤0：视觉对中 =====
    # 车可能没精确到点，码偏在画面一侧。先小步把码挪到中央，
    # 避免一上来大幅扫描就把码扫出视野。对中过程同步解码，
    # 若码本来清晰可见，这里就能直接拿到任务码。
    if enable_move and ENABLE_CENTER_ALIGN:
        early_digits, _aligned = qr_center_align(
            cam_qr, disp, stream, timeout_s=12.0)
        if early_digits:
            # 对中过程中已读到任务码：直接结束，回起点在下面统一处理
            print("      对中阶段即扫码成功: %s"
                  % "".join(map(str, early_digits)))
            uart_scan_stop()
            for _ in range(5):
                if on_result is not None:
                    on_result(early_digits)
                pytime.sleep(0.06)
            return early_digits

    still_start = pytime.monotonic()   # 重新计时：对中耗时不计入静止扫描

    while not app.need_exit():
        uart_camera_ready_tick()
        if pytime.monotonic() - t0 > timeout_s:
            print("      扫码超时，未识别到有效二维码")
            # 退出前必须停掉移动：否则 STM32 会继续执行最后一条移动指令，
            # 车会在后面的任务点里一直缓慢移动。
            uart_scan_stop()
            return None

        img = cam_qr.read()
        if img is None:
            pytime.sleep(0.01)
            continue

        now = pytime.monotonic()

        # 自动补光
        if AUTO_LIGHT and (now - last_light) >= 0.3:
            last_light = now
            light_adjust(img)

        # 分级识别
        level = 1 if fail_streak >= 8 else 0
        payload, qr = _qr_try_detect(img, level=level)

        # 多曝光兜底：连续失败 20 帧（约1秒）触发一次，换不同曝光再试
        if not payload and MULTI_EXPOSURE_ENABLE and fail_streak >= 20 \
                and (now - last_multi) >= 1.5:
            last_multi = now
            mp, mq, mimg = _qr_multi_exposure_detect(cam_qr)
            if mp:
                payload, qr = mp, mq
                if mimg is not None:
                    img = mimg

        digits = parse_task_code(payload) if payload else None

        if digits:
            fail_streak = 0
            if digits == cand:
                cand_cnt += 1
            else:
                cand = digits
                cand_cnt = 1
            if cand_cnt >= 2:
                print("      扫码成功: %s -> %s（连续%d帧，level=%d，扫描步%d）"
                      % ("".join(map(str, digits)), digits, cand_cnt,
                         level, scan_step))
                if qr is not None:
                    try:
                        img.draw_rect(qr.x(), qr.y(), qr.w(), qr.h(),
                                      image.COLOR_GREEN, 3)
                    except Exception:
                        pass
                # 扫到码：先停小车，再投任务码。
                # 不再发"复位回起点"指令：按新流程，扫到码后车直接去下一个任务点，
                # 回原工作点等待反而会耽误时间。
                uart_scan_stop()
                for _ in range(5):
                    if on_result is not None:
                        on_result(digits)
                    pytime.sleep(0.06)
                return digits
        else:
            fail_streak += 1
            cand_cnt = 0
            if _light is not None and _light["duty"] < LIGHT_DUTY_MIN:
                try:
                    _light["pwm"].duty(LIGHT_DUTY_MIN)
                    _light["duty"] = LIGHT_DUTY_MIN
                except Exception:
                    pass

        # 静止扫码失败后分段向前移，保持航向并持续扫码。
        if enable_move:
            if scan_phase == 0:
                if (now - still_start) >= still_s:
                    scan_phase = 1
                    move_end = now          # 立即开始第一段移动
                    print("      [扫描] 静止扫描无果，开始前移")
            else:
                # 上一段移动已结束 → 立即发下一段（不停顿）
                if now >= move_end and not digits and scan_step < QR_SEARCH_MAX_STEPS:
                    vx, vy, duration = QR_SEARCH_FORWARD_VX, 0, SCAN_STEP_T
                    uart_send_scan(vx, vy, duration)
                    seg = duration * 0.1
                    print("      [扫描] %s %dmm/s×%dms（移动中持续扫码）"
                          % ("前进", abs(vx), duration * 100))
                    scan_step += 1
                    # 本段移动时长结束后立即进入下一段
                    move_end = now + seg

        # 显示与图传
        if now - last_show >= 0.1:
            last_show = now
            # 画瞄准网格辅助观察（开镜感）
            try:
                w, h = img.width(), img.height()
                cx, cy = w // 2, h // 2
                img.draw_line(cx - 20, cy, cx + 20, cy, image.COLOR_RED, 1)
                img.draw_line(cx, cy - 20, cx, cy + 20, image.COLOR_RED, 1)
            except Exception:
                pass
            if disp is not None:
                try:
                    if (img.width(), img.height()) != (disp.width(), disp.height()):
                        disp.show(img.resize(disp.width(), disp.height()))
                    else:
                        disp.show(img)
                except Exception:
                    pass
            if stream is not None:
                try:
                    stream.write(img.to_format(image.Format.FMT_JPEG).to_bytes())
                except Exception:
                    pass

    return None


def is_usb_video_device(device_path):
    name = device_path.split("/")[-1]
    try:
        link = os.path.realpath("/sys/class/video4linux/" + name + "/device").lower()
        if any(k in link for k in ("usb", "uvc", "xhci", "dwc3")):
            return True
        name_file = "/sys/class/video4linux/" + name + "/name"
        if os.path.exists(name_file):
            with open(name_file) as f:
                dname = f.read().strip().lower()
            if any(k in dname for k in ("usb", "uvc", "camera")):
                return True
    except Exception:
        pass
    return False


def list_video_devices():
    devices = ["/dev/" + n for n in os.listdir("/dev") if n.startswith("video")]

    def num(p):
        d = "".join(c for c in p if c.isdigit())
        return int(d) if d else 0

    devices.sort(key=num)
    usb = [p for p in devices if is_usb_video_device(p)]
    return usb if usb else devices


def try_open_video_device(path):
    if app.need_exit():
        return None
    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    pytime.sleep(0.3)
    frame = None
    for _ in range(5):
        uart_camera_ready_tick()
        if app.need_exit():
            cap.release()
            return None
        ret, f = cap.read()
        if ret and f is not None:
            frame = f
    if app.need_exit() or frame is None or float(frame.mean()) < 5.0:
        cap.release()
        return None
    return cap


def open_usb_camera(wait_seconds=10):
    switch_usb_to_host()
    waited = 0
    tick = 0
    while waited < wait_seconds:
        uart_camera_ready_tick()
        if app.need_exit():
            break
        for dev in ([USB_DEVICE_PATH] if USB_DEVICE_PATH else list_video_devices()):
            if os.path.exists(dev):
                cap = try_open_video_device(dev)
                if cap is not None:
                    return cap, dev
        pytime.sleep(0.5)
        waited += 0.5
        tick += 1
        if tick % 20 == 0:
            print("      等待摄像头... %ds | /dev/video=%s" % (int(waited), list_video_devices()))
    return None, None


STREAM_HTML = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>MaixCAM2 YOLO 图传</title></head>
<body style="margin:0;background:#111;text-align:center">
<h3 style="color:#ddd;font-family:sans-serif">MaixCAM2 · USB摄像头 YOLO 识别图传</h3>
<img src="/stream" alt="stream" style="max-width:100%">
</body></html>"""


def to_jpeg(img):
    try:
        return img.to_jpeg()
    except AttributeError:
        return img.to_format(image.Format.FMT_JPEG)


def push_frame(stream, frame):
    img = image.cv2image(frame, bgr=True, copy=True)
    try:
        stream.write(to_jpeg(img))
    except Exception:
        stream.write(img)


def main():
    cap = None
    stream = None
    qr_cam = None
    usb_role_before_app = None
    try:
        try:
            with open(USB_ROLE_PATH) as role:
                usb_role_before_app = role.read().strip()
        except OSError:
            pass
        try:
            switch_usb_to_host()
        except Exception as exc:
            print("      切HOST失败（可忽略）:", exc)

        print("[1/3] 启动 WiFi 图传 ...")
        stream = http.JpegStreamer(port=8000)
        stream.set_html(STREAM_HTML)
        print("      纯净画面: http://{}:8000/stream".format(stream.host()))
        print("      start ->", stream.start())

        # 初始化显示（失败不致命，降级为纯图传，避免闪退回菜单）
        try:
            disp = display.Display()
            print("      本地显示: 可用")
        except Exception as exc:
            print("      本地显示不可用（仅图传）:", exc)
            disp = None

        # ===== 纯采集模式：只推原图，跳过YOLO/扫码，画面干净帧率高 =====
        if os.path.exists(CAPTURE_FLAG):
            print("[纯采集模式] 已启用（存在 %s）" % CAPTURE_FLAG)
            print("              只推纯原图，无识别框、无扫码流程")
            while not app.need_exit():
                if cap is None:
                    cap, dev = open_usb_camera(wait_seconds=3)
                    if cap is not None:
                        print("              摄像头已连接:", dev)
                    else:
                        pytime.sleep(0.2)
                        continue
                ret, frame = cap.read()
                if not ret or frame is None:
                    pytime.sleep(0.02)
                    continue
                # 本地显示原图
                if disp is not None:
                    try:
                        disp.show(image.cv2image(frame, bgr=True))
                    except Exception:
                        pass
                # 推纯原图（无框）
                push_frame(stream, frame)
            # 不会走到这里
            return

        print("[2/3] 加载 YOLO 模型 ...")
        detector, labels = load_detector()

        print("[3/3] 初始化 UART（扫码结果发给STM32）...")
        uart_init()
        light_init()   # 板载补光灯（扫码时自动调节）
        # YOLO loading and both UARTs are complete; the STM32 can now send safely.
        uart_camera_ready_tick()

        # ===== 自动扫码流程参数 =====
        # 流程：上电 → 先正常识别物料 AUTO_QR_DELAY_S 秒 → 切扫码
        AUTO_QR_ENABLE = False      # 关闭定时自动扫码，改为 STM32 命令驱动（原工程流程）
        AUTO_QR_DELAY_S = 10        # 上电后先识别物料多久，再开始扫码
        auto_qr_deadline = (pytime.monotonic() + AUTO_QR_DELAY_S) if AUTO_QR_ENABLE else None
        auto_qr_done = not AUTO_QR_ENABLE
        if AUTO_QR_ENABLE:
            print("      上电先识别物料 %d 秒，之后自动切扫码" % AUTO_QR_DELAY_S)

        print("      识别循环启动；等待摄像头...")

        fps = 0.0
        fps_last = pytime.monotonic()
        frame_count = 0
        stream_tick = 0
        fails = 0
        # 等待摄像头时的占位画面（避免黑屏）；display 不可用时跳过
        idle = None
        if disp is not None:
            try:
                idle = image.Image(disp.width(), disp.height(), image.Format.FMT_RGB888, bg=image.COLOR_BLACK)
                idle.draw_string(20, 20, "Waiting for USB camera...", image.COLOR_WHITE, scale=1.6)
            except Exception:
                idle = None

        # ★ 仿真模式：车不上电时不开相机，直接用合成数据响应 STM32
        if SIM_MODE:
            sim_loop()
            return

        ring_watch = 0
        ring_nearest = False
        material_nearest = False
        stage3_mode = 0
        box_filter = DetectionBoxFilter()
        while not app.need_exit():
            uart_camera_ready_tick()
            # ---- 轮询 STM32 模式命令（原工程流程：STM32 走到扫码点发 MODE_QR）----
            command = uart_poll_command()
            if command is not None and command[0] == CMD_CAMERA_GYRO:
                uart_send_camera_gyro()
                command = None
            if command is not None:
                mode, color = command
                stage3_mode = mode if mode in (CMD_STAGE3, CMD_STAGE3_OBJECTS) else 0
                material_nearest = mode == RAW_TYPE_V and color == RAW_NEAREST
                if mode == CMD_MODE_RING_NEAREST:
                    ring_watch = 1
                    ring_nearest = True
                else:
                    ring_watch = (color or 2) if mode == CMD_MODE_RING and 0 <= color <= 3 else 0
                    ring_nearest = False
                if mode == CMD_MODE_QR:
                    print("[UART] 收到 STM32 扫码请求 (MODE_QR)")
                    _QR_REQUEST["flag"] = True
                    _QR_REQUEST["auto"] = True
                elif mode in (RAW_TYPE, RAW_TYPE_V, CMD_STAGE3, CMD_STAGE3_OBJECTS):
                    motion = mode == RAW_TYPE_V
                    label = RAW_COLOR_LABELS.get(color)
                    if label is None and not material_nearest:
                        print("[RAW] 非法颜色编号 %d，停止旧颜色追踪" % color)
                    elif _raw_watch["color"] != color or _raw_watch["motion"] != motion:
                        print("[RAW] 开始追踪颜色 %d (%s) 运动量=%d" % (color, label, motion))
                    raw_watch_set(_raw_watch, color, motion, pytime.monotonic())
                elif mode == CMD_MODE_IDLE:
                    if _raw_watch["color"]:
                        print("[RAW] 收到 IDLE，停止物料追踪")
                    raw_watch_set(_raw_watch, 0, False, pytime.monotonic())
                elif ring_watch:
                    raw_watch_set(_raw_watch, 0, False, pytime.monotonic())

            # ---- 自动扫码：到点触发（前 AUTO_QR_DELAY_S 秒仍是识别物料模式）----
            if (not auto_qr_done) and auto_qr_deadline is not None:
                if pytime.monotonic() >= auto_qr_deadline:
                    auto_qr_done = True
                    _QR_REQUEST["flag"] = True
                    _QR_REQUEST["auto"] = True
                    print("[自动扫码] %d 秒到，切换扫码模式" % AUTO_QR_DELAY_S)

            if app.need_exit():
                break

            # ---- 扫码请求（STM32 或定时触发）----
            if _QR_REQUEST["flag"]:
                box_filter.tracks.clear()
                ring_watch = 0
                ring_nearest = False
                material_nearest = False
                raw_watch_set(_raw_watch, 0, False, pytime.monotonic())
                _QR_REQUEST["flag"] = False
                _QR_REQUEST["auto"] = False
                print("[扫码] 释放USB摄像头，切换板载相机 ...")
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass
                    cap = None
                qr_cam = open_qr_camera()
                if qr_cam is None:
                    # 板载相机打不开：不能停在 USB 摄像头的最后一帧，
                    # 那看起来像"没跳到扫码状态"。这里明确刷成扫码提示画面，
                    # 并把失败原因显示到屏幕/图传上，便于现场判断。
                    print("      板载相机打开失败，切到扫码提示画面")
                    show_qr_unavailable(disp, stream)
                else:
                    # 扫码成功 → 通过 UART 把任务码发给 STM32（显示到串口屏）
                    # ★ 超时必须与 STM32 扫码等待窗口一致（STM32 等 30 秒）。
                    #   原来这里是 120 秒：STM32 超时离开扫码点后，MaixCAM 还在扫描
                    #   并持续下发移动指令，导致车在后续每个任务点都缓慢移动。
                    timeout = QR_SCAN_TIMEOUT_S
                    digits = qr_scan_loop(qr_cam, disp, stream,
                                          on_result=uart_send_qr,
                                          timeout_s=timeout)
                    try:
                        qr_cam.close()
                    except Exception:
                        pass
                    qr_cam = None
                    light_off()   # 扫码结束，关闭补光灯省电
                    if digits:
                        print("      任务码: %s" % "".join(map(str, digits)))
                    else:
                        print("      未识别到有效二维码")
                    # ★ 清掉扫码期间积压的 STM32 命令，避免回 USB 后又被旧
                    #   MODE_QR 拖回扫码；同时清标志，保证下一次请求一定能重新进入。
                    uart_flush_rx()
                    _QR_REQUEST["flag"] = False
                    _QR_REQUEST["auto"] = False
                    print("[扫码] 恢复USB摄像头，回到识别模式 ...")
                continue

            if cap is None:
                cap, dev = open_usb_camera(wait_seconds=3)
                if cap is not None:
                    fails = 0
                    print("      摄像头已连接:", dev)
                elif idle is not None and disp is not None:
                    disp.show(idle)  # 刷新占位画面，避免黑屏
                continue

            ret, frame = cap.read()
            captured = pytime.monotonic()
            if not ret or frame is None:
                fails += 1
                if fails >= 10:
                    box_filter.tracks.clear()
                    print("      摄像头掉线，重新等待...")
                    try:
                        cap.release()
                    except Exception:
                        pass
                    cap = None
                    fails = 0
                pytime.sleep(0.02)
                continue
            fails = 0

            # YOLO 逐帧推理 + 按原工程逻辑画框、坐标
            tracked_label = None if ring_nearest or material_nearest else (
                RING_LABELS[ring_watch - 1] if ring_watch in (1, 3) else _raw_watch["label"])
            detections = yolo_detections(detector, labels, frame, tracked_label)

            if stage3_mode or material_nearest or ring_watch or any(item["label"] == _raw_watch["label"] and
                   item["score"] >= MATERIAL_MIN_SCORE for item in detections):
                _raw_watch["crop_candidate"] = None
            else:
                recovered = recover_cropped_target(detector, labels, frame, _raw_watch,
                                                   pytime.monotonic())
                if recovered is not None:
                    detections.append(recovered)
            detections = box_filter.update(detections, pytime.monotonic())
            frame_height, frame_width = frame.shape[:2]
            if stage3_mode:
                selected, objects = stage3_send(_raw_watch, detections, frame, captured, stage3_mode)
            elif ring_watch:
                if ring_nearest:
                    selected = uart_send_ring_nearest(detections, frame_width, frame_height)
                else:
                    selected = uart_send_ring(detections, frame_width, frame_height, ring_watch)
            elif material_nearest:
                selected = raw_send_nearest(detections, frame_width, frame_height)
            else:
                selected = raw_watch_send(_raw_watch, detections, frame_width, frame_height,
                                          pytime.monotonic())

            show = frame.copy()
            for item in detections:
                if item["score"] >= MATERIAL_MIN_SCORE or item["label"] not in MATERIAL_LABELS:
                    draw_detection(show, item, selected=item is selected)
            if selected and selected["score"] < MATERIAL_MIN_SCORE:
                draw_detection(show, selected, selected=True)

            frame_count += 1
            now = pytime.monotonic()
            if now - fps_last >= 5.0:
                fps = frame_count / (now - fps_last)
                frame_count = 0
                fps_last = now
                print("FPS:%.1f DET:%d" % (fps, len(detections)))

            # 本地屏幕显示带识别框的画面（容错）
            if disp is not None:
                try:
                    disp.show(image.cv2image(show, bgr=True))
                except Exception:
                    disp = None
                    print("      本地显示中断，改用纯图传")

            stream_tick += 1
            if stream_tick % STREAM_EVERY == 0:
                push_frame(stream, show)  # 图传画面也带识别框

    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print("运行异常:", exc)
    finally:
        uart_camera_not_ready()
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
        if usb_role_before_app == "device":
            try:
                with open(USB_ROLE_PATH, "w") as role:
                    role.write(usb_role_before_app)
            except OSError:
                pass


if __name__ == "__main__":
    main()
