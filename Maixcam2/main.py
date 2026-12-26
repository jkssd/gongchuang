# -*- coding: utf-8 -*-
"""
MaixCAM2：USB 摄像头采集、YOLO11 识别、本地显示与 STM32 串口通信。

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
from maix import app, image, display, nn

# ==================== 纯采集模式 ====================
# 设备上存在此文件时不加载YOLO、不跑扫码，仅本地预览（无识别框），
# 专门用于数据集采集。删掉该文件即恢复正常识别模式。
CAPTURE_FLAG = "/root/capture_raw_mode"


# ==================== 模型参数 ====================
MODEL_PATH = None
MODEL_CANDIDATES = (
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "deploy_model", "stage4_yolo11", "model.mud"),
    "/root/models/gongchuang_stage4/model.mud",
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
LOADED_LABELS = ("cirred", "ciryel", "cirdbl", "cirgre", "cirbla", "cirlbl")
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
    core = MATERIAL_LABELS | set(RING_LABELS) | set(LOADED_LABELS)
    missing = core.difference(labels)
    if missing:
        raise RuntimeError("模型缺少核心类别: " + ", ".join(sorted(missing)))
    print("      模型类别数:", len(labels), labels)
    print("      input:", detector.input_width(), "x", detector.input_height())

    # 预热时分配与正常推理共用的缓冲，避免首次追料再分配。
    try:
        mw, mh = detector.input_width(), detector.input_height()
        warm_img = _model_input.convert(np.zeros((CAMERA_HEIGHT,CAMERA_WIDTH,3), np.uint8), mw, mh)
        for _ in range(3):
            detector.detect(warm_img, conf_th=0.25, iou_th=YOLO_IOU)
        print("      模型预热完成")
    except Exception as exc:
        print("      预热跳过:", exc)
    return detector, labels


def blue_hsv_detection(frame, x0, y0, x1, y1, config):
    """Require blue surface support, then refine the YOLO proposal with HSV."""
    mx, my = (x1 - x0) // 4, (y1 - y0) // 4
    # Convert the ROI once. Reuse its blue mask for the central vote and edges.
    roi = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    patch = roi[my:y1-y0-my:2, mx:x1-x0-mx:2]
    if patch.size < 36:
        return None
    box_mask = cv2.inRange(roi, (75, 40, 25), (132, 255, 249))
    valid = box_mask[my:y1-y0-my:2, mx:x1-x0-mx:2]
    total = cv2.countNonZero(valid)
    if total < max(8, 0.45 * valid.size):
        return None
    matches = []
    for label in ("lblue", "dblue"):
        h0, h1, s0, s1, v0, v1 = config[label]
        match = cv2.inRange(patch, (max(75,h0), max(40,s0), max(25,v0)),
                            (min(132,h1), s1, min(249,v1)))
        if cv2.countNonZero(match) * 100 >= config["ratio"] * total:
            matches.append(label)
    label = matches[0] if len(matches) == 1 else None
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


class ModelInput:
    """Only the synchronous YOLO caller owns this storage. Never pass it to preview."""
    def __init__(self):
        self.scaled = self.rgb = None
        self.direct = not YOLO_DUAL_BUFF

    def convert(self, frame, w, h):
        shape = (h, w, 3)
        if self.rgb is None or self.rgb.shape != shape:
            self.rgb = np.empty(shape, np.uint8)
            self.scaled = None
        src = frame
        if frame.shape[:2] != (h, w):
            if self.scaled is None:
                self.scaled = np.empty_like(self.rgb)
            src = cv2.resize(frame, (w, h), dst=self.scaled)
        rgb = cv2.cvtColor(src, cv2.COLOR_BGR2RGB, dst=self.rgb)
        if self.direct:
            try:
                return image.cv2image(rgb, bgr=False, copy=False)
            except (TypeError, ValueError, RuntimeError):
                self.direct = False
        return image.cv2image(rgb, bgr=False)


_model_input = ModelInput()


def yolo_detections(detector, labels, frame, tracked_label=None, pickup=False, single=False):
    fh, fw = frame.shape[:2]
    mw, mh = detector.input_width(), detector.input_height()
    model_img = _model_input.convert(frame, mw, mh)
    # In pickup mode the controller consumes only material detections >= .40.
    # Keep the weaker blue proposals for the existing two-shade vote.
    threshold = (OCCLUDED_MIN_SCORE if tracked_label in BLUE_LABELS else MATERIAL_MIN_SCORE) if pickup else YOLO_CONF
    objects = detector.detect(model_img, conf_th=threshold, iou_th=YOLO_IOU)
    sx, sy = fw / float(mw), fh / float(mh)
    result = []
    hsv_settings = blue_config()
    for obj in objects:
        class_id = int(obj.class_id)
        if not 0 <= class_id < len(labels):
            continue
        label = labels[class_id]
        if label not in (MATERIAL_LABELS if pickup else KNOWN_LABELS):
            continue
        if single and label != tracked_label and not (tracked_label in BLUE_LABELS and label in BLUE_LABELS):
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
    if det.get("s4_ring"):
        tag = " PnP" if det.get("s4_pnp") else " 2D"
        text = "{}{} ({},{})".format(label,tag,det["cx"],det["cy"])
    elif det.get("s4_roi"):
        text = "{} ROI".format(label)
    pos = (x, max(18, y - 6))
    if det.get("s4_ring") or det.get("s4_roi"):
        label_w = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, .50, 2)[0][0]
        pos = (max(2, min(x, show.shape[1] - label_w - 3)), pos[1])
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
# 优先保留小码像素。每帧只解一次，限制送入解码器的像素数。
QR_RESOLUTIONS = [(1280, 720), (640, 480)]
QR_WARMUP_FRAMES = 2
QR_FAST_WIDTH = 512
QR_PATCH_SIDE = 384
# STM32 的 app_scan_task_code 等待 11500 ms，切镜和预热也计入预算。
QR_SCAN_TIMEOUT_S = 11.1
REPLY_QR = 0x09
QR_METER_S = 0.24
QR_EXPOSURE_MIN_US = 400
QR_EXPOSURE_MAX_US = 12000
AUTO_LIGHT = True
LIGHT_DUTY_MIN = 10
LIGHT_DUTY_MAX = 55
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
CMD_STAGE4_PNP = 0x12
CMD_TABLE = 0x13
CMD_EMPTY_ROW = 0x1A   # P4, P5, P7
CMD_LOADED_ROW = 0x1B  # P8
WAIT, RIGHT, LEFT, BACK, CENTER = range(5)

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

                    RAW_TYPE, RAW_TYPE_V, CMD_CAMERA_GYRO, CMD_STAGE3, CMD_STAGE3_OBJECTS,
                    CMD_STAGE4_PNP, CMD_TABLE, CMD_EMPTY_ROW, CMD_LOADED_ROW):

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
        # An unavailable IMU must not flood the console on every pickup frame.
        now = pytime.monotonic()
        if now >= getattr(read_camera_gyro, "log_at", 0.):
            print("[IMU] 读取失败:", exc)
            read_camera_gyro.log_at = now+5.
    return valid, rate


class PickupGyro:
    """Keep cold IMU setup and I/O out of the moving camera's frame loop."""
    def __init__(self):
        import threading
        self.active = threading.Event()
        self.closing = threading.Event()
        self.bus = threading.Lock()
        self.latest = None
        self.worker = threading.Thread(target=self._run, daemon=True)
        self.worker.start()

    def _run(self):
        # The first read imports the driver, opens the IMU and loads its calibration.
        with self.bus:
            read_camera_gyro()
        while True:
            self.active.wait()
            if self.closing.is_set():
                return
            with self.bus:
                started = pytime.monotonic()
                result = read_camera_gyro()
            self.latest = started, result
            if self.closing.wait(.010):
                return

    def enable(self, tracking):
        if tracking:
            self.active.set()
        else:
            self.active.clear()
            self.latest = None

    def sample(self):
        item = self.latest
        # Time the beginning of the I/O. A slow call cannot refresh an old rate.
        if item is not None and self.active.is_set() and 0 <= pytime.monotonic()-item[0] <= .040:
            return item[1]
        return 0, 0

    def single(self):
        if self.active.is_set():
            return self.sample()
        with self.bus:
            return read_camera_gyro()

    def stop(self):
        self.closing.set()
        self.active.set()
        self.worker.join(.05)


_pickup_gyro = None


def warm_pickup():
    # Exercise both OpenCV paths once, before the first real tracking request.
    try:
        tile = np.arange(56*56*3, dtype=np.uint8).reshape(56, 56, 3)
        for src in (cv2.cvtColor(tile, cv2.COLOR_BGR2GRAY), tile):
            cv2.matchTemplate(src, src[8:48,8:48].copy(), cv2.TM_CCOEFF_NORMED)
    except (ValueError, cv2.error):
        pass
    try:
        return PickupGyro()
    except (ImportError, RuntimeError, OSError):
        # Single-thread builds keep the original direct read after warm-up.
        read_camera_gyro()
        return None


def uart_send_camera_gyro():
    valid, rate = _pickup_gyro.single() if _pickup_gyro is not None else read_camera_gyro()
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
QR_SEARCH_AFTER_S = 0.500   # 从扫码循环开始计时，包括对中。到时仍未找到候选码则前移。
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


# ---- Stages 4 and 5: built-in USB 640x480 calibration and ring solver ----
_s4p_K = np.array([[485.5730513859176, 0.0, 370.96275707056014], [0.0, 485.45678856117286, 226.40248895481332], [0.0, 0.0, 1.0]], dtype=np.float64)
_s4p_DIST = np.array([0.08895680997001944, -0.14446077814515332, 0.0, 0.0, 0.0], dtype=np.float64)
_s4p_SIZE = (640, 480)
# Task PDF pp.4-6, Table 3 and Fig.5. Diameter at the *outside* of the black stroke.
_s4p_DIAMETERS = np.array([53., 58., 65., 75., 85., 95.])
_s4p_RADIUS = _s4p_DIAMETERS[-1] / 2.
_s4p_CMD = 0x12
_s4p_N = 112
_s4p_OUTER_KERNEL = np.ones((1,10), np.uint8)
_s4p_A = np.arange(_s4p_N) * (2 * math.pi / _s4p_N)
_s4p_RAYS = np.column_stack((np.cos(_s4p_A), np.sin(_s4p_A))).astype('f')


def _s4p_sample(gray, c, rays, rho):
    return cv2.remap(gray, (c[0] + rays[:, 0:1] * rho).astype('f'),
                     (c[1] + rays[:, 1:2] * rho).astype('f'), cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE).astype('f')


def _s4p_boundary(gray, c, radius, refine):
    # The outside edge goes from black to light. The area beyond it is
    # light, unlike the light gap preceding the next concentric stroke.
    lo, hi = (.84, 1.17) if refine else (.68, 1.35)
    rr = np.arange(int(lo*radius)-4, int(hi*radius)+15, dtype='f')[None, :]
    prof = _s4p_sample(gray, c, _s4p_RAYS, rr)
    grad = prof[:, 2:] - prof[:, :-2]
    g = grad[:, 3:-13]
    inside = np.minimum(prof[:, 2:-16], prof[:, 3:-15])
    # Same ten samples as a stacked minimum, without copying ten profiles.
    outer = cv2.erode(prof, _s4p_OUTER_KERNEL, anchor=(0,0))[:, 6:6+g.shape[1]]
    quality = .55*g + .45*(outer-inside)
    candidates = (g > 22.) & (quality > 29.) & (outer > inside + 11.)
    # Prefer the outer transition when two valid peaks remain.
    rank = np.where(candidates, quality + 1.35*np.arange(g.shape[1]), -1.)
    j = rank.argmax(axis=1)
    rows = np.arange(_s4p_N)
    k = j+3
    a,b,d = grad[rows,k-1],grad[rows,k],grad[rows,k+1]
    delta = np.clip(.5*(d-a)/np.maximum(2*b-a-d,1.), -.5,.5)
    rho = rr[0,k+1]+delta
    pts = c+_s4p_RAYS*rho[:,None]
    mask = ((rank[rows,j] > 0) & (pts[:,0] > 4) & (pts[:,0] < gray.shape[1]-5)
            & (pts[:,1] > 4) & (pts[:,1] < gray.shape[0]-5))
    return pts,mask


def _s4p_fit(points, ok, radius):
    # A partial arc may reach a frame edge. Check angular support and
    # radial residuals; no reflected/padded samples count as observations.
    keep = ok.copy()
    for threshold in (4., 2., 1.4, 1.4):
        if keep.sum() < 34:
            return None
        center, axes, angle = cv2.fitEllipse(points[keep].astype('f').reshape(-1,1,2))
        c = np.array(center)
        ab = np.array(axes)*.5
        if ab.min() < .48*radius or ab.max() > 1.6*radius:
            return None
        co,si = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        U = np.array([[co,-si],[si,co]])
        e = np.abs(np.linalg.norm((points-c)@U/ab,axis=1)-1.)*ab.mean()
        keep = ok & (e < threshold)
    if keep.sum()<38 or np.count_nonzero(keep.reshape(16,-1).any(axis=1))<7:
        return None
    if ab.min() < .72*ab.max() or not (.76*radius <= ab.mean() <= 1.24*radius):
        return None
    return c,ab,U,keep


def _s4p_extract(gray, box, loaded=False):
    h,w = gray.shape
    x,y,bw,bh = [float(box[k]) for k in ('x','y','w','h')]
    cut_x,cut_y = x <= 4 or x+bw >= w-4, y <= 4 or y+bh >= h-4
    if cut_x and cut_y:
        return None
    r = .5*(bh if cut_x else bw if cut_y else .5*(bw+bh))
    if not (26. <= r <= 155.):
        return None
    c = np.array([x+bw/2., y+bh/2.])
    if cut_x:
        c[0] = x+bw-r if x<=4 else x+r
    if cut_y:
        c[1] = y+bh-r if y<=4 else y+r
    for step in range(4 if loaded else 2):
        prev_c, prev_r = c, r
        pts, mask = _s4p_boundary(gray, c, r, step > 0)
        if loaded and step == 0:
            # A dark block inside the print is not the 95 mm outer stroke.
            radius = np.linalg.norm(pts-c, axis=1)
            mask &= (radius > .80*r) & (radius < 1.20*r)
        fit = _s4p_fit(pts, mask, r)
        if fit is None:
            return None
        c,ab,U,keep = fit
        r = ab.mean()
        if loaded and step and max(math.hypot(*(c-prev_c)), abs(r-prev_r)) < .5:
            break
    else:
        if loaded:
            return None
    # Check multiple inner printed rings. Reject an isolated disk or object.
    edges = np.linalg.norm(pts[keep]-c,axis=1)[:,None]
    rays = (pts[keep]-c) / edges
    inner = _s4p_sample(gray,c,rays,edges*(_s4p_DIAMETERS[2:5]-1.5)/_s4p_DIAMETERS[-1])
    gap = _s4p_sample(gray,c,rays,edges*(_s4p_DIAMETERS[2:5]+3.)/_s4p_DIAMETERS[-1])
    if np.count_nonzero((gap-inner)>17.) < .75*len(edges):
        return None
    return pts[keep]


def _s4p_pose(pixels, model=None, side_only=False, radius=47.5):
    # Undistorted normalized image cone Q. Its circular section has two
    # possible normals. The camera looks down at a nearly horizontal table.
    rays = cv2.undistortPoints(pixels.astype('d').reshape(-1,1,2), _s4p_K, _s4p_DIST).reshape(-1,2)
    center, axes, theta = cv2.fitEllipse((rays*1000).astype('f').reshape(-1,1,2))
    c = np.array(center)/1000.
    co,si = math.cos(math.radians(theta)), math.sin(math.radians(theta))
    U = np.array([[co,-si],[si,co]])
    A = (U * (2000./np.array(axes))**2) @ U.T
    Q = np.empty((3,3))
    Q[:2,:2] = A
    Q[:2,2] = Q[2,:2] = -A@c
    Q[2,2] = c@A@c-1.
    eig,V = np.linalg.eigh(Q)
    l3,l2,l1 = eig
    if not (l3 < 0 < l2 <= l1):
        return None
    a = math.sqrt((l1-l2)/(l1-l3))*V[:,2]
    b = math.sqrt((l2-l3)/(l1-l3))*V[:,0]
    n = max((b+a,b-a),key=lambda p:abs(p[2]))
    if n[2] < 0:
        n=-n
    if n[2] < .90:
        return None
    height = radius*l2/math.sqrt(-l1*l3)
    t = np.linalg.solve(Q,n)
    t = t*(height/(t@n))
    # Fix the unobservable rotation about the normal by choosing the
    # projection of camera +X. Each edge ray supplies its own polar angle.
    ex = np.array([1.,0.,0.])-n*n[0]
    ex /= np.linalg.norm(ex)
    ey = np.array([0., n[2], -n[1]]) / math.hypot(n[2], n[1])
    basis = np.column_stack((ex,ey,n))
    rays = np.column_stack((rays,np.ones(len(rays))))
    uv = ((rays*(height/(rays@n))[:,None]-t)@basis)[:,:2]
    if side_only:
        radial = np.sqrt(np.sum(uv*uv,axis=1))-radius
        if not (145.<t[2]<650. and float(radial@radial)/len(radial)<0.95**2):
            return None
        return t,n
    obj = np.zeros_like(rays)
    obj[:,:2] = uv*(radius/np.linalg.norm(uv,axis=1))[:,None]
    rv = cv2.Rodrigues(basis)[0]
    ok,rv,tv = cv2.solvePnP(obj, pixels.astype('d').reshape(-1,1,2), _s4p_K, _s4p_DIST,
                            rv.copy(), t.reshape(3,1).copy(), True, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    fit = cv2.projectPoints(obj,rv,tv,_s4p_K,_s4p_DIST)[0].reshape(-1,2)
    rms = float(np.sqrt(np.mean(np.sum((fit-pixels)**2,axis=1))))
    t = tv.reshape(3)
    normal = cv2.Rodrigues(rv)[0][:,2]
    if not (rms <= 1.25 and 145.<t[2]<650. and normal[2]>.90 and np.isfinite(t).all()):
        return None
    if model is not None:
        model.update(_obj=obj, _rv=rv, _tv=tv)
    return t,normal,rms


_S4_BAD_FIT = (ArithmeticError,ValueError,TypeError,cv2.error,np.linalg.LinAlgError)


def _s4p_ring(gray, box, loaded=False):
    """Current-frame pixel evidence only. No pose or number assigned here."""
    try:
        pts = _s4p_extract(gray,box,loaded)
        if pts is None:
            return None
        c,axes,_ = cv2.fitEllipse(pts.astype("f"))
        if not (0 <= c[0] < 640 and 0 <= c[1] < 480):
            return None
        return np.asarray(c), .25*sum(axes), dict(box,_edge=pts)
    except _S4_BAD_FIT:
        return None


def _s4p_r2(box):
    """Only the selected second ring reaches solvePnP. Never solve a side ring."""
    model = {}
    pose = _s4p_pose(box["_edge"],model)
    if pose is None:
        return None
    t,n,rms = pose
    delta = t-_S4_REF*((n@t)/(n@_S4_REF))
    scale = math.hypot(n[1],n[2])
    xy = np.array([delta[0]/scale,(delta[1]*n[2]-delta[2]*n[1])/scale])
    if not math.hypot(*xy)<420.:
        return None
    box.update(model)
    box["s4_pnp"] = True
    return xy,rms,t[2]


def _s4p_box(k, hit):
    c,r,d = hit
    cx,cy = round(float(c[0])),round(float(c[1]))
    r = round(r)
    x,y = max(0,cx-r),max(0,cy-r)
    x1,y1 = min(639,cx+r),min(479,cy+r)
    return dict(d,label=RING_LABELS[k-1],cx=cx,cy=cy,x=x,y=y,w=x1-x,h=y1-y,
                observed_edges=(x,y,x1,y1),s4_ring=True)


def _s4p_adjacent(a,b):
    dx,dy = b[0]-a[0]
    return (dx > 0 and abs(dy)<1.8*dx and .72*a[1]<b[1]<1.32*a[1]
            and 2.55 < 2*math.hypot(dx,dy)/(a[1]+b[1]) < 3.8)


def _s4p_side_seeds(gray, middle, missing):
    # Normalize the scale of the CURRENT centre ring. A small dark-stroke
    # template gives candidate ROIs even when the claw hides the digits.
    # Template locations never become measurements or control outputs.
    center, radius, _ = middle
    if radius < 30. or radius > 140.:
        return
    scale = 20. / radius
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    dark = cv2.subtract(cv2.blur(small, (7, 7)), small)
    padded = cv2.copyMakeBorder(np.minimum(dark, 42), 22, 22, 22, 22,
                                cv2.BORDER_CONSTANT, value=0)
    u, v = center*scale
    pattern = cv2.getRectSubPix(padded, (45, 45), (float(u+22), float(v+22)))
    y, x = np.ogrid[-22:23, -22:23]
    pattern[(x*x+y*y < 9**2) | (x*x+y*y > 21**2)] = 0
    score = cv2.matchTemplate(padded, pattern, cv2.TM_CCORR_NORMED)
    # At radius 20 px the nominal adjacent pitch is 63 px. Search a band,
    # then refit the measured arc at native resolution for the 2-D overlay.
    y, x = np.ogrid[:score.shape[0], :score.shape[1]]
    dx, dy = x-u, y-v
    rr = dx*dx + dy*dy
    band = (rr >= 52**2) & (rr <= 74**2) & (np.abs(dy) < 1.8*np.abs(dx))
    for idx in missing:
        mask = band & (dx < 0 if idx == 1 else dx > 0)
        if not mask.any():
            continue
        _, peak, _, loc = cv2.minMaxLoc(score, mask=mask.astype('uint8'))
        if peak < .28:
            continue
        cx, cy = np.array(loc)/scale
        yield idx, dict(x=cx-radius, y=cy-radius, w=radius*2, h=radius*2,
                        score=0., s4_arc=True)


def _s4p_line(centers):
    """Horizontal reference from 2 or 3 current measured ring centers."""
    if len(centers) not in (2, 3):
        return None
    centers = sorted(centers, key=lambda hit: hit[0][0])
    angles = []
    for a, b in zip(centers, centers[1:]):
        dx, dy = b[0] - a[0]
        if dx < 32.0 or not .72*a[1] < b[1] < 1.32*a[1]:
            return None
        pitch = 2*math.hypot(dx, dy)/(a[1]+b[1])
        if not (2.55 < pitch < 3.8 or len(centers)==2 and 5.3 < pitch < 7.2):
            return None
        angles.append(math.degrees(math.atan2(dy, dx)))
    if max(abs(a) for a in angles) > 40.0 or max(angles)-min(angles) > 5.0:
        return None
    left, right = centers[0][0], centers[-1][0]
    dx,dy = right-left
    angle = round(10*math.degrees(math.atan2(dy,dx)))
    return len(centers), angle, tuple(map(round,left)), tuple(map(round,right))


def _s4p_packet(measurements, token, seq, elapsed_ms, line=None):
    # Only R2 carries a PnP position. The unused R1 pair carries optional
    # line angle (0.1 degree, right lower = positive) and center count (2/3).
    # Mask remains the measured PnP slots; older receivers ignore this pair.
    mask = 0
    values = []
    for i in range(1,4):
        if i==2 and i in measurements:
            xy,rms,_ = measurements[i]
            mask |= 1 << (i-1)
            x,y = (int(round(float(a)*10)) for a in xy)
            values.extend([(x>>8)&255,x&255,(y>>8)&255,y&255])
        elif i==1 and line is not None:
            count,angle,_,_ = line
            values.extend([(angle>>8)&255,angle&255,0,count])
        else:
            values.extend([0]*4)
    body = [_s4p_CMD,token&255,seq&255,mask,min(255,max(0,int(elapsed_ms)))] + values
    return bytes([0x66]+body+[sum(body)&255,0x77])


# S4 between detector passes. Templates can only locate a search window.
# Every reported pose needs current pixels, printed strokes and a new solvePnP.
_S4_SCAN = np.arange(-5, 6, dtype=np.float32)
_S4_REF = np.append(cv2.undistortPoints(
    np.array([[[RAW_REF_X_640, RAW_REF_Y_640]]], np.float64),
    _s4p_K, _s4p_DIST).reshape(2), 1.)


def _table_measure(frame, captured=None, superseded=None):
    """The stationary rim is a landmark even while all three pieces move."""
    if frame.shape[:2] != (480,640):
        return None
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(cv2.GaussianBlur(gray,(5,5),1.1),20,52)
    contours = cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)[-2]
    good = []
    # Small clutter contours cannot pass the 360-point rim test.
    for arc in sorted((c for c in contours if len(c)>=360),key=len,reverse=True)[:8]:
        # STM32 rejects table measurements at 200 ms. Do not start another
        # ellipse fit on an expired frame while a pickup request is waiting.
        if (superseded is not None and superseded()) or (
                captured is not None and pytime.monotonic()-captured >= .200):
            return None
        pts = arc.reshape(-1,2)
        pts = pts[(pts[:,0]>3)&(pts[:,0]<636)&(pts[:,1]>3)&(pts[:,1]<476)]
        if len(pts)<300:
            continue
        pts = pts[::max(1,len(pts)//220)].astype('f')
        try:
            (cx,cy),(a,b),_ = cv2.fitEllipse(pts)
            if not (235<min(a,b) and max(a,b)<960 and min(a,b)>.72*max(a,b)):
                continue
            angles = np.arctan2(pts[:,1]-cy,pts[:,0]-cx)
            if len(np.unique(np.floor(angles*(12/math.pi))))<13:
                continue
            hit = _s4p_pose(pts,radius=150.)
            if hit is None:
                continue
            t,n,rms = hit
            if not (150.<t[2]<600. and n[2]>.95 and rms<=1.15):
                continue
            delta = t-_S4_REF*((n@t)/(n@_S4_REF))
            scale = math.hypot(n[1],n[2])
            u,v = delta[0]/scale,(delta[1]*n[2]-delta[2]*n[1])/scale
            if math.hypot(u,v)<260.:
                good.append((rms,u,v,t[2]))
        except _S4_BAD_FIT:
            continue
    if not good:
        return None
    _,u,v,z = min(good)
    if any(math.hypot(a-u,b-v)>4 or abs(d-z)>8 for _,a,b,d in good):
        return None
    return u,v,z


def _table_packet(measurement, token, seq, elapsed):
    # Same 20-byte envelope as R2, isolated command, spare slot for Z.
    body = [CMD_TABLE,token&255,seq&255,2 if measurement else 0,
            min(255,max(0,int(elapsed)))]
    u,v,z = measurement or (0,0,0)
    for val in (0,0,u,v,z,0):
        word = round(val*10)
        body.extend(((word>>8)&255,word&255))
    return bytes([0x66]+body+[sum(body)&255,0x77])


def _s4_dark(gray):
    half = cv2.resize(gray, (320, 240), interpolation=cv2.INTER_AREA)
    return cv2.subtract(cv2.blur(half, (5, 5)), half)


class _S4Arc:
    def __init__(self, dark, d):
        self.c = np.array([d["cx"], d["cy"]], np.float32)
        self.last = self.c.copy()
        self.r = max(d["w"], d["h"]) * .5
        self.box = {k:v for k,v in d.items() if not k.startswith("_")}
        self.rv, self.tv = d.get("_rv"), d.get("_tv")
        old_c = cv2.fitEllipse(d["_edge"].astype("f"))[0]
        self.base_x,self.base_y = old_c
        u, v = (int(t*.5) for t in self.c)
        size = int(self.r*.43)
        x, y = max(0,u-size), max(0,v-size)
        self.window = dark[y:v+size+1, x:u+size+1].copy()
        self.origin = (x, y)
        pts = d["_edge"].astype(np.float32)
        step = max(1, len(pts)//30)
        pts = pts[::step]
        self.obj = np.ascontiguousarray(d["_obj"][::step]) if "_obj" in d else None
        rays = pts-self.c
        norm = np.sqrt((rays*rays).sum(axis=1))[:,None]
        rays /= norm
        # Outer transition plus 2 inner dark strokes and their light gaps.
        radial = np.concatenate([norm+_S4_SCAN, norm*np.array(
            [[73.5,78.,83.5,88.]],dtype=np.float32)/95.],axis=1)
        self.mx = self.c[0]+rays[:,0:1]*radial
        self.my = self.c[1]+rays[:,1:2]*radial
        self.rows = np.arange(len(pts))
        self.pts, self.rays = pts, rays

    def read(self, gray, dark):
        x0,y0 = self.origin
        px,py = self.last-self.c
        x,y = x0+int(round(px*.5)), y0+int(round(py*.5))
        h,w = self.window.shape
        x1,y1 = max(0,x-11),max(0,y-11)
        area = dark[y1:y+h+11, x1:x+w+11]
        if area.shape[0]<h or area.shape[1]<w:
            return None
        score = cv2.matchTemplate(area, self.window, cv2.TM_CCOEFF_NORMED)
        _,peak,_,loc = cv2.minMaxLoc(score)
        if not peak >= .42:
            return None
        dx,dy = 2*(x1+loc[0]-x0),2*(y1+loc[1]-y0)
        prof = cv2.remap(gray, self.mx+dx, self.my+dy, cv2.INTER_LINEAR).astype(np.float32)
        grad = prof[:,2:11]-prof[:,:9]
        i = grad[:,1:8].argmax(axis=1)+1
        rows = self.rows
        a,b,c = grad[rows,i-1],grad[rows,i],grad[rows,i+1]
        ok = (b>20.) & (prof[:,10] > prof[rows,i]+10.)
        n = np.count_nonzero(ok)
        if n < max(20,.65*len(rows)):
            return None
        strokes = (prof[:,12]-prof[:,11]>14.) | (prof[:,14]-prof[:,13]>14.)
        if np.count_nonzero(strokes & ok)<.43*n:
            return None
        delta = i-4 + np.clip(.5*(c-a)/np.maximum(2*b-a-c,1.),-.5,.5)
        pts = (self.pts + (dx,dy) + self.rays*delta[:,None])[ok]
        # One native ellipse fit removes occasional edges on the claw.
        (cx,cy),axes,theta = cv2.fitEllipse(pts.astype('f'))
        if abs(cx-self.c[0]-dx)>3.6 or abs(cy-self.c[1]-dy)>3.6:
            return None
        if min(axes)<1.5*self.r or max(axes)>2.3*self.r:
            return None
        if not (0<=cx<640 and 0<=cy<480):
            return None
        self.last[:] = cx,cy
        r = round(sum(axes)*.25)
        ix,iy = round(cx),round(cy)
        x0,y0 = max(0,ix-r),max(0,iy-r)
        x1,y1 = min(639,ix+r),min(479,iy+r)
        box = dict(self.box, x=x0,y=y0,w=x1-x0,h=y1-y0,cx=ix,cy=iy,
                   observed_edges=(x0,y0,x1,y1))
        if self.obj is None:
            box["_edge"] = pts  # fresh pixels for this frame only
            return None,box
        # A circle's in-plane rotation is free. The re-detected ellipse gives
        # subpixel tangential correspondence along each measured normal.
        sx,sy = cx-self.base_x,cy-self.base_y
        nx,ny = self.rays[ok].T
        arc = (sx-dx)*ny - (sy-dy)*nx
        pts[:,0] += ny*arc
        pts[:,1] -= nx*arc
        obj = self.obj[ok]
        if hasattr(cv2, "SOLVEPNP_IPPE"):
            good,rv,tv = cv2.solvePnP(obj,pts,_s4p_K,_s4p_DIST,flags=cv2.SOLVEPNP_IPPE)
        else:
            t_guess = self.tv.copy()
            t_guess[0,0] += sx*self.tv[2,0]/_s4p_K[0,0]
            t_guess[1,0] += sy*self.tv[2,0]/_s4p_K[1,1]
            good,rv,tv = cv2.solvePnP(obj,pts,_s4p_K,_s4p_DIST,
                                      self.rv.copy(),t_guess,True,flags=cv2.SOLVEPNP_ITERATIVE)
        if not good or abs(tv[2,0]-self.tv[2,0])>18.:
            return None
        fit = cv2.projectPoints(obj,rv,tv,_s4p_K,_s4p_DIST)[0].reshape(-1,2)
        rms = cv2.norm(fit,pts,cv2.NORM_L2) / math.sqrt(n)
        normal = cv2.Rodrigues(rv)[0][:,2]
        if not (rms <= 1.25 and normal[2]>.90):
            return None
        t = tv.ravel()
        delta = t-_S4_REF*((normal@t)/(normal@_S4_REF))
        # The same planar basis as the full solver, with delta dot normal = 0.
        scale = math.hypot(normal[1],normal[2])
        xy = np.array([delta[0]/scale,
                       (delta[1]*normal[2]-delta[2]*normal[1])/scale])
        if not math.hypot(*xy)<420.:
            return None
        return (xy,rms,t[2]),box


class _S4R2BoxKalman:
    """二号位框的匀速卡尔曼滤波。XY 共用 2×2 协方差，半径独立按随机游走更新。"""
    MAX_GAP_S = .35
    PIXEL_VAR = 1.5**2
    ACCEL_VAR = 320.**2

    def __init__(self):
        self.last = None
        self.hits = 0

    def update(self, box, now):
        if self.last is not None and not 0. <= now - self.last <= self.MAX_GAP_S:
            self.last = None
            self.hits = 0
        if box is not None:
            x, y, r = box["cx"], box["cy"], .5 * max(box["w"], box["h"])
            if self.last is None:
                self.x, self.y, self.r = float(x), float(y), r
                self.vx = self.vy = self.p01 = 0.
                self.p00, self.p11, self.pr = self.PIXEL_VAR, 160.**2, 1.
                self.last, self.hits = now, 1
                return (self.x, self.y, self.r), True
        if self.last is None:
            return None, False

        # 从上一次实测时刻直接外推。漏检不能推进历史时间戳或缩小协方差。
        dt = now - self.last
        dt2 = dt*dt
        px, py = self.x + dt*self.vx, self.y + dt*self.vy
        q = self.ACCEL_VAR
        a = self.p00 + 2*dt*self.p01 + dt2*self.p11 + .25*dt2*dt2*q
        b = self.p01 + dt*self.p11 + .5*dt*dt2*q
        c = self.p11 + dt2*q
        s = a + self.PIXEL_VAR
        gate = min(.70*self.r, max(12., 4.*math.sqrt(s)))
        if (box is None or math.hypot(x-px, y-py) > gate or
                not .76*self.r <= r <= 1.24*self.r):
            if self.hits < 3:
                return None, False
            # 短时只预测搜索框，限制外推距离，避免跳到相邻圆环。
            lead = min(dt, .15, .6*self.r/max(1., math.hypot(self.vx, self.vy)))
            return (self.x+lead*self.vx, self.y+lead*self.vy, self.r), False

        kp, kv = a/s, b/s
        self.x, self.y = px+kp*(x-px), py+kp*(y-py)
        self.vx += kv*(x-px)
        self.vy += kv*(y-py)
        self.p00, self.p01, self.p11 = (1.-kp)*a, (1.-kp)*b, max(0., c-kv*b)
        pr = self.pr + 3.*dt
        kr = pr/(pr+1.)
        self.r += kr*(r-self.r)
        self.pr = (1.-kr)*pr
        self.last = now
        self.hits += 1
        return (self.x, self.y, self.r), True


class S4Tracker:
    """Keep assigned image slots across requests. Only R2 yields a control value."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.r2_filter = _S4R2BoxKalman()
        self.r2_prediction = None
        self.arcs = {}
        self.pos = {}        # Search regions (cx,cy,r), never a saved PnP value.
        self.line = None
        self.entering = False
        self.until = self.last = self.retry = 0.
        self.frames = 0

    def change(self, old, new):
        if new<0 or old==-1:
            self.clear()
        self.entering = old==0 and new>0
        self.r2_filter = _S4R2BoxKalman()
        self.r2_prediction = None
        # Each new token forces a fresh full measurement. IDLE stops solving
        # immediately, while independent 2-D preview boxes may still be shown.
        self.arcs = {}
        self.until = 0.

    def _update_boxes(self, boxes, values, now, active):
        self.r2_prediction = None
        if not active:
            self._advance(boxes, now)
            return
        box = boxes.get(2) if 2 in values else None
        estimate, accepted = self.r2_filter.update(box, now)
        # 先处理真实圆环。可疑框不更新跟踪模板，保留其原始 PnP 交主控复核，
        # 避免将矛盾观测当成普通遮挡。预测框永远不生成实测包。
        if box is not None and not accepted:
            self.arcs.pop(2, None)
            self.until = 0.
            self.line = None
            self._advance({k:b for k,b in boxes.items() if k != 2}, now)
        else:
            self._advance(boxes, now)
        if estimate is None:
            return
        x, y, r = estimate
        if not accepted:
            # 有侧环时优先用当前侧环运动修正搜索区域，空帧才用匀速预测。
            if (1 in boxes or 3 in boxes) and 2 in self.pos:
                x, y, r = self.pos[2]
            if 0 <= x < 640 and 0 <= y < 480:
                self.pos[2] = (x, y, r)
                self.r2_prediction = (round(x), round(y), round(r))
            return
        self.pos[2] = estimate
        x0, y0 = max(0,round(x-r)), max(0,round(y-r))
        x1, y1 = min(639,round(x+r)), min(479,round(y+r))
        # 保留原始轮廓和 PnP。滤波框用于显示、下一帧配对和丢失后的局部搜索。
        box.update(cx=round(x), cy=round(y), x=x0, y=y0, w=x1-x0, h=y1-y0)

    def _advance(self, boxes, now):
        if not boxes:
            return
        # Side-ring translation transports the search window only.
        # A missing ring needs fresh edges before reporting a PnP measurement.
        same = [k for k in boxes if k in self.pos]
        if same:
            dx = sum(boxes[k]["cx"]-self.pos[k][0] for k in same)/len(same)
            dy = sum(boxes[k]["cy"]-self.pos[k][1] for k in same)/len(same)
            for k,(x,y,r) in self.pos.items():
                if k not in boxes:
                    self.pos[k] = (x+dx,y+dy,r)
        for k,b in boxes.items():
            self.pos[k] = (b["cx"],b["cy"],.5*max(b["w"],b["h"]))
        self.last = now

    def _slot(self, x,y,r):
        # Under half a pitch, measured from the previous physical slot.
        matches = [k for k,(u,v,s) in self.pos.items()
                   if .72*s<r<1.32*s and math.hypot(x-u,y-v)<1.15*s]
        return matches[0] if len(matches)==1 else 0

    def _probe(self, gray, k, dx,dy):
        x,y,r = self.pos[k]
        x,y = x+dx,y+dy
        if not (-10<x<650 and -10<y<490):
            return None
        h = _s4p_ring(gray,dict(x=x-r,y=y-r,w=2*r,h=2*r,score=0.,s4_arc=True))
        if h and self._slot(*h[0],h[1])==k:
            return h
        return None

    def _locate(self, gray, rings, now):
        hits = []
        for d in sorted(rings,key=lambda b:-b["score"])[:6]:
            h = _s4p_ring(gray,d)
            if h and not any(math.hypot(*(other[0]-h[0]))<.5*h[1] for other in hits):
                hits.append(h)
        hits.sort(key=lambda h:h[0][0])
        self.line = _s4p_line([(h[0],h[1]) for h in hits])
        # Three consistent physical circles fix the numbering even when all
        # detector classes are identical. A single R2 is sufficient as well.
        if (len(hits)==3 and _s4p_adjacent(hits[0],hits[1])
                and _s4p_adjacent(hits[1],hits[2])
                and math.hypot(*(hits[0][0]+hits[2][0]-2*hits[1][0]))<.5*hits[1][1]):
            return {1:hits[0],2:hits[1],3:hits[2]}
        found = {}
        if self.pos:
            # In motion the YOLO class is not allowed to rename a track.
            for h in hits:
                k = self._slot(*h[0],h[1])
                if k and k not in found:
                    found[k] = h
            if now-self.last<=.50:
                dx = dy = 0.
                if found:
                    dx = sum(h[0][0]-self.pos[k][0] for k,h in found.items())/len(found)
                    dy = sum(h[0][1]-self.pos[k][1] for k,h in found.items())/len(found)
                for k in self.pos:
                    if k not in found:
                        h = self._probe(gray,k,dx,dy)
                        if h:
                            found[k] = h
        else:
            # Endpoints about two pitches apart cannot be R2. Test the
            # middle region using fresh pixels only, with no guessed pose.
            if len(hits)==2:
                left,right = hits
                r = .5*(left[1]+right[1])
                if 5.3*r < math.hypot(*(right[0]-left[0])) < 7.2*r:
                    x,y = .5*(left[0]+right[0])
                    mid = _s4p_ring(gray,dict(x=x-r,y=y-r,w=2*r,h=2*r,score=0.,s4_arc=True))
                    if mid and _s4p_adjacent(left,mid) and _s4p_adjacent(mid,right):
                        return {1:left,2:mid,3:right}
                    return {}
            # One wrong class can still locate the middle of a complete row.
            # A lone unidentified side must never be promoted to R2.
            mid = [h for h in hits if h[2].get("label")=="circle2"]
            if len(mid)==1:
                found[2] = mid[0]
            elif len(hits)==1:
                found[2] = hits[0]
        # A side may first enter the image just as the calibrated R2
        # disappears. The previous centre can disambiguate its 2-D label
        # without contributing anything to the current control packet.
        if 2 not in found and 2 in self.pos and now-self.last<=.50:
            x,y,r = self.pos[2]
            last_mid = (np.array([x,y]),r)
            for h in hits:
                if 1 not in self.pos and _s4p_adjacent(h,last_mid):
                    found[1] = h
                if 3 not in self.pos and _s4p_adjacent(last_mid,h):
                    found[3] = h
        if 2 in found:
            middle = found[2]
            for h in hits:
                if 1 not in self.pos and _s4p_adjacent(h,middle):
                    found[1] = h
                if 3 not in self.pos and _s4p_adjacent(middle,h):
                    found[3] = h
            # Optional preview recovery only. No side is required to accept R2.
            missing = [k for k in (1,3) if k not in found and k not in self.pos]
            if missing:
                try:
                    for k,seed in _s4p_side_seeds(gray,middle,missing):
                        h = _s4p_ring(gray,seed)
                        if h and (_s4p_adjacent(h,middle) if k==1 else _s4p_adjacent(middle,h)):
                            found[k] = h
                except _S4_BAD_FIT:
                    pass
            if not self.pos and middle[2].get("label")!="circle2" and len(found)!=3:
                return {}
        return found

    def _start(self, k, hit, dark, active, boxes, values):
        b = _s4p_box(k,hit)
        boxes[k] = b
        if active and k==2:
            try:
                val = _s4p_r2(b)
            except _S4_BAD_FIT:
                val = None
            if val is None:
                return
            values[2] = val
        try:
            self.arcs[k] = _S4Arc(dark,b)
        except _S4_BAD_FIT:
            pass

    def measure(self, frame, detections, now, active):
        self.line = None
        rings = [d for d in detections if d["label"] in RING_LABELS and d["score"]>=.25]
        detections[:] = [d for d in detections if d["label"] not in RING_LABELS]
        if frame.shape[:2]!=(480,640):
            self.clear()
            return {}
        if self.entering and now-self.last>.50:
            self.clear()    # The arm may have moved since pre-calibration preview.
        self.entering = False
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        found = self._locate(gray,rings,now)
        # The geometric probes may recover additional current side rings.
        measured_line = _s4p_line([(h[0],h[1]) for h in found.values()])
        if measured_line is not None and (self.line is None or measured_line[0] >= self.line[0]):
            self.line = measured_line
        self.arcs = {}
        boxes,values = {},{}
        if found:
            dark = _s4_dark(gray)
            for k,h in found.items():
                self._start(k,h,dark,active,boxes,values)
        self._update_boxes(boxes, values, now, active)
        detections.extend(boxes[k] for k in sorted(boxes))
        # Only a current detector observation can be marked ROI. It never
        # enables a UART slot when the edge / pose checks fail.
        for d in rings:
            x,y = d["x"]+d["w"]*.5,d["y"]+d["h"]*.5
            r = max(d["w"],d["h"])*.5
            if any(math.hypot(x-b["cx"],y-b["cy"])<r for b in boxes.values()):
                continue
            k = self._slot(x,y,r)
            if not k or k not in boxes:
                detections.append(dict(d,label=RING_LABELS[k-1] if k else "ring?",
                                       cx=round(x),cy=round(y),s4_roi=True))
        self.frames = 0
        self.retry = now+.14
        self.until = now+(.85 if 2 in boxes and (not active or 2 in values) else .32)
        return values

    def follow(self, frame, now, active):
        self.line = None
        if (not self.arcs or now>=self.until or now-self.last>.22
                or self.frames>=15 or frame.shape[:2]!=(480,640)):
            return None
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        dark = _s4_dark(gray)
        values,boxes,lost = {},{},[]
        for k,arc in self.arcs.items():
            try:
                h = arc.read(gray,dark)
            except _S4_BAD_FIT:
                h = None
            if h is None:
                lost.append(k)
                continue
            val,boxes[k] = h
            if k==2 and active and val is not None:
                values[2] = val
        if not boxes:
            return None
        for k in lost:
            del self.arcs[k]
        # Retry only the missing track. Other IDs survive an occlusion.
        retry_all = lost or now>=self.retry
        if len(boxes)<len(self.pos) and (retry_all or (active and 2 not in boxes)):
            dx = sum(b["cx"]-self.pos[k][0] for k,b in boxes.items())/len(boxes)
            dy = sum(b["cy"]-self.pos[k][1] for k,b in boxes.items())/len(boxes)
            for k in self.pos:
                if k not in boxes and (k==2 or retry_all):
                    h = self._probe(gray,k,dx,dy)
                    if h:
                        self._start(k,h,dark,active,boxes,values)
            if retry_all:
                self.retry = now+.14
        self.line = _s4p_line([(np.array([b["cx"],b["cy"]]),.5*max(b["w"],b["h"]))
                               for b in boxes.values()])
        self._update_boxes(boxes, values, now, active)
        self.frames += 1
        return values,[boxes[k] for k in sorted(boxes)]


_s4_print_at = 0.


def stage4_measure(frame, detections, tracker, captured, active):
    global _s4_print_at
    try:
        observed = tracker.measure(frame,detections,captured,active)
    except _S4_BAD_FIT as exc:
        print("[S4] R2 rejected",exc)
        tracker.until = 0.
        tracker.line = None
        tracker.r2_prediction = None
        observed = {}
    if active and captured >= _s4_print_at:
        _s4_print_at = captured+1.
        if 2 in observed:
            print("[S4] mask=2 R2(%+.1f,%+.1f) mm" % tuple(observed[2][0]))
        else:
            print("[S4] mask=0 R2 missing")
    return observed


def row_boxes(detections, loaded):
    """Only current YOLO boxes. Suppress overlapping classes on one print."""
    labels = LOADED_LABELS if loaded else RING_LABELS
    boxes = []
    for d in sorted(detections, key=lambda item: -item["score"]):
        if d["label"] not in labels or d["score"] < RING_MIN_SCORE:
            continue
        if min(d["w"],d["h"]) < 10 or max(d["w"],d["h"]) < 40:
            continue
        if any(math.hypot(d["cx"]-b["cx"],d["cy"]-b["cy"]) <
               .55*max(d["w"],d["h"],b["w"],b["h"]) for b in boxes):
            continue
        boxes.append(d)
    return sorted(boxes, key=lambda d: d["cx"])


class RowAlignment:
    """One request token owns one lock. Never infer a triple from history."""
    def __init__(self, mode, token):
        self.mode, self.token = mode, token
        self.loaded = mode == CMD_LOADED_ROW
        self.missing_mid = 0
        self.mid = None
        self.line = None
        self.side = RIGHT
        self.action = WAIT
        self.count = 0

    def partial(self, boxes):
        if not boxes:
            return WAIT
        if len(boxes) == 2:
            a,b = boxes
            gap = b["cx"]-a["cx"]
            radius = .25*(max(a["w"],a["h"])+max(b["w"],b["h"]))
            # A gap of two pitches, or two isolated boxes at opposite edges.
            if a["cx"] < 320 < b["cx"] and (gap > 5.*radius or
                    (a["cx"] <= 160 and b["cx"] >= 480)):
                return BACK
        # The reference for empty image space is the image midpoint, not
        # the offset gripper. A lone circle2 is also a search observation.
        offset = .5*(boxes[0]["cx"]+boxes[-1]["cx"])-320.
        if abs(offset)>8:
            self.side = RIGHT if offset>0 else LEFT
        return self.side

    def observe(self, frame, detections):
        self.line = None
        self.count = 0
        self.action = CENTER if self.mid is not None else WAIT
        if frame.shape[:2] != (480,640):
            return {}
        boxes = row_boxes(detections, self.loaded)
        if len(boxes)>3:
            return {}  # ambiguous row, do not choose three arbitrarily
        self.count = len(boxes)
        if self.count == 3:
            # Class numbers and detector ordering are deliberately ignored.
            pts = [np.array([d["cx"],d["cy"]],dtype=float) for d in boxes]
            pitch = .5*math.hypot(*(pts[2]-pts[0]))
            r = pitch*_s4p_RADIUS/150.
            self.line = _s4p_line([(p,r) for p in pts])
            mid = boxes[1]
            self.mid = (mid["cx"],mid["cy"],r)
            self.action = CENTER
        elif self.mid is None:
            self.action = self.partial(boxes)
            return {}
        else:
            # Continue only the spatially locked print. No nearest-side
            # substitution and no motion hint after losing a side.
            x,y,r = self.mid
            match = [b for b in boxes if math.hypot(b["cx"]-x,b["cy"]-y) < .95*r]
            if len(match)!=1:
                return {}
            mid = match[0]
        x,y = mid["cx"],mid["cy"]
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        # Box size and nominal pitch only seed the edge search. Neither
        # provides a metric pose. The PnP solver sees the middle print only.
        for radius in (r, .5*max(mid["w"],mid["h"])):
            if not 26 <= radius <= 155:
                continue
            seed = dict(mid,x=x-radius,y=y-radius,w=2*radius,h=2*radius)
            hit = _s4p_ring(gray,seed,self.loaded)
            if hit is None or math.hypot(*(hit[0]-[x,y])) > .55*radius:
                continue
            pose = _s4p_r2(hit[2])
            if pose is not None:
                self.mid = (*hit[0], hit[1])
                mid.update(s4_ring=True, s4_pnp=True)
                return {2:pose}
        return {}

    def reply(self, frame, detections, seq, captured):
        try:
            observed = self.observe(frame,detections)
        except _S4_BAD_FIT:
            observed, self.line = {}, None
        # Keep a valid middle-ring measurement even if a side is missing.
        # Two fresh partials without that measurement release the lock on
        # both ends. An empty frame alone must never suggest a movement.
        if self.mid is not None and not observed and self.count in (1, 2):
            self.missing_mid += 1
            if self.missing_mid >= 2:
                self.mid = self.line = None
                self.action = self.partial(row_boxes(detections, self.loaded))
                self.missing_mid = 0
        else:
            self.missing_mid = 0
        elapsed = round((pytime.monotonic()-captured)*1000)
        packet = bytearray(_s4p_packet(observed,self.token,seq,elapsed,self.line))
        packet[1] = self.mode
        packet[14:18] = bytes((self.action,self.count,0,0))
        packet[-2] = sum(packet[1:-2]) & 255
        if _uart is not None:
            try:
                _uart.write(bytes(packet))
            except OSError:
                pass
        return observed


def _arm_side_xy(edge):
    # Side rings use the analytic circular section of the undistorted cone.
    # The existing R2 is the only iterative fit. Reject unsupported arcs.
    if edge is None or len(edge) < 35:
        return None
    ret = _s4p_pose(edge, side_only=True)
    if ret is None:
        return None
    t,n = ret
    v = t - _S4_REF*((n@t)/(n@_S4_REF))
    xy = np.array([v[0],v[1]*n[2]-v[2]*n[1]]) / math.hypot(n[1],n[2])
    return xy,t[2]


def _arm_relative(boxes, mid):
    """Current sample only. Values are in camera-plane mm, +right, +down."""
    if not mid or not boxes or math.hypot(*mid[0]) > 7.:
        return None
    sides = {b["label"]:b for b in boxes if b.get("s4_ring")}
    if not all(label in sides for label in RING_LABELS):
        return None
    try:
        ends = [_arm_side_xy(sides[label].get("_edge")) for label in ("circle1","circle3")]
        if any(h is None or abs(h[1]-mid[2])>35. for h in ends):
            return None
        a,b = [h[0]-mid[0] for h in ends]
        if not (-159. <= a[0] <= -141. and 141. <= b[0] <= 159.
                and max(abs(a[1]),abs(b[1])) <= 13. and math.hypot(*(a+b)) <= 5.):
            return None
        return (a[0],a[1],b[0],b[1])
    except _S4_BAD_FIT:
        return None


def _arm_storage(frame, detections):
    # Mode 3 keeps its original heading and pixel alignment. Use the current
    # image inside its three search boxes, never a filtered center as a pose.
    if frame is None or frame.shape[:2]!=(480,640):
        return None
    tips = [d for d in detections if d["label"] in RING_LABELS]
    if len(tips)!=3:
        return None
    tips.sort(key=lambda d:d["cx"])
    if abs(tips[1]["cx"]-RAW_REF_X_640)>14 or abs(tips[1]["cy"]-RAW_REF_Y_640)>14:
        return None
    try:
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        hits = [_s4p_ring(gray,d) for d in tips]
        if not all(hits) or not all(_s4p_adjacent(a,b) for a,b in zip(hits,hits[1:])):
            return None
        boxes = [_s4p_box(i+1,h) for i,h in enumerate(hits)]
        mid = _s4p_r2(boxes[1])
        rel = _arm_relative(boxes,mid)
        if rel is not None:
            return tuple(mid[0])+rel
    except _S4_BAD_FIT:
        pass
    return None


def _arm_pack(values):
    data = []
    for a in values:
        q = int(round(float(a)*10))
        data.extend(((q>>8)&255,q&255))
    return data


def stage4_reply(observed, token, seq, captured, line=None, boxes=None):
    rel = _arm_relative(boxes,observed.get(2))
    elapsed = round((pytime.monotonic() - captured) * 1000)
    payload = _s4p_packet(observed, token, seq, elapsed, line)
    if rel is not None:
        body = [0x18]+list(payload[2:-2])+_arm_pack(rel)
        payload = bytes([FRAME_HEAD]+body+[sum(body)&255,FRAME_TAIL])
    if _uart is not None:
        try:
            _uart.write(payload)
        except OSError:
            pass
    return observed


def _s4_draw_line(show, line):
    if line is None:
        return
    count, angle, left, right = line
    color = (0,255,0) if abs(angle) <= 10 else (0,180,255)
    cv2.line(show, left, (right[0],left[1]), (255,255,255), 1)
    cv2.line(show, left, right, color, 2)
    cv2.putText(show, "LINE %+.1f deg (%d)" % (angle*.1,count), (10,30),
                cv2.FONT_HERSHEY_SIMPLEX,.65,color,2)


def uart_send_ring(detections, width, height, ring, frame=None, captured=None, seq=0):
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
    if ring==2 and found and captured is not None and abs(dx)<=6 and abs(dy)<=6:
        sample = _arm_storage(frame,detections)
        if sample is not None:
            age = round((pytime.monotonic()-captured)*1000)
            if 0 <= age < 230:
                body = [0x19]+body[1:]+[seq&255,age]+_arm_pack(sample)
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



# At most two measured frames from one fixed full-frame reference, approach only.
# Near the gripper every packet comes from a new inference.
S3_FOLLOW_MIN_SCORE = .70
S3_FOLLOW_MAX_S = .125
S3_SEARCH_LIMIT = 112  # maximum displacement from the last YOLO box, native pixels
S3_MAX_PX_S = 2200.
S3_FULL_RADIUS_PX = 64
S3_FRAME_S = .250
S3_POLL_S = .020  # STM32 has one mailbox and a 20 ms tracking loop.


def _pickup_far(edges):
    x0, y0, x1, y1 = edges
    return max(abs((x0+x1)*.5-RAW_REF_X_640), abs((y0+y1)*.5-RAW_REF_Y_640)) > S3_FULL_RADIUS_PX


class PickupFrames:
    """Keep only a single, recent detector reference for this colour request."""
    def __init__(self, now):
        self.anchor = None
        self.remaining = 0
        self.interval = S3_POLL_S
        self.previous = self.velocity = None
        self.since = self.last = now
        self.full = self.fast = self.tx = self.late = self.failed = 0
        self.max_gap = self.max_age = 0.

    def _observed(self, captured, target):
        x0, y0, x1, y1 = target["observed_edges"]
        x, y = (x0+x1)*.5, (y0+y1)*.5
        prior = self.previous
        self.previous = captured, target["label"], x, y
        self.velocity = None
        if prior and prior[1] == target["label"] and .012 < captured-prior[0] <= S3_FOLLOW_MAX_S:
            dt = captured-prior[0]
            vx, vy = (x-prior[2])/dt, (y-prior[3])/dt
            if math.hypot(vx, vy) <= S3_MAX_PX_S:
                self.velocity = vx, vy

    def remember(self, frame, selected, captured):
        self.anchor = None
        if selected is None:
            self.previous = self.velocity = None
            return
        if (selected is None or selected["score"] < S3_FOLLOW_MIN_SCORE or
                frame.shape[:2] != (480, 640) or not _pickup_far(selected["observed_edges"])):
            return
        x0, y0, x1, y1 = selected["observed_edges"]
        if min(x0, y0, 640-x1, 480-y1) < 8 or min(x1-x0, y1-y0) < 28:
            return
        # Include the object boundary. A plain black interior is not a template.
        patch = frame[y0-4:y1+4:2, x0-4:x1+4:2].copy()
        gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
        if gray.std() >= 16:
            self._observed(captured, selected)
            self.anchor = captured, selected, patch, gray[::2,::2].copy()
            self.remaining = 2

    def pace(self, age):
        # Distribute the ROI replies in the time left before the next full
        # capture. Do not bunch them into one STM32 polling interval.
        period = 1. / CAMERA_FPS
        self.interval = S3_POLL_S
        if age + period >= S3_FOLLOW_MAX_S:
            self.remaining = 1
        else:
            next_full = (int(age/period)+2) * period
            self.interval = max(S3_POLL_S, min(period, .5*(next_full-age-.002)))

    def measure(self, frame, captured, label):
        # Both measurements use the original detector timestamp and patch.
        # Never advance a reference from template outputs or on any failure.
        ref = self.anchor
        hit = self.follow(frame, captured, label)
        if hit is not None:
            self._observed(captured, hit)
        if hit is not None and self.remaining > 1:
            self.remaining -= 1
            self.anchor = ref
        return hit

    def follow(self, frame, captured, label):
        anchor, self.anchor = self.anchor, None
        if anchor is None or frame.shape[:2] != (480, 640):
            return None
        stamp, selected, patch, coarse = anchor
        if label != selected["label"] or not 0 < captured-stamp <= S3_FOLLOW_MAX_S:
            return None
        x0, y0, x1, y1 = selected["observed_edges"]
        # A fixed 20-pixel search frequently loses fast material. Size the
        # search using acquisition times. Motion only positions the search
        # window. A position is never sent without a match on this frame.
        dt = captured-stamp
        mx = my = 0
        size = min(x1-x0, y1-y0)
        if self.velocity is not None:
            age = captured-self.previous[0]
            mx = self.previous[2] - (x0+x1)/2 + age*self.velocity[0]
            my = self.previous[3] - (y0+y1)/2 + age*self.velocity[1]
            radius = min(64, max(28, int(18+500*dt)))
        else:
            radius = min(64, int(.65*size), int(12+S3_MAX_PX_S*dt))
        limit = min(S3_SEARCH_LIMIT, int(10+S3_MAX_PX_S*dt))
        # Quarter-scale grey search, then a small colour refinement at
        # half scale. Both samples align with the same reference grid.
        left = int(math.ceil(max(-limit, mx-radius, 4-x0)/4))*4
        top = int(math.ceil(max(-limit, my-radius, 4-y0)/4))*4
        right = int(math.floor(min(limit, mx+radius, 636-x1)/4))*4
        bottom = int(math.floor(min(limit, my+radius, 476-y1)/4))*4
        if right-left < 12 or bottom-top < 12:
            return None
        area = frame[y0-4+top:y1+4+bottom:4, x0-4+left:x1+4+right:4]
        scores = cv2.matchTemplate(cv2.cvtColor(area, cv2.COLOR_BGR2GRAY),
                                   coarse, cv2.TM_CCOEFF_NORMED)
        _, peak, _, (x,y) = cv2.minMaxLoc(scores)
        if not (peak >= .76):
            return None
        scores[max(0,y-2):y+3, max(0,x-2):x+3] = -1
        if scores.max() >= peak-.035:
            return None
        dx, dy = left+4*x, top+4*y
        ax, ay = max(left, dx-6), max(top, dy-6)
        bx, by = min(right, dx+6), min(bottom, dy+6)
        fine = frame[y0-4+ay:y1+4+by:2, x0-4+ax:x1+4+bx:2]
        scores = cv2.matchTemplate(fine, patch, cv2.TM_CCOEFF_NORMED)
        _, peak, _, (x,y) = cv2.minMaxLoc(scores)
        if not (peak >= .90 and 0 < x < scores.shape[1]-1 and 0 < y < scores.shape[0]-1):
            return None
        candidate = fine[y:y+patch.shape[0], x:x+patch.shape[1]]
        if max(cv2.mean(cv2.absdiff(candidate, patch))[:3]) > 14:
            return None
        dx, dy = ax+2*x, ay+2*y
        edges = x0+dx, y0+dy, x1+dx, y1+dy
        if not _pickup_far(edges):
            return None
        settings = blue_config()
        if label in BLUE_LABELS:
            blue = blue_hsv_detection(frame, *edges, settings)
            if not blue or blue[0] != label:
                return None
        elif label in settings and not material_matches_hsv(frame, *edges, settings[label], settings["ratio"]):
            return None
        return dict(selected, x=edges[0], y=edges[1], w=x1-x0, h=y1-y0,
                    cx=(x0+x1)//2+dx, cy=(y0+y1)//2+dy, observed_edges=edges)

    def record(self, captured, sent):
        now = pytime.monotonic()
        age = now-captured
        self.max_age = max(self.max_age, age)
        if not sent:
            self.failed += 1
        elif age > S3_FRAME_S:
            self.late += 1
        else:
            self.tx += 1
            self.max_gap = max(self.max_gap, now-self.last)
            self.last = now
        if now-self.since >= 2.:
            print("[S3] tx=%.1f fps full=%d roi=%d max_age=%.0fms max_gap=%.0fms late=%d err=%d" %
                  (self.tx/(now-self.since), self.full, self.fast, 1000*self.max_age,
                   1000*self.max_gap, self.late, self.failed))
            self.since = now
            self.full = self.fast = self.tx = self.late = self.failed = 0
            self.max_age = self.max_gap = 0.


def pickup_mode_change(current):
    """Consume a repeat without resetting the tracker or dropping a valid frame."""
    cmd = uart_poll_command()
    if cmd == current:
        if current is not None and current[0] in (CMD_STAGE3, CMD_STAGE3_OBJECTS):
            _raw_watch["until"] = pytime.monotonic()+60.
        return None
    if cmd is not None and cmd[0] == CMD_CAMERA_GYRO:
        uart_send_camera_gyro()
        return None
    return cmd


def stage3_send(watch, detections, frame, captured, mode, stats=None):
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
    gyro_ok, rate = _pickup_gyro.sample() if _pickup_gyro is not None else read_camera_gyro()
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
    elif pytime.monotonic()-captured > .180:
        # Legacy 0x0F carries no age. Drop slow images here, leaving time
        # for the serial link and controller to consume a current position.
        if stats is not None:
            stats.late += 1
        return None, []
    sent = False
    if _uart is not None:
        try:
            packet = bytes([FRAME_HEAD] + body + [sum(body) & 0xFF, FRAME_TAIL])
            written = _uart.write(packet)
            sent = written is None or written == len(packet)
        except Exception:
            pass
    if stats is not None:
        stats.record(captured, sent)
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


def _qr_auto_exposure(cam):
    try:
        from maix import camera
        cam.exp_mode(camera.AeMode.Auto)
    except (AttributeError, TypeError, RuntimeError, OSError):
        pass


def _qr_gray(img):
    # 只在当前 read 周期内使用相机缓冲，不把视图交给显示线程。
    arr = image.image2cv(img, ensure_bgr=False, copy=False)
    if arr.ndim == 2:
        return arr
    if arr.shape[2] == 1:
        return arr[:, :, 0]
    return cv2.cvtColor(arr, cv2.COLOR_RGB2GRAY)


class QRLight:
    """优先用定位框测光。改变曝光后继续解码，留给 ISP 几帧生效时间。"""
    def __init__(self, cam):
        self.cam = cam
        self.next_at = pytime.monotonic() + QR_METER_S
        self.exposure = 0
        self.base = 0
        self.bracket = 0

    def adjust(self, gray, box, now):
        if now < self.next_at:
            return
        self.next_at = now + QR_METER_S
        h, w = gray.shape
        x, y, r, b = box or (w//4, h//4, 3*w//4, 3*h//4)
        sx, sy = max(1, (r-x)//64), max(1, (b-y)//48)
        roi = gray[y:b:sy, x:r:sx]
        if not roi.size:
            return
        lo, white = np.percentile(roi, (10, 85))
        glare = white >= 249 or (lo > 160 and white - lo < 50)
        dark = white < 115
        if AUTO_LIGHT and _light is not None:
            duty = _light["duty"]
            target = 0 if glare or white > 220 else duty
            if dark:
                target = min(LIGHT_DUTY_MAX, max(LIGHT_DUTY_MIN, duty + 8))
            if target != duty:
                try:
                    _light["pwm"].duty(target)
                    _light["duty"] = target
                except Exception:
                    pass
        # 先让自动曝光稳定，再按局部亮度修正。正常亮度仍未读出时，
        # 围绕实测曝光短、长交替，覆盖亮斑与阴影；不插入额外取帧或延时。
        if not self.exposure:
            try:
                self.exposure = int(self.cam.exposure())
            except Exception:
                self.exposure = 0
            if self.exposure <= 0:
                self.exposure = 3000
        if dark or glare:
            target = self.exposure * (1.7 if dark else .55)
            self.bracket = 0
        else:
            if not self.bracket:
                self.base = self.exposure * min(1.25, max(.8, 185. / max(white, 1)))
            target = self.base * (1., .55, 1.6, 1.)[self.bracket]
            self.bracket = (self.bracket + 1) % 4
        target = int(max(QR_EXPOSURE_MIN_US, min(QR_EXPOSURE_MAX_US, target)))
        if target != self.exposure:
            try:
                self.cam.exposure(target)
                self.exposure = target
            except Exception:
                pass


def light_off():
    if _light is not None:
        try:
            _light["pwm"].duty(0)
            _light["duty"] = 0.0
        except Exception:
            pass


def show_qr_unavailable(disp):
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
    except Exception as exc:
        print("      提示画面绘制失败:", exc)


def open_qr_camera(deadline=None):
    """在扫码窗口内取到有效图像才算打开成功。"""
    from maix import camera
    for w, h in QR_RESOLUTIONS:
        uart_camera_ready_tick()
        if app.need_exit() or (deadline is not None and pytime.monotonic() >= deadline):
            break
        cam = None
        try:
            try:
                cam = camera.Camera(w, h, fps=CAMERA_FPS)
            except TypeError:
                cam = camera.Camera(w, h)
            _qr_auto_exposure(cam)
            got = False
            for _ in range(QR_WARMUP_FRAMES):
                uart_camera_ready_tick()
                left = 300 if deadline is None else int((deadline - pytime.monotonic()) * 1000)
                if app.need_exit() or left <= 0:
                    break
                frame = cam.read(block=True, block_ms=min(300, left))
                if frame is not None and frame.width() > 0:
                    got = True
            if got:
                print("[QR] %dx%d  目标 %d FPS" % (w, h, CAMERA_FPS))
                return cam
        except Exception as exc:
            print("[QR] %dx%d 打开或取帧失败" % (w, h), exc)
        if cam is not None:
            try:
                cam.close()
            except Exception:
                pass
    return None


def _qr_fast_image(img):
    try:
        if img.width() > QR_FAST_WIDTH:
            return img.resize(QR_FAST_WIDTH, round(QR_FAST_WIDTH*img.height()/img.width()))
    except Exception:
        pass
    return img


def _qr_box(gray, index=0):
    """先寻找密集的黑白跳变，再在原始像素上核对嵌套定位方块。"""
    h, w = gray.shape
    scale = max(1, w // 640)
    small = cv2.resize(gray, (w//scale, h//scale), interpolation=cv2.INTER_AREA) if scale > 1 else gray
    detail = cv2.absdiff(small, cv2.blur(small, (5, 5)))
    # 截断高对比度单边缘，防止白纸边界压过暗处的小码。
    dense = cv2.blur(cv2.min(detail, 22), (15, 15))
    if index % 3:
        # 交替使用整图和半幅重叠区域。
        # 在复杂背景中也轮流看不同区域，不长期锁定在同一块纹理上。
        dh, dw = dense.shape
        tile = index - index//3 - 1
        x0, y0 = (tile%2)*dw*2//5, ((tile//2)%2)*dh*2//5
        x1, y1 = x0 + dw*3//5, y0 + dh*3//5
    else:
        x0, y0, x1, y1 = 0, 0, dense.shape[1], dense.shape[0]
    _, strength, _, peak = cv2.minMaxLoc(dense[y0:y1, x0:x1])
    if strength < 3:
        return None
    cx, cy = (x0 + peak[0])*scale, (y0 + peak[1])*scale
    ox, oy = max(0, cx-104), max(0, cy-104)
    patch = gray[oy:cy+104, ox:cx+104]
    mask = cv2.adaptiveThreshold(patch, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                 cv2.THRESH_BINARY_INV, 19, 4)
    contours, tree = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)[-2:]
    if tree is None:
        return None
    child = tree[0, :, 2]
    outer = np.flatnonzero(child >= 0)
    centres = []
    for i in outer[child[outer] >= 0]:
        x, y, a, b = cv2.boundingRect(contours[i])
        if min(a, b) < 6 or max(a, b) > min(a, b)*2 or max(a, b) > 72:
            continue
        ix, iy, iw, ih = cv2.boundingRect(contours[child[child[i]]])
        if not (.19*a <= iw <= .71*a and .19*b <= ih <= .71*b):
            continue
        if abs(ix+iw*.5-x-a*.5) > .18*a or abs(iy+ih*.5-y-b*.5) > .18*b:
            continue
        centres.append((ox+x+.5*a, oy+y+.5*b, max(a,b)))
        if len(centres) >= 12:
            break
    if not centres:
        return None
    def group(p):
        x, y, size = p
        return [q for q in centres if .6*size <= q[2] <= 1.65*size and
                max(abs(x-q[0]), abs(y-q[1])) <= 4.8*size]
    best = max((group(p) for p in centres), key=lambda g:
               (min(3,len(g)), -abs(g[0][0]-cx)-abs(g[0][1]-cy)))
    xx, yy, sizes = zip(*best)
    x, y = (min(xx)+max(xx))*.5, (min(yy)+max(yy))*.5
    span = max(max(xx)-min(xx), max(yy)-min(yy))
    radius = int(max(24, .5*span + max(sizes)*(1.22 if len(best)>=3 else 3.55)))
    return max(0, int(x)-radius), max(0, int(y)-radius), min(w, int(x)+radius), min(h, int(y)+radius)


def _qr_tile(gray, index):
    # 中心优先，随后重叠覆盖左右和四角，避免切掉跨边界的小码。
    h, w = gray.shape
    a, b = min(w, 512), min(h, 432)
    col, row = ((1,1), (0,0), (2,2), (0,2), (2,0), (1,0), (1,2))[index % 7]
    x, y = (w-a)*col//2, (h-b)*row//2
    return x, y, x+a, y+b


def _qr_patch(gray, box, level):
    x, y, r, b = box
    patch = gray[y:b, x:r]
    zoom = 2. if level == 1 else 3. if level == 4 else 4.
    scale = min(zoom, QR_PATCH_SIDE / max(patch.shape))
    interp = cv2.INTER_CUBIC if scale > 1 else cv2.INTER_AREA
    if scale > 1 and (level == 4 or (level == 1 and max(patch.shape) < 150)):
        # 小码先补偿轻微失焦，再放大。两种插值在不同帧尝试。
        patch = cv2.addWeighted(patch, 2., cv2.GaussianBlur(patch, (5, 5), 0), -1., 0.)
        if level == 4:
            interp = cv2.INTER_NEAREST
    patch = cv2.resize(patch, (max(1, round((r-x)*scale)), max(1, round((b-y)*scale))),
                       interpolation=interp)
    if level == 2:
        # 局部去阴影，并给印刷模糊的黑白边界增加对比度。
        bg = cv2.blur(patch, (41, 41))
        patch = cv2.divide(patch, cv2.max(bg, 8), scale=180.)
        patch = cv2.addWeighted(patch, 1.5, cv2.GaussianBlur(patch, (5,5), 0), -.5, 0)
    elif level == 3:
        patch = cv2.adaptiveThreshold(patch, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                      cv2.THRESH_BINARY, 35, 5)
    else:
        patch = cv2.normalize(patch, None, 0, 255, cv2.NORM_MINMAX)
    return cv2.copyMakeBorder(patch, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)


def _qr_try_detect(work, level=0):
    """每帧只调用一次解码器。遍历所有返回值，防止无关二维码盖住任务码。"""
    types = getattr(image, "QRCodeDecoderType", None)
    name = "QRCODE_DECODER_TYPE_ZXING" if level == 4 else "QRCODE_DECODER_TYPE_QUIRC"
    decoder = getattr(types, name, None)
    try:
        try:
            qrs = work.find_qrcodes(decoder_type=decoder) if decoder is not None else work.find_qrcodes()
        except TypeError:
            qrs = work.find_qrcodes()
        for qr in qrs or ():
            value = qr.payload()
            if isinstance(value, bytes):
                value = value.decode("utf-8", "ignore")
            if isinstance(value, str) and parse_task_code(value.strip()):
                return value.strip(), qr
        if qrs and level == 0:
            return None, qrs[0]
    except Exception:
        pass
    return None, None


class QRReader:
    """预处理分摊到不同帧。首次命中后在新帧复用相同区域与算法。"""
    def __init__(self, cam):
        self.meter = QRLight(cam)
        self.box = self.crop = None
        self.misses = self.tile = self.level = 0
        self.candidate = None
        self.count = 0

    def read(self, img):
        pending = self.count > 0
        if not pending:
            self.level = (0, 1, 2, 3, 4)[self.misses % 5]
        level = self.level
        gray = None
        try:
            if level:
                gray = _qr_gray(img)
                if not pending and level == 1:
                    self.box = _qr_box(gray, self.misses // 5)
                if not pending:
                    self.crop = self.box or _qr_tile(gray, self.tile)
                    if not self.box:
                        self.tile += 1
                patch = _qr_patch(gray, self.crop, level)
                work = image.cv2image(patch, copy=False)
            else:
                work = _qr_fast_image(img)
        except Exception:
            # 旧版 MaixPy 不支持图像转换时仍可直接使用相机帧。
            work = _qr_fast_image(img)
            level = 0
        payload, qr = _qr_try_detect(work, level)
        digits = parse_task_code(payload) if payload else None
        if digits:
            self.count = self.count + 1 if digits == self.candidate else 1
            self.candidate = digits
        else:
            self.count = 0
            self.misses += 1
            now = pytime.monotonic()
            if now >= self.meter.next_at:
                try:
                    self.meter.adjust(gray if gray is not None else _qr_gray(img), self.box, now)
                except Exception:
                    self.meter.next_at = now + QR_METER_S
        # 局部图像的坐标不能作为车辆对中指令。
        return digits, qr if level == 0 else None, work.width(), work.height()


def _qr_preview(img, video):
    if video is not None:
        try:
            # Camera buffers can be reused on the next read. Hand only an
            # owned copy to the LCD worker.
            video.put(image.image2cv(_qr_fast_image(img), ensure_bgr=True, copy=True), realtime=True)
        except Exception:
            pass


def qr_center_align(cam_qr, video, deadline, decode):
    """
    扫码前的视觉对中 + 同步扫码：把二维码移动到画面正中央。

    背景：车可能没能精确到达扫码任务点，码会偏在画面一侧。
    直接在偏的位置开始大幅扫描容易把码扫出视野，所以先小步对准。
    对齐过程中【同时持续解码】——码本来就看得清时，不必等对齐完，
    直接就能拿到任务码。

    做法（闭环）：
      1. 每帧找码并尝试解码；解出有效任务码 → 直接回传给主控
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
    cand = None
    cand_cnt = 0
    last_frame = pytime.monotonic()

    move_ready = 0.0
    for _ in range(CENTER_MAX_ITERS):
        uart_camera_ready_tick()
        if pytime.monotonic() >= deadline:
            print("      [对中] 进入前移搜索")
            return None, False

        budget = max(1, min(40, int((deadline - pytime.monotonic()) * 1000)))
        img = cam_qr.read(block=True, block_ms=budget)
        now = pytime.monotonic()
        if now-last_frame > S3_FRAME_S:
            cand, cand_cnt = None, 0
            if move_ready > now:
                uart_scan_stop()
                move_ready = 0.
        if img is None:
            pytime.sleep(0.01)
            continue
        last_frame = now
        digits, qr, source_w, source_h = decode(img)
        if digits:
            if digits == cand:
                cand_cnt += 1
            else:
                cand = digits
                cand_cnt = 1
            if cand_cnt >= 2:
                print("      [对中] 对中过程已读到任务码: %s"
                      % "".join(map(str, digits)))
                return digits, True
            continue  # 已有一帧有效码，优先读取下一帧确认。
        else:
            cand_cnt = 0

        if qr is None:
            print("      [对中] 视野内未找到二维码，转普通扫描")
            return None, False

        w, h = img.width(), img.height()
        cx_img, cy_img = w // 2, h // 2
        try:
            sx, sy = w / source_w, h / source_h
            qx, qy = round(qr.x() * sx), round(qr.y() * sy)
            qw, qh = round(qr.w() * sx), round(qr.h() * sy)
            qcx, qcy = qx + qw // 2, qy + qh // 2
        except Exception:
            return None, False

        # 对中控制沿用原 640 x 480 的像素尺度。
        err_x = round((qcx - cx_img) * 640 / w)
        err_y = round((qcy - cy_img) * 480 / h)

        # 画面显示：中心十字 + 码中心连线
        try:
            img.draw_line(cx_img - 20, cy_img, cx_img + 20, cy_img,
                          image.COLOR_RED, 1)
            img.draw_line(cx_img, cy_img - 20, cx_img, cy_img + 20,
                          image.COLOR_RED, 1)
            img.draw_line(cx_img, cy_img, qcx, qcy, image.COLOR_GREEN, 2)
            img.draw_rect(qx, qy, qw, qh, image.COLOR_GREEN, 2)
        except Exception:
            pass

        _qr_preview(img, video)
        if pytime.monotonic() < move_ready:
            continue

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
        if deadline - pytime.monotonic() < CENTER_STEP_T * 0.1:
            return None, False
        uart_send_scan(int(vx), int(vy), CENTER_STEP_T)
        # Observe during the move and settling period, but never issue
        # another movement command before the original cooldown expires.
        move_ready = pytime.monotonic() + CENTER_STEP_T * 0.1 + CENTER_SETTLE_S

    print("      [对中] 达到迭代上限，转普通扫描")
    uart_scan_stop()
    return None, False


def qr_scan_loop(cam_qr, disp, _unused=None, on_result=None, timeout_s=QR_SCAN_TIMEOUT_S,
                 enable_move=True, still_s=QR_SEARCH_AFTER_S):
    video = S4Video(disp) if disp is not None else None
    try:
        return _scan_frames(cam_qr, video, on_result, timeout_s, enable_move, still_s)
    finally:
        if video is not None:
            video.stop()
        _qr_auto_exposure(cam_qr)
        light_off()


def _scan_frames(cam_qr, video, on_result, timeout_s, enable_move, still_s):
    t0 = pytime.monotonic()
    deadline = t0 + timeout_s
    search_at = min(t0 + still_s, deadline)
    move_end = 0.
    scan_step = 0
    qr_stats_at, decoded, total = t0, 0, 0
    reader = QRReader(cam_qr)
    last_image = None

    def decode(img):
        nonlocal qr_stats_at, decoded, total, last_image
        captured = pytime.monotonic()
        if last_image is not None and captured-last_image > S3_FRAME_S:
            reader.count, reader.candidate = 0, None
        last_image = captured
        result = reader.read(img)
        now = pytime.monotonic()
        decoded += 1
        total += 1
        if now - qr_stats_at >= 1.0:
            print("[QR] decode FPS:%.1f" % (decoded / (now - qr_stats_at)))
            qr_stats_at, decoded = now, 0
        return result

    def confirm(digits):
        elapsed = pytime.monotonic() - t0
        if on_result is not None:
            on_result(digits)
        print("[QR] %d frames, %.0f ms, %.1f FPS, level=%d" %
              (total, elapsed * 1000., total / max(elapsed, .001), reader.level))
        for _ in range(4):
            pytime.sleep(.06)
            if on_result is not None:
                on_result(digits)
        return digits

    def search_tick(now):
        nonlocal scan_step, move_end
        if last_image is None or now-last_image > S3_FRAME_S:
            if move_end > now:
                uart_scan_stop()
                move_end = 0.
            return
        if (enable_move and not reader.count and search_at <= now < deadline
                and now >= move_end and scan_step < QR_SEARCH_MAX_STEPS):
            uart_send_scan(QR_SEARCH_FORWARD_VX, 0, SCAN_STEP_T)
            scan_step += 1
            move_end = now + SCAN_STEP_T * .1

    # 对中与后续识别共用候选和曝光，跨阶段的相邻两帧也能确认。
    if enable_move and ENABLE_CENTER_ALIGN:
        early_digits, _aligned = qr_center_align(cam_qr, video, search_at, decode)
        if early_digits and pytime.monotonic() < deadline:
            return confirm(early_digits)

    while not app.need_exit():
        uart_camera_ready_tick()
        now = pytime.monotonic()
        if now >= deadline:
            break
        search_tick(now)
        until = search_at if now < search_at else deadline
        budget = max(1, min(40, int((until - now) * 1000)))
        img = cam_qr.read(block=True, block_ms=budget)
        if img is None:
            pytime.sleep(.005)
            continue
        digits, _, _, _ = decode(img)
        now = pytime.monotonic()
        if now >= deadline:
            break
        if digits and reader.count >= 2:
            return confirm(digits)
        search_tick(now)
        if video is not None:
            try:
                cx, cy = img.width() // 2, img.height() // 2
                img.draw_line(cx - 20, cy, cx + 20, cy, image.COLOR_RED, 1)
                img.draw_line(cx, cy - 20, cx, cy + 20, image.COLOR_RED, 1)
            except Exception:
                pass
            _qr_preview(img, video)
    uart_scan_stop()
    print("[QR] 本次未确认任务码")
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
                try:
                    cap = try_open_video_device(dev)
                except (cv2.error, OSError):
                    cap = None
                if cap is not None:
                    return cap, dev
        pytime.sleep(0.5)
        waited += 0.5
        tick += 1
        if tick % 20 == 0:
            print("      等待摄像头... %ds | /dev/video=%s" % (int(waited), list_video_devices()))
    return None, None


class LatestCamera:
    """One USB reader. Publish a frame and its own acquisition time together."""
    def __init__(self, cap):
        self.cap = cap
        self.worker = None
        self.pending = None
        self.running = True
        try:
            import threading
            self.ready = threading.Condition()
            self.worker = threading.Thread(target=self._read, daemon=True)
            self.worker.start()
        except Exception:
            self.worker = None  # Same synchronous capture if threading is unavailable.

    def _read(self):
        try:
            self._capture()
        finally:
            self.cap.release()  # Only the reader may close a blocked capture.

    def _capture(self):
        while self.running:
            try:
                ok, frame = self.cap.read()
            except Exception:
                ok, frame = False, None
            stamp = pytime.monotonic()
            with self.ready:
                self.pending = (ok, frame, stamp)
                self.ready.notify()
            if not ok:
                pytime.sleep(.02)

    def read(self, timeout=.25):
        if self.worker is None:
            try:
                ok, frame = self.cap.read()
            except Exception:
                ok, frame = False, None
            return ok, frame, pytime.monotonic()
        with self.ready:
            if self.pending is None:
                self.ready.wait(timeout)
            result, self.pending = self.pending, None
        return result if result is not None else (False, None, None)

    def release(self):
        self.running = False
        if self.worker is not None:
            self.worker.join(.10)
        else:
            self.cap.release()


class S4Video:
    """Only the latest local LCD frame waits. UART never waits on the display."""
    def __init__(self, disp):
        self.disp = disp
        self.active = None
        self.frames = deque(maxlen=1)
        self.count = 0
        self.disabled = disp is None

    def _show(self, frame, detections, selected, line, prediction):
        # Annotate a copy only when the display or the ring overlay needs it.
        show = frame
        if (self.disp is not None or line is not None) and (detections or selected or line is not None or prediction is not None):
            show = frame.copy()
            for item in detections:
                if item["score"] >= MATERIAL_MIN_SCORE or item["label"] not in MATERIAL_LABELS:
                    draw_detection(show, item, selected=item is selected)
            if selected and selected["score"] < MATERIAL_MIN_SCORE:
                draw_detection(show, selected, selected=True)
            _s4_draw_line(show, line)
            if prediction is not None:
                cx, cy, r = prediction
                amber = (0, 180, 255)
                cv2.rectangle(show, (cx-r,cy-r), (cx+r,cy+r), amber, 1)
                cv2.putText(show, "R2 PRED", (max(0,cx-r),max(16,cy-r-4)),
                            cv2.FONT_HERSHEY_SIMPLEX, .5, amber, 1)
        self.disp.show(image.cv2image(show, bgr=True))
        self.count += 1

    def _run(self):
        try:
            while self.running:
                self.wake.wait(.15)
                self.wake.clear()
                if self.running and self.frames:
                    self._show(*self.frames.popleft())
        except Exception as exc:
            print("[LCD] 本地预览暂停", exc)
            self.disabled = True

    def put(self, frame, detections=(), selected=None, line=None, prediction=None, realtime=False):
        packet = (frame, detections, selected, line, prediction)
        if self.active is not None and not self.running:
            if self.active.is_alive():
                return
            self.active = None
        if self.active is None and not self.disabled:
            try:
                import threading
                self.wake = threading.Event()
                self.running = True
                self.active = threading.Thread(target=self._run, daemon=True)
                self.active.start()
            except Exception as exc:
                print("[LCD] 本地预览不可用", exc)
                self.disabled = True
                self.active = None
        if not self.disabled:
            self.frames.append(packet)
            self.wake.set()

    def stop(self):
        if self.active is not None:
            self.running = False
            self.wake.set()
            self.active.join(.05)
            if not self.active.is_alive():
                self.active = None
                self.frames.clear()


def main():
    global _pickup_gyro
    print("[w1] v1.0.52 USB 640x480 @ 30 FPS target")
    cap = None
    s4_video = None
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

        print("[1/3] 初始化本地屏幕")
        try:
            disp = display.Display()
            print("      本地显示: 可用")
        except Exception as exc:
            print("      本地显示不可用，继续串口识别:", exc)
            disp = None

        # 原图采集模式只在本地屏幕显示。
        if os.path.exists(CAPTURE_FLAG):
            print("[纯采集模式] 已启用（存在 %s）" % CAPTURE_FLAG)
            print("              本地预览原图，无识别框、无扫码流程")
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
            # 不会走到这里
            return

        print("[2/3] 加载 YOLO 模型 ...")
        detector, labels = load_detector()
        if not SIM_MODE:
            _pickup_gyro = warm_pickup()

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
        mode_since = 0.
        last_command = None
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
        pickup = pending_command = None
        table_token = table_seq = 0
        pnp_token = pnp_seq = storage_seq = 0
        s4_tracker = S4Tracker()
        row = None
        s4_video = S4Video(disp)
        s4_session = None
        s4_ok = s4_full = s4_fast = s4_r2_px = 0
        s4_camera_ms = s4_vision_ms = 0.
        s4_last_mask = 0
        box_filter = DetectionBoxFilter()

        def table_superseded():
            nonlocal pending_command
            if pending_command is None:
                pending_command = pickup_mode_change(last_command)
            return pending_command is not None

        while not app.need_exit():
            uart_camera_ready_tick()
            # ---- 轮询 STM32 模式命令（原工程流程：STM32 走到扫码点发 MODE_QR）----
            command = pending_command if pending_command is not None else uart_poll_command()
            pending_command = None
            if command is not None and command[0] == CMD_CAMERA_GYRO:
                uart_send_camera_gyro()
                command = None
            if command is not None:
                mode, color = command
                if command != last_command:
                    mode_since = pytime.monotonic()
                    if _pickup_gyro is not None:
                        _pickup_gyro.enable(mode in (CMD_TABLE, CMD_STAGE3, CMD_STAGE3_OBJECTS))
                    if mode in (CMD_STAGE3, CMD_STAGE3_OBJECTS):
                        pickup = PickupFrames(mode_since)
                        box_filter.tracks.clear()
                    else:
                        pickup = None
                    last_command = command
                table_token = color if mode == CMD_TABLE else 0
                if mode in (CMD_EMPTY_ROW, CMD_LOADED_ROW) and color:
                    # Periodic 400 ms command repeats must not clear the lock.
                    if row is None or (mode,color)!=(row.mode,row.token):
                        row = RowAlignment(mode,color)
                else:
                    row = None
                pnp_token = color if mode == CMD_STAGE4_PNP or row is not None else 0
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
                elif ring_watch or pnp_token or table_token:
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
                qr_deadline = pytime.monotonic() + QR_SCAN_TIMEOUT_S
                box_filter.tracks.clear()
                table_token = pnp_token = 0
                s4_tracker.clear()
                s4_video.stop()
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
                qr_cam = open_qr_camera(qr_deadline)
                if qr_cam is None:
                    # 板载相机打不开：不能停在 USB 摄像头的最后一帧，
                    # 那看起来像"没跳到扫码状态"。这里明确刷成扫码提示画面，
                    # 并把失败原因显示到本地屏幕上，便于现场判断。
                    print("      板载相机打开失败，切到扫码提示画面")
                    show_qr_unavailable(disp)
                else:
                    # 扫码成功 → 通过 UART 把任务码发给 STM32（显示到串口屏）
                    try:
                        digits = qr_scan_loop(qr_cam, disp, on_result=uart_send_qr,
                                              timeout_s=max(0., qr_deadline - pytime.monotonic()))
                    except Exception as exc:
                        uart_scan_stop()
                        digits = None
                        print("[QR] 等待下一次相机请求", exc)
                    finally:
                        try:
                            qr_cam.close()
                        except Exception:
                            pass
                        qr_cam = None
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

            tracking = bool(pickup or table_token or pnp_token or ring_watch or material_nearest or _raw_watch["color"])
            if cap is None:
                cap, dev = open_usb_camera(wait_seconds=.5 if tracking else 3)
                if cap is not None:
                    cap = LatestCamera(cap)
                    fails = 0
                    print("      摄像头已连接:", dev)
                elif idle is not None and disp is not None:
                    disp.show(idle)  # 刷新占位画面，避免黑屏
                continue

            read_at = pytime.monotonic()
            ret, frame, captured = cap.read(.040 if tracking else .25)
            read_ms = 1000 * (pytime.monotonic() - read_at)
            if tracking and captured is None:
                # Quiescent USB reader. Service heartbeat and commands without
                # joining a thread still in read() or consuming an old image.
                continue
            if ret and captured < mode_since:
                continue  # Discard a pending frame from the preceding command.
            if not ret or frame is None:
                s4_tracker.until = 0.
                fails += 1
                if fails >= 10:
                    s4_tracker.clear()
                    box_filter.tracks.clear()
                    print("      摄像头掉线，重新等待...")
                    try:
                        cap.release()
                    except Exception:
                        pass
                    cap = None
                    if pickup:
                        pickup.anchor = None
                    elif not table_token:
                        s4_video.stop()
                    fails = 0
                pytime.sleep(0.02)
                continue
            fails = 0

            if table_token:
                # Dedicated stationary observation. Never slow the 0x11
                # moving pickup loop, and never reuse a ring prediction.
                # Display the new capture immediately. A pickup command can
                # cancel the old table solve between individual rim fits.
                s4_video.put(frame, realtime=True)
                if table_superseded():
                    continue
                table_seq = (table_seq+1)&255
                hit = _table_measure(frame, captured, table_superseded)
                if table_superseded():
                    continue
                if _uart is not None:
                    try:
                        _uart.write(_table_packet(hit,table_token,table_seq,
                            1000*(pytime.monotonic()-captured)))
                    except Exception:
                        pass
                continue

            # Fresh solve for each captured frame. No reuse across commands.
            session = (-1 if row is not None else pnp_token if pnp_token else
                       0 if not (stage3_mode or ring_watch or material_nearest or _raw_watch["color"]) else -1)
            if session != s4_session:
                s4_tracker.change(s4_session,session)
                s4_session = session
            observed = None
            fast = s4_tracker.follow(frame, captured, bool(pnp_token)) if session>=0 else None
            if stage3_mode:
                if pytime.monotonic()-captured >= S3_FRAME_S:
                    pickup.anchor = None
                    pickup.late += 1
                    continue
                try:
                    target = pickup.measure(frame, captured, _raw_watch["label"])
                except (cv2.error, ValueError):
                    target = None
                if target is None:
                    infer_at = pytime.monotonic()
                    detections = yolo_detections(detector, labels, frame, _raw_watch["label"],
                                                 pickup=True, single=stage3_mode == CMD_STAGE3)
                    detections = box_filter.update(detections, pytime.monotonic())
                    pickup.full += 1
                    slow = pytime.monotonic()-infer_at >= 1./CAMERA_FPS
                else:
                    detections = [target]
                    pickup.fast += 1
                    # A queued image can finish just after YOLO. Avoid two
                    # replies in one controller tick. Include pacing in age.
                    wait = pickup.last + pickup.interval - pytime.monotonic()
                    if wait > 0:
                        pytime.sleep(wait)
                # A switch during inference supersedes this entire result.
                pending_command = pickup_mode_change(last_command)
                if pending_command is not None:
                    continue
                selected, _ = stage3_send(_raw_watch, detections, frame, captured, stage3_mode, pickup)
                # If full inference already keeps up with the camera, use it
                # on every frame. Never start a local track on ambiguous IDs.
                if (target is None and slow and pytime.monotonic()-captured < S3_FOLLOW_MAX_S and
                        selected and sum(d["label"] == selected["label"] for d in detections) == 1):
                    pickup.remember(frame, selected, captured)
                    pickup.pace(pytime.monotonic()-captured)
                elif target is None:
                    pickup.previous = pickup.velocity = None
            elif fast is not None:
                observed, detections = fast
                selected = None
                if pnp_token:
                    pnp_seq = (pnp_seq + 1) & 255
                    stage4_reply(observed, pnp_token, pnp_seq, captured, s4_tracker.line, detections)
            else:
                # Detect on entry, after loss and periodically to check identity.
                tracked_label = None if ring_nearest or material_nearest else (
                    RING_LABELS[ring_watch - 1] if ring_watch in (1, 3) else _raw_watch["label"])
                detections = yolo_detections(detector, labels, frame, tracked_label)

                if pnp_token or material_nearest or ring_watch or any(item["label"] == _raw_watch["label"] and
                       item["score"] >= MATERIAL_MIN_SCORE for item in detections):
                    _raw_watch["crop_candidate"] = None
                else:
                    recovered = recover_cropped_target(detector, labels, frame, _raw_watch,
                                                       pytime.monotonic())
                    if recovered is not None:
                        detections.append(recovered)
                # IDLE still draws independent current pixel boxes, with no PnP.
                preview_rings = session==0 and (bool(s4_tracker.pos) or
                                  any(d["label"] in RING_LABELS for d in detections))
                if preview_rings:
                    observed = stage4_measure(frame,detections,s4_tracker,captured,False)
                    rings = [d for d in detections if d.get("s4_ring") or d.get("s4_roi")]
                    other = [d for d in detections if not (d.get("s4_ring") or d.get("s4_roi"))]
                    detections = box_filter.update(other, pytime.monotonic()) + rings
                elif not pnp_token:
                    detections = box_filter.update(detections, pytime.monotonic())
                frame_height, frame_width = frame.shape[:2]
                if pnp_token:
                    pnp_seq = (pnp_seq + 1) & 255
                    if row is not None:
                        observed = row.reply(frame,detections,pnp_seq,captured)
                    else:
                        observed = stage4_measure(frame,detections,s4_tracker,captured,True)
                        stage4_reply(observed,pnp_token,pnp_seq,captured,s4_tracker.line,detections)
                    selected = None
                elif ring_watch:
                    if ring_nearest:
                        selected = uart_send_ring_nearest(detections, frame_width, frame_height)
                    else:
                        storage_seq = (storage_seq+1)&255
                        selected = uart_send_ring(detections, frame_width, frame_height, ring_watch,
                                                  frame,captured,storage_seq)
                elif material_nearest:
                    selected = raw_send_nearest(detections, frame_width, frame_height)
                else:
                    selected = raw_watch_send(_raw_watch, detections, frame_width, frame_height,
                                              pytime.monotonic())
            s4_frame = observed is not None
            if s4_frame:
                s4_last_mask = sum(1 << (k-1) for k in observed)
                s4_ok += int(bool(observed))
                s4_r2_px += int(any(d.get("s4_ring") and d["label"]=="circle2" for d in detections))
                s4_fast += int(fast is not None)
                s4_full += int(fast is None)
                s4_camera_ms += read_ms
                s4_vision_ms += 1000*(pytime.monotonic()-captured)
            line = (row.line if row is not None else s4_tracker.line) if s4_frame else None
            prediction = s4_tracker.r2_prediction if s4_frame and row is None and pnp_token else None
            # Avoid rendering slow, filtered coordinates over a fast target.
            # The LCD and UART now refer to the same acquired edges.
            if pickup and selected:
                x0,y0,x1,y1 = selected["observed_edges"]
                shown = dict(selected, x=x0, y=y0, w=x1-x0, h=y1-y0,
                             cx=(x0+x1)//2, cy=(y0+y1)//2)
                s4_video.put(frame, [shown], shown)
            else:
                s4_video.put(frame, detections, selected, line, prediction)

            frame_count += 1
            now = pytime.monotonic()
            if not pickup and now - fps_last >= (3. if s4_full+s4_fast else 5.):
                dt = now - fps_last
                fps = frame_count / dt
                n = s4_full + s4_fast
                if n:
                    print("[S4] FPS:%.1f PnP:%.1f R2px:%.1f LCD:%.1f mask=%d full=%d fast=%d "
                          "wait=%.1fms age=%.1fms" %
                          (fps, s4_ok/dt, s4_r2_px/dt, s4_video.count/dt,
                           s4_last_mask, s4_full, s4_fast, s4_camera_ms/n,
                           s4_vision_ms/n))
                else:
                    print("FPS:%.1f DET:%d LCD:%.1f" % (fps, len(detections), s4_video.count/dt))
                s4_ok = s4_full = s4_fast = s4_r2_px = 0
                s4_video.count = frame_count = 0
                s4_camera_ms = s4_vision_ms = 0.
                fps_last = now

    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print("运行异常:", exc)
    finally:
        uart_camera_not_ready()
        if _pickup_gyro is not None:
            _pickup_gyro.stop()
            _pickup_gyro = None
        if s4_video is not None:
            s4_video.stop()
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
