"""HSV colour detection and image-plane geometry (pure functions)."""

# 为什么默认用 HSV 颜色分割而不是 YOLO：目标是**明确的蓝色周转箱**，
# HSV 免训练、可复现、在仿真里最稳；接口预留了切换检测器的位置（node 里按 label 分发）。
# 这条决策与 docs/architecture.md 的 M5 说明一致。

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class HsvRange:
    """Inclusive HSV bounds (OpenCV convention: H in 0-179, S/V in 0-255)."""

    h_min: int = 100
    h_max: int = 130
    s_min: int = 120
    s_max: int = 255
    v_min: int = 60
    v_max: int = 255

    def lower(self) -> np.ndarray:
        """Lower bound as an OpenCV array."""
        return np.array([self.h_min, self.s_min, self.v_min], dtype=np.uint8)

    def upper(self) -> np.ndarray:
        """Upper bound as an OpenCV array."""
        return np.array([self.h_max, self.s_max, self.v_max], dtype=np.uint8)


@dataclass(frozen=True)
class Detection2D:
    """One detection in the image plane (pixel units)."""

    u: float
    v: float
    width: int
    height: int
    area: float
    confidence: float


def mask_from_hsv(bgr: np.ndarray, hsv_range: HsvRange) -> np.ndarray:
    """Return a binary mask of pixels inside the HSV range."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, hsv_range.lower(), hsv_range.upper())
    # 形态学开运算去掉噪点，闭运算填掉箱体上的高光空洞
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def largest_detection(mask: np.ndarray, min_area: float) -> Detection2D | None:
    """Return the largest contour centroid above `min_area`, or None."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    best = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(best))
    if area < min_area:
        return None

    moments = cv2.moments(best)
    if moments['m00'] <= 0.0:
        return None
    u = moments['m10'] / moments['m00']
    v = moments['m01'] / moments['m00']
    _, _, width, height = cv2.boundingRect(best)

    # 置信度：轮廓填充率（面积 / 外接矩形）——真箱体接近矩形，噪点填充率很低
    fill_ratio = area / float(max(width * height, 1))
    confidence = float(min(1.0, max(0.0, fill_ratio)))
    return Detection2D(u=u, v=v, width=width, height=height, area=area, confidence=confidence)


def detect_colour_blob(bgr: np.ndarray, hsv_range: HsvRange,
                       min_area: float) -> Detection2D | None:
    """Detect the largest colour blob in a BGR image."""
    if bgr is None or bgr.size == 0:
        return None
    return largest_detection(mask_from_hsv(bgr, hsv_range), min_area)
