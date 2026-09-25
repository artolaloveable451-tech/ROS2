"""Colour detector tests on synthetic images (no ROS, no camera needed)."""

import numpy as np
import pytest

from warehouse_perception.color_detector import (
    Detection2D,
    HsvRange,
    detect_colour_blob,
    largest_detection,
    mask_from_hsv,
)

BLUE_BGR = (217, 64, 25)      # 与 models/tote 的材质对应（BGR）
GREEN_BGR = (40, 200, 40)


def image_with_rect(colour, width=320, height=240, rect=(100, 80, 60, 40)):
    """Return a black BGR image with one coloured rectangle (x, y, w, h)."""
    image = np.zeros((height, width, 3), dtype=np.uint8)
    x, y, w, h = rect
    image[y:y + h, x:x + w] = colour
    return image


def test_detects_blue_rectangle_centroid():
    detection = detect_colour_blob(image_with_rect(BLUE_BGR), HsvRange(), min_area=100.0)
    assert detection is not None
    assert detection.u == pytest.approx(130.0, abs=3.0)
    assert detection.v == pytest.approx(100.0, abs=3.0)
    assert detection.width == pytest.approx(60, abs=4)
    assert detection.height == pytest.approx(40, abs=4)


def test_confidence_is_high_for_a_solid_rectangle():
    detection = detect_colour_blob(image_with_rect(BLUE_BGR), HsvRange(), min_area=100.0)
    assert detection.confidence > 0.8


def test_returns_none_for_empty_image():
    assert detect_colour_blob(np.zeros((10, 10, 3), dtype=np.uint8),
                              HsvRange(), min_area=1.0) is None


def test_returns_none_when_colour_does_not_match():
    assert detect_colour_blob(image_with_rect(GREEN_BGR), HsvRange(), min_area=100.0) is None


def test_returns_none_when_blob_is_below_min_area():
    small = image_with_rect(BLUE_BGR, rect=(10, 10, 5, 5))
    assert detect_colour_blob(small, HsvRange(), min_area=250.0) is None


def test_morphology_bridges_a_small_hole():
    image = image_with_rect(BLUE_BGR)
    image[95:100, 125:130] = 0        # 箱体上的高光/空洞
    detection = detect_colour_blob(image, HsvRange(), min_area=100.0)
    assert detection is not None
    assert detection.area > 2000.0


def test_mask_is_binary_and_same_shape():
    mask = mask_from_hsv(image_with_rect(BLUE_BGR), HsvRange())
    assert mask.shape == (240, 320)
    assert set(np.unique(mask)).issubset({0, 255})


def test_largest_detection_picks_the_bigger_blob():
    image = image_with_rect(BLUE_BGR, rect=(10, 10, 20, 20))
    image[150:200, 200:280] = BLUE_BGR        # 更大的一块
    detection = largest_detection(mask_from_hsv(image, HsvRange()), min_area=50.0)
    assert detection is not None
    assert detection.u > 200.0


def test_detection_dataclass_fields_are_consistent():
    detection: Detection2D = detect_colour_blob(
        image_with_rect(BLUE_BGR), HsvRange(), min_area=100.0)
    assert detection.width > 0 and detection.height > 0
    assert detection.area <= detection.width * detection.height + 1e-6
