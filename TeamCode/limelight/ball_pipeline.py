"""Limelight 3A SnapScript: BIOBUZZ ball detection."""
import math
import cv2
import numpy as np

# OpenCV HSV: hue 0..179 (red wraps around zero).
RANGES = ((1, ((0, 12), (165, 179)), (0, 0, 255), "RED"),
          (2, ((95, 135),), (255, 0, 0), "BLUE"),
          (3, ((18, 40),), (0, 255, 255), "POLLEN"))
MIN_SATURATION, MIN_VALUE = 90, 65
MIN_AREA, MAX_AREA = 0.0007, 0.35
MIN_ASPECT, MIN_CIRCULARITY, MIN_FILL = 0.65, 0.60, 0.70
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
MAGIC = 0x424201
BASE = 1024


def runPipeline(image, llrobot):
    height, width = image.shape[:2]
    empty = np.empty((0, 1, 2), dtype=np.int32)
    if not (0 < width < BASE and 0 < height < BASE):
        return empty, image, [0] * 8
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    detections = []
    for kind, ranges, color, label in RANGES:
        mask = np.zeros((height, width), dtype=np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, (lo, MIN_SATURATION, MIN_VALUE), (hi, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if not MIN_AREA <= area / (width * height) <= MAX_AREA:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if x <= 0 or y <= 0 or x + w >= width or y + h >= height:
                continue
            if min(w, h) / max(w, h) < MIN_ASPECT:
                continue
            perimeter = cv2.arcLength(contour, True)
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            if perimeter <= 0 or radius <= 0:
                continue
            if 4 * math.pi * area / perimeter**2 < MIN_CIRCULARITY or area / (math.pi * radius**2) < MIN_FILL:
                continue
            px, py, r = round(cx), round(cy), round(radius)
            if not (0 <= px < width and 0 <= py < height and 0 < r < BASE):
                continue
            # Each integer is exactly representable as a double: 2 bits type + 3x10 bits.
            packed = ((kind * BASE + px) * BASE + py) * BASE + r
            detections.append((area, packed, contour, (px, py), r, color, label))
    detections.sort(key=lambda hit: hit[0], reverse=True)
    selected = detections[:6]
    for _, _, _, center, radius, color, label in selected:
        cv2.circle(image, center, radius, color, 2)
        cv2.putText(image, label, (max(0, center[0] - radius), max(10, center[1] - radius)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    # Header + actual image dimensions + up to six detections. Zero means no entry.
    output = [MAGIC, width * BASE + height] + [hit[1] for hit in selected]
    output += [0] * (8 - len(output))
    return selected[0][2] if selected else empty, image, output
