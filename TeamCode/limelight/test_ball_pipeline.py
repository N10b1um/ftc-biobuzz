import unittest
import cv2
import numpy as np
from ball_pipeline import runPipeline, MAGIC, BASE


def unpack(value):
    value = int(value)
    return value >> 30, (value >> 20) & 1023, (value >> 10) & 1023, value & 1023


class BallPipelineTest(unittest.TestCase):
    def test_colors_red_wrap_and_distractors(self):
        hsv = np.zeros((240, 320, 3), dtype=np.uint8)
        for center, hue, radius in [((45, 40), 3, 17), ((105, 40), 178, 17),
                                    ((175, 40), 30, 15), ((245, 40), 110, 17)]:
            cv2.circle(hsv, center, radius, (hue, 220, 220), -1)
        cv2.circle(hsv, (245, 40), 6, (0, 0, 255), -1)
        cv2.rectangle(hsv, (20, 100), (70, 150), (3, 220, 220), -1)
        cv2.rectangle(hsv, (100, 110), (220, 120), (110, 220, 220), -1)
        cv2.circle(hsv, (1, 180), 16, (30, 220, 220), -1)
        _, _, data = runPipeline(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), [])
        self.assertEqual(len(data), 8)
        self.assertEqual(data[:2], [MAGIC, 320*BASE+240])
        detected = sorted(unpack(v)[:3] for v in data[2:] if v)
        self.assertEqual(detected, [(1, 45, 40), (1, 105, 40), (2, 245, 40), (3, 175, 40)])

    def test_empty_and_unsupported_size(self):
        _, _, data = runPipeline(np.zeros((240, 320, 3), dtype=np.uint8), [])
        self.assertEqual(data, [MAGIC, 320*BASE+240] + [0]*6)
        _, _, data = runPipeline(np.zeros((720, 1280, 3), dtype=np.uint8), [])
        self.assertEqual(data, [0]*8)


if __name__ == '__main__':
    unittest.main()
