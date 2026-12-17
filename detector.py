from collections import deque
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    x: float
    y: float
    radius: float
    ellipse: tuple
    timestamp: float


class MotionBallDetector:
    def __init__(
        self,
        blur_ksize=(7, 7),
        diff_thresh=18,
        min_area=120.0,
        max_area=14000.0,
        max_elongation=2.2,
        ellipse_match_range=(0.74, 1.18),
    ):
        self.blur_ksize = blur_ksize
        self.diff_thresh = diff_thresh
        self.min_area = min_area
        self.max_area = max_area
        self.max_elongation = max_elongation
        self.min_match, self.max_match = ellipse_match_range

        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.buffer = deque(maxlen=3)

    def update(self, gray_frame, timestamp_s):
        # Returns (all_ball_detections, middle_gray_frame, middle_time)
        blurred = cv2.GaussianBlur(gray_frame, self.blur_ksize, 0)
        self.buffer.append((gray_frame, blurred, timestamp_s))

        if len(self.buffer) < 3:
            return None, None, None

        (_, g1, _), (raw2, g2, t2), (_, g3, _) = self.buffer

        diff1 = cv2.absdiff(g1, g2)
        diff2 = cv2.absdiff(g2, g3)
        motion_mask = cv2.bitwise_and(diff1, diff2)

        _, thresh = cv2.threshold(
            motion_mask, self.diff_thresh, 255, cv2.THRESH_BINARY)
        thresh = cv2.dilate(thresh, self.kernel, iterations=2)
        thresh = cv2.erode(thresh, self.kernel, iterations=1)

        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_det = None
        best_score = float("inf")

        detections = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if len(cnt) < 5 or not (self.min_area <= area <= self.max_area):
                continue

            ellipse = cv2.fitEllipse(cnt)
            (cx, cy), (axis1, axis2), _ = ellipse
            if axis1 <= 0 or axis2 <= 0:
                continue

            elongation = max(axis1, axis2) / min(axis1, axis2)
            if elongation > self.max_elongation:
                continue

            ideal_area = math.pi * axis1 * axis2 / 4.0
            match_ratio = area / ideal_area
            if self.min_match <= match_ratio <= self.max_match:
                # score = abs(1.0 - match_ratio)
                # if score < best_score:
                #     best_score = score
                #     best_det = Detection(cx, cy, avg_radius, ellipse, t2)
                avg_radius = (axis1 + axis2) / 4.0
                detections.append(Detection(cx,cy,avg_radius,ellipse,t2))

        return detections, raw2, t2


def match_stereo_detections(
    left_det,
    right_det,
    max_y_diff=20.0,
    max_radius_diff=15.0,
):
    # Checks whether the left and right detections belong to the same 3D ball
    if left_det is None or right_det is None:
        return False

    return abs(left_det.radius - right_det.radius) <= max_radius_diff


def draw_detection(gray_img, det):
    vis = cv2.cvtColor(gray_img, cv2.COLOR_GRAY2BGR)
    if det is not None:
        cv2.ellipse(vis, det.ellipse, (0, 255, 0), 2)
        cv2.circle(vis, (int(det.x), int(det.y)), 4, (0, 0, 255), -1)
    return vis
