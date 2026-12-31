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
        diff_thresh=12,
        min_area=80.0,
        max_area=14000.0,
        max_elongation=1.8,
        ellipse_match_range=(0.74, 1.18),
    ):
        self.blur_ksize = blur_ksize
        self.diff_thresh = diff_thresh
        self.min_area = min_area
        self.max_area = max_area
        self.max_elongation = max_elongation
        self.min_match, self.max_match = ellipse_match_range

        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        self.buffer = deque(maxlen=11)

    def update(self, gray_frame, timestamp_s):
        blurred = cv2.GaussianBlur(gray_frame, self.blur_ksize, 0)
        self.buffer.append(blurred)

        if len(self.buffer) < 11:
            return None

        diff1 = cv2.absdiff(self.buffer[-1], self.buffer[-6])
        diff2 = cv2.absdiff(self.buffer[-1], self.buffer[-11])
        motion_mask = cv2.bitwise_and(diff1, diff2)

        _, thresh = cv2.threshold(
            motion_mask, self.diff_thresh, 255, cv2.THRESH_BINARY
        )

        if cv2.countNonZero(thresh) > (gray_frame.size * 0.15):
            return [], gray_frame, timestamp_s, thresh

        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, self.kernel)

        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        detections = []
        for cnt in contours:
            hull = cv2.convexHull(cnt)
            hull_area = cv2.contourArea(hull)
            if len(hull) < 5 or not (self.min_area <= hull_area <= self.max_area):
                continue

            ellipse = cv2.fitEllipse(hull)
            (cx, cy), (axis1, axis2), _ = ellipse
            avg_radius = (axis1 + axis2) / 4.0
            if axis1 <= 0 or axis2 <= 0 or avg_radius < 8:
                continue
            
            elongation = max(axis1, axis2) / min(axis1, axis2)
            if elongation > self.max_elongation:
                continue

            ideal_area = math.pi * axis1 * axis2 / 4.0
            match_ratio = hull_area / ideal_area
            if self.min_match <= match_ratio <= self.max_match:
                detections.append(
                    Detection(cx, cy, avg_radius, ellipse, timestamp_s))

        return detections, gray_frame, timestamp_s, thresh


    def find_best_detection(self,contours,time):
        best_det = None
        best_score = float("inf")
        for item in contours:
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
                score = abs(1.0 - match_ratio)
                if score < best_score:
                    best_score = score
                    avg_radius = (axis1 + axis2) / 4.0
                    best_det = Detection(cx, cy, avg_radius, ellipse, time)
        return best_det


def find_all_matches(
    left_detections,
    right_detections,
    left_rect,
    right_rect,
    max_y_diff=10.0,
    max_radius_diff=30.0,
):
    l_num = len(left_detections)
    r_num = len(right_detections)
    cost_mat = [[None] * r_num for _ in range(l_num)]

    for l in range(l_num):
        for r in range(r_num):
            x_diff = left_rect[l, 0] - right_rect[r, 0]
            y_diff = abs(left_rect[l, 1] - right_rect[r, 1])
            y_diff_raw = abs(left_detections[l].y-right_detections[r].y)
            print(f"raw y: {y_diff_raw}")
            print(f"rectified: {y_diff}")
            radius_diff = abs(
                left_detections[l].radius - right_detections[r].radius)

            if y_diff <= max_y_diff and radius_diff <= max_radius_diff and x_diff > 1.0:
                cost_mat[l][r] = y_diff * 3.0 + radius_diff

    return cost_mat


def find_best_match(matches_mat, unmatched_penalty=80.0):
    if not matches_mat or all(x is None for row in matches_mat for x in row):
        return []

    l_num = len(matches_mat)
    r_num = len(matches_mat[0])
    best_score = float("inf")
    best_pairs = []

    def backtrack(l_idx, used_r, current_pairs, current_cost):
        nonlocal best_score, best_pairs

        if l_idx == l_num:
            unmatched_l = l_num - len(current_pairs)
            unmatched_r = r_num - len(current_pairs)
            score = current_cost + unmatched_penalty * (unmatched_l + unmatched_r)
            if score < best_score:
                best_score = score
                best_pairs = list(current_pairs)
            return

        backtrack(l_idx + 1, used_r, current_pairs, current_cost)

        for r_idx in range(r_num):
            cost = matches_mat[l_idx][r_idx]
            if cost is not None and r_idx not in used_r:
                used_r.add(r_idx)
                current_pairs.append((l_idx, r_idx))
                backtrack(l_idx + 1, used_r, current_pairs, current_cost + cost)
                current_pairs.pop()
                used_r.remove(r_idx)

    backtrack(0, set(), [], 0.0)
    return best_pairs


def match_stereo_detections(left_detections, right_detections, triangulator):
    left_raw = [(d.x, d.y) for d in left_detections]
    right_raw = [(d.x, d.y) for d in right_detections]
    left_rect = triangulator.rectify_points(left_raw, is_left=True)
    right_rect = triangulator.rectify_points(right_raw, is_left=False)

    matches_mat = find_all_matches(left_detections, right_detections, left_rect, right_rect)
    index_pairs = find_best_match(matches_mat)

    if not index_pairs:
        empty = np.empty((0, 2), dtype=np.float64)
        return None

    matched_l_rect = np.array([left_rect[l] for l, _ in index_pairs], dtype=np.float64)
    matched_r_rect = np.array([right_rect[r] for _, r in index_pairs], dtype=np.float64)

    return matched_l_rect, matched_r_rect,index_pairs


def find_balls(frames, detectors, records, triangulator, record_frames=False):
    left_detector, right_detector = detectors
    left_frame, right_frame, time = frames

    left_result = left_detector.update(left_frame, time)
    right_result = right_detector.update(right_frame, time)

    if not left_result or not right_result:
        return None

    left_dets, left_mid, mid_time, left_thresh = left_result
    right_dets, right_mid, _, right_thresh = right_result

    if record_frames:
        left_records, right_records, left_times, right_times = records
        left_records.append(left_thresh)
        right_records.append(right_thresh)
        right_times.append(mid_time)
        left_times.append(mid_time)

    if not left_dets or not right_dets:
        return None

    res = match_stereo_detections(left_dets, right_dets, triangulator)
    if not res:
        return []
    matched_l_rect, matched_r_rect, index_pairs = res
    points_3d = triangulator.triangulate_matched_points(matched_l_rect, matched_r_rect)


    if record_frames:
                left_records, right_records, left_times, right_times = records
                # left_const = construct_sorted_detections(left_dets,matched_l_rect,[l for l,_ in index_pairs])
                # right_const = construct_sorted_detections(right_dets,matched_r_rect,[r for _,r in index_pairs])
                left_records.append(draw_detections(left_mid, left_dets))
                left_times.append(mid_time)
                right_records.append(draw_detections(right_mid, right_dets))
                right_times.append(mid_time)
    return list(points_3d)


def draw_detections(gray_img, dets):
    vis = cv2.cvtColor(gray_img, cv2.COLOR_GRAY2BGR)
    for i in range(len(dets)):
        if dets[i] is not None:
            i_color = 255*((i+1)/len(dets))
            cv2.ellipse(vis, dets[i].ellipse, (i_color, 0, 0), 2)
            cv2.circle(vis, (int(dets[i].x), int(dets[i].y)), 4, (0, 0, 255), -1)
    return vis

def construct_sorted_detections(dets,rect_matched_dets,indexes):
    constructed = []
    for i in range(len(indexes)):
        constructed.append(dets[indexes[i]])
    return constructed
