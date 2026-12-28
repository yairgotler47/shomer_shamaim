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
            return None

        (_, g1, _), (raw2, g2, t2), (_, g3, _) = self.buffer

        diff1 = cv2.absdiff(g1, g2)
        diff2 = cv2.absdiff(g2, g3)
        motion_mask = cv2.bitwise_and(diff1, diff2)

        _, thresh = cv2.threshold(
            motion_mask, self.diff_thresh, 255, cv2.THRESH_BINARY)
        thresh = cv2.dilate(thresh, self.kernel, iterations=6)
        thresh = cv2.erode(thresh, self.kernel, iterations=4)

        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        detections = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if len(cnt) < 5 or not (self.min_area <= area <= self.max_area):
                continue
                    
            ellipse = cv2.fitEllipse(cnt)
            (cx, cy), (axis1, axis2), _ = ellipse
            if axis1 <= 0 or axis2 <= 0 or (axis1+axis2)/4 < 15:
                continue
            
            elongation = max(axis1, axis2) / min(axis1, axis2)
            if elongation > self.max_elongation:
                continue

            ideal_area = math.pi * axis1 * axis2 / 4.0
            match_ratio = area / ideal_area
            avg_radius = (axis1+axis2)/4
            if self.min_match <= match_ratio <= self.max_match:
                detections.append(Detection(cx,cy,avg_radius,ellipse,timestamp_s))

        return detections, raw2, t2, thresh

    def assign_contours(self,contours):
        contours_for_ball = []
        for cnt in contours:
            valid , center = check_contour(cnt,self.max_elongation,self.min_area,self.max_area)
            if not valid:
                continue
            flag = False
            for i in range(len(contours_for_ball)):
                if not contours_for_ball[i]:
                    continue
                temp_ellipse = cv2.fitEllipse(contours_for_ball[i][0])
                temp_center = temp_ellipse[0]
                print("dist: ",np.linalg.norm(np.asarray(center)-np.asarray(temp_center)))
                if np.linalg.norm(np.asarray(center)-np.asarray(temp_center)) < 20:
                    contours_for_ball[i].append(cnt)
                    flag=True
                    break
            if not flag:
                contours_for_ball.append([cnt])
        return contours_for_ball
    
    def find_best_detection(self,contours,time):
        best_det = None
        best_score = float("inf")
        for item in contours:
            area = cv2.contourArea(item)
            ellipse = cv2.fitEllipse(item)
            (cx, cy), (axis1, axis2), _ = ellipse

            ideal_area = math.pi * axis1 * axis2 / 4.0
            match_ratio = area / ideal_area
            if self.min_match <= match_ratio <= self.max_match:
                score = abs(1.0 - match_ratio)
                if score < best_score:
                    best_score = score
                    avg_radius = (axis1 + axis2) / 4.0
                    best_det = Detection(cx, cy, avg_radius, ellipse, time)
        return best_det

def find_balls(frames, detectors ,records,triangulator):
    left_detector, right_detector = detectors
    left_frame, right_frame, time = frames
    left_result = left_detector.update(left_frame, time)
    right_result = right_detector.update(right_frame, time)

    if not left_result or not right_result:
        print("Sadly here")
        return None

    
    left_dets, left_mid, mid_time , left_thresh = left_result
    right_dets, right_mid, _ , right_thresh = right_result

    left_records, right_records, left_times, right_times = records

    #left_records.append(left_mid)
    #left_times.append(time)

    #right_records.append(right_mid)
    #right_times.append(time)

    if not left_dets or not right_dets:
        return None

    matched_detections = match_stereo_detections(left_dets,right_dets)
    center_points = []
    for i in range(len(matched_detections)):
        if not matched_detections[i]:
            continue
        
        center_points.append(triangulator.triangulate_point(
                            (matched_detections[i][0].x, matched_detections[i][0].y),
                            (matched_detections[i][1].x, matched_detections[i][1].y),
                        ))
    
    left_records.append(draw_detections(left_mid, left_dets))
    left_times.append(time)

    right_records.append(draw_detections(right_mid, right_dets))
    right_times.append(time)

    return center_points



def find_all_matches(left_detections, right_detections, max_y_diff, max_radius_diff):
    l_num = len(left_detections)
    r_num = len(right_detections)
    cost_mat = [[None for _ in range(r_num)] for _ in range(l_num)]

    for l in range(len(left_detections)):
        for r in range(len(right_detections)):
            in_range = True
            x_diff = right_detections[r].x - left_detections[l].x
            y_diff = np.abs(right_detections[r].y - left_detections[l].y)
            radius_diff = np.abs(right_detections[r].radius - left_detections[l].radius)
            cost_sum = y_diff*2 + radius_diff
            if y_diff > max_y_diff or radius_diff > max_radius_diff or x_diff < -10:
                in_range = False

            if in_range:
                cost_mat[l][r] = cost_sum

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


def match_stereo_detections(left_detections, right_detections):
    # Checks whether the left and right detections belong to the same 3D ball
    matches_mat = find_all_matches( left_detections,right_detections, max_y_diff=50.0, max_radius_diff=30.0,)
    index_pairs = find_best_match(matches_mat)

    best_match = []
    for i in index_pairs:
        best_match.append((left_detections[i[0]], right_detections[i[1]]))
    return best_match




def draw_detections(gray_img, dets):
    vis = cv2.cvtColor(gray_img, cv2.COLOR_GRAY2BGR)
    for det in dets:
        if det is not None:
            cv2.ellipse(vis, det.ellipse, (0, 255, 0), 2)
            cv2.circle(vis, (int(det.x), int(det.y)), 4, (0, 0, 255), -1)
    return vis

def check_contour(cnt,max_elongation,min_area,max_area):
    area = cv2.contourArea(cnt)
    if len(cnt) < 5 or not (min_area <= area <= max_area):
        return False,None
            
    ellipse = cv2.fitEllipse(cnt)
    (cx, cy), (axis1, axis2), _ = ellipse
    if axis1 <= 0 or axis2 <= 0 or (axis1+axis2)/4 < 15:
        return False,(cx,cy)
    
    elongation = max(axis1, axis2) / min(axis1, axis2)
    if elongation > max_elongation:
        return False,None
    return True,(cx,cy)
