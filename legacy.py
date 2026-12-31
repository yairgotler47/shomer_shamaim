# detector
def find_best_detection(self, contours, time):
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

def assign_contours(self, contours):
    contours_for_ball = []
    for cnt in contours:
        valid, center = check_contour(
            cnt, self.max_elongation, self.min_area, self.max_area)
        if not valid:
            continue
        flag = False
        for i in range(len(contours_for_ball)):
            if not contours_for_ball[i]:
                continue
            temp_ellipse = cv2.fitEllipse(contours_for_ball[i][0])
            temp_center = temp_ellipse[0]
            print("dist: ", np.linalg.norm(
                np.asarray(center)-np.asarray(temp_center)))
            if np.linalg.norm(np.asarray(center)-np.asarray(temp_center)) < 20:
                contours_for_ball[i].append(cnt)
                flag = True
                break
        if not flag:
            contours_for_ball.append([cnt])
    return contours_for_ball

def check_contour(cnt, max_elongation, min_area, max_area):
    area = cv2.contourArea(cnt)
    if len(cnt) < 5 or not (min_area <= area <= max_area):
        return False, None

    ellipse = cv2.fitEllipse(cnt)
    (cx, cy), (axis1, axis2), _ = ellipse
    if axis1 <= 0 or axis2 <= 0 or (axis1+axis2)/4 < 15:
        return False, (cx, cy)

    elongation = max(axis1, axis2) / min(axis1, axis2)
    if elongation > max_elongation:
        return False, None
    return True, (cx, cy)