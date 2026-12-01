import cv2
import math

cap = cv2.VideoCapture(1)

# Unlock max camera FPS
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)

ret, frame1 = cap.read()
ret, frame2 = cap.read()

while cap.isOpened():
    ret, frame3 = cap.read()
    if not ret:
        break

    # 1. Grayscale & blur
    g1 = cv2.GaussianBlur(cv2.cvtColor(frame1, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    g2 = cv2.GaussianBlur(cv2.cvtColor(frame2, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    g3 = cv2.GaussianBlur(cv2.cvtColor(frame3, cv2.COLOR_BGR2GRAY), (7, 7), 0)

    # 2. 3-Frame Differencing
    diff1 = cv2.absdiff(g1, g2)
    diff2 = cv2.absdiff(g2, g3)
    motion_mask = cv2.bitwise_and(diff1, diff2)

    # 3. Threshold & clean up
    _, thresh = cv2.threshold(motion_mask, 18, 255, cv2.THRESH_BINARY)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    thresh = cv2.dilate(thresh, kernel, iterations=2)
    thresh = cv2.erode(thresh, kernel, iterations=1)

    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Copy frame2 so drawings never corrupt the next frame's motion diff
    display_frame = frame2.copy()

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if len(cnt) < 5 or area < 120 or area > 14000:
            continue

        # Fit ellipse: returns ((cx, cy), (axis1, axis2), angle)
        ellipse = cv2.fitEllipse(cnt)
        (cx, cy), (axis1, axis2), _ = ellipse
        if axis1 == 0 or axis2 == 0:
            continue

        # Stricter roundness check: 1.0 = circle, 1.8 = moderately stretched oval
        elongation = max(axis1, axis2) / min(axis1, axis2)
        if elongation > 2.2:
            continue

        # Verify contour area matches the fitted shape cleanly
        ideal_ellipse_area = math.pi * (axis1 / 2.0) * (axis2 / 2.0)
        ellipse_match = area / ideal_ellipse_area

        if 0.74 <= ellipse_match <= 1.18:
            cv2.ellipse(display_frame, ellipse, (0, 255, 0), 2)
            cv2.circle(display_frame, (int(cx), int(cy)), 4, (0, 0, 255), -1)

    cv2.imshow("Ball Tracker", display_frame)

    frame1 = frame2
    frame2 = frame3

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()