import os
import time
import cv2
import numpy as np

import calibrate
import trajectory
from Ball import Ball
from detector import Detection, MotionBallDetector, draw_detection, match_stereo_detections
from aim_weapon import WeaponController
from Stereo_Camera import StereoCamera
from triangulate import StereoTriangulator

CAL_IMAGE_NUM = 15
THROW_SPEED_THRESHOLD = 170.0  # cm/s
MIN_FLIGHT_FRAMES = 10
T_M = 0.5
SHOOT_SPEED = 1000
MAX_FRAMES = 500


def save_as_images(images, folder="saved_frames", img_name=""):
    os.makedirs(folder, exist_ok=True)
    for filename in os.listdir(folder):
        if filename.endswith('.png'):
            os.remove(os.path.join(folder, filename))
            print(f"deleted: {filename}")

    if not images:
        print(f"No images to save in {folder}")
        return

    for idx, (gray_img, det) in enumerate(images):
        filepath = os.path.join(folder, f"frame_{img_name}_{idx:03d}.png")
        cv2.imwrite(filepath, draw_detection(gray_img, det))
    print(f"Saved {len(images)} images to {folder}")


def run_calibration(cam: StereoCamera):
    left_imgs, right_imgs = cam.capture_calibration_pairs(CAL_IMAGE_NUM)
    mtx1, dist1, used1 = calibrate.calibrate_camera(
        [img.copy() for img in left_imgs])
    mtx2, dist2, used2 = calibrate.calibrate_camera(
        [img.copy() for img in right_imgs])

    common = sorted(set(used1) & set(used2))
    r, t = calibrate.stereo_calibrate(
        mtx1, dist1, mtx2, dist2,
        [left_imgs[i] for i in common],
        [right_imgs[i] for i in common],
    )
    calibrate.write_params(mtx1, mtx2, dist1, dist2, r, t)


def process_stereo_video(cam, triangulator, weapon, show_preview=True):

    frames = cam.read_frames()
    if frames is None:
        print("Failed to read initial stereo frames.")
        return None

    left_back, right_back, _ = frames
    cv2.imshow("Stereo Preview", np.hstack((left_back, right_back)))
    cv2.waitKey(0)
    cv2.destroyWindow("Stereo Preview")

    left_detector = MotionBallDetector()
    right_detector = MotionBallDetector()

    ball = None
    left_records = []
    right_records = []

    for _ in range(MAX_FRAMES):

        frames = cam.read_frames()
        if frames is None:
            break

        left_gray, right_gray, time = frames
        left_det, left_mid, mid_time = left_detector.update(left_gray, time)
        right_det, right_mid, _ = right_detector.update(right_gray, time)

        if left_mid is None or right_mid is None or mid_time is None:
            continue

        if ball is not None:
            ball.predict(mid_time)

        if match_stereo_detections(left_det, right_det):
            center_point = triangulator.triangulate_point(
                (left_det.x, left_det.y),
                (right_det.x, right_det.y),
            )
            left_records.append((left_mid, left_det))
            right_records.append((right_mid, right_det))

            if ball is None:
                ball = Ball(center_point, mid_time)
            else:
                ready = ball.update(center_point, mid_time,
                                    THROW_SPEED_THRESHOLD, MIN_FLIGHT_FRAMES)
                if ready and not ball.has_aimed:
                    hit_index = trajectory.choose_hit_index(
                        ball.future_points, T_M, SHOOT_SPEED, 0.033)
                    if hit_index != -1:
                        weapon.aim_at_point(
                            ball.future_points[hit_index], to_shoot=0)
                        ball.has_aimed = True

        if show_preview:
            vis = np.hstack((
                draw_detection(left_mid, left_det),
                draw_detection(right_mid, right_det),
            ))
            cv2.imshow("Stereo Preview", vis)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

    if show_preview:
        cv2.destroyAllWindows()

    weapon.reset_position()
    save_as_images(left_records, "images_captured_left", "left")
    save_as_images(right_records, "images_captured_right", "right")

    if ball is not None:
        trajectory.show_3d_graph(ball.center_points, ball.future_points)

    return ball


def main():
    cam = StereoCamera(left_idx=0, right_idx=2, width=640, height=480, fps=90)
    weapon = WeaponController(port="COM13", dry_run=True)

    try:
        #run_calibration(cam)
        mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()
        triangulator = StereoTriangulator(mtx1, mtx2, dist1, dist2, r, t)
        process_stereo_video(cam, triangulator, weapon, show_preview=False)

    finally:
        cam.release()


if __name__ == "__main__":
    main()


# while True:
#     #aim_weapon.send_tick_command(0,0,0,1,20)
#     center_points, left_images, right_images , aim_point= process_stereo_video(stereo_cam)

#     aim_weapon.send_tick_command(0,0,0,0,0)
#     save_as_images(left_images, "images_captured_left", "left")
#     save_as_images(right_images, "images_captured_right", "right")
