import os
import cv2
import numpy as np

import calibrate
from TargetController import TargetController
from BallQueue import BallQueue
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
MAX_AIM_FRAMES = 10
AREA=[[-1.5,1.5],[0,3],[-2,2]]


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


def process_stereo_video(cam, triangulator, target_control, show_preview=True):

    frames = cam.read_frames()
    if frames is None:
        print("Failed to read initial stereo frames.")
        return

    left_back, right_back, _ = frames
    cv2.imshow("Stereo Preview", np.hstack((left_back, right_back)))
    cv2.waitKey(0)
    cv2.destroyWindow("Stereo Preview")

    left_detector = MotionBallDetector()
    right_detector = MotionBallDetector()

    left_records = []
    right_records = []

    for _ in range(MAX_FRAMES):

        frames = cam.read_frames()
        if frames is None:
            break

        left_gray, right_gray, time = frames
        left_dets, left_mid, mid_time = left_detector.update(left_gray, time)
        right_dets, right_mid, _ = right_detector.update(right_gray, time)

        if left_mid is None or right_mid is None or mid_time is None:
            continue
        if not left_dets or not right_dets:
            continue

        center_points = []
        for left_det,right_det in zip(left_dets,right_dets):
            if match_stereo_detections(left_det, right_det):
                center_points.append(triangulator.triangulate_point(
                    (left_det.x, left_det.y),
                    (right_det.x, right_det.y),
                ))
                left_records.append((left_mid, left_det))
                right_records.append((right_mid, right_det))

        target_control.refresh(center_points,time)


        # if show_preview:
        #     vis = np.hstack((
        #         draw_detection(left_mid, left_det),
        #         draw_detection(right_mid, right_det),
        #     ))
        #     cv2.imshow("Stereo Preview", vis)
        #     if cv2.waitKey(1) & 0xFF == ord("q"):
        #         break

    if show_preview:
        cv2.destroyAllWindows()

    save_as_images(left_records, "images_captured_left", "left")
    save_as_images(right_records, "images_captured_right", "right")

    # if ball:
    #     trajectory.show_3d_graph(ball.center_points, ball.future_points)

    return


def main():
    cam = StereoCamera(left_idx=0, right_idx=2, width=640, height=480, fps=90)
    weapon = WeaponController(port="COM13", dry_run=True)
    ball_queue = BallQueue(THROW_SPEED_THRESHOLD, MIN_FLIGHT_FRAMES, AREA)
    target = TargetController(ball_queue,weapon,MAX_AIM_FRAMES)

    try:
        #run_calibration(cam)
        mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()
        triangulator = StereoTriangulator(mtx1, mtx2, dist1, dist2, r, t)
        process_stereo_video(cam, triangulator, target, show_preview=False)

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
