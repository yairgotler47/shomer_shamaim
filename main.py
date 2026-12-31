import os
import cv2
import numpy as np
import json

from FrameProvider import FrameProvider
import calibrate
from TargetController import TargetController
from BallQueue import BallQueue
from detector import Detection, MotionBallDetector, draw_detections, match_stereo_detections, find_balls
from aim_weapon import WeaponController
from Stereo_Camera import StereoCamera
from TestVideo import TestVideo
from triangulate import StereoTriangulator
from PIL import Image
from PIL.PngImagePlugin import PngInfo
import trajectory

CAL_IMAGE_NUM = 15
THROW_SPEED_THRESHOLD = 170.0  # cm/s
MIN_FLIGHT_FRAMES = 10
MAX_FRAMES = 500
MAX_AIM_FRAMES = 10
AREA=[[-150,150],[-200,200],[0,300]]


def save_as_images(images, timestamps, folder="saved_frames", img_name=""):
    os.makedirs(folder, exist_ok=True)
    for filename in os.listdir(folder):
        if filename.endswith(".png"):
            os.remove(os.path.join(folder, filename))
            print(f"deleted: {filename}")

    if not images:
        print(f"No images to save in {folder}")
        return

    for idx, gray_img in enumerate(images):
        meta = PngInfo()
        meta.add_text("perf_counter", repr(timestamps[idx]))
        filepath = os.path.join(folder, f"frame_{img_name}_{idx:03d}.png")
        Image.fromarray(gray_img).save(filepath, pnginfo=meta)

    print(f"Saved {len(images)} images to {folder}")

def record_stereo_video(cam: StereoCamera, num_frames=500):
    back_frames = cam.read_frames()
    if back_frames is None:
        print("Failed to read initial stereo frames.")
        return

    left_back, right_back, _ = back_frames
    cv2.imshow("Stereo Preview", np.hstack((left_back, right_back)))
    cv2.waitKey(0)
    cv2.destroyWindow("Stereo Preview")
    left_frames, right_frames, timestamps = [], [], []

    for _ in range(num_frames):
        frames = cam.read_frames()
        if frames is None:
            break
        left_frame, right_frame, timestamp = frames
        left_frames.append(left_frame.copy())
        right_frames.append(right_frame.copy())
        timestamps.append(timestamp)

    save_as_images(left_frames, timestamps, folder="left_frames", img_name="left")
    save_as_images(right_frames, timestamps, folder="right_frames", img_name="right")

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


def process_stereo_video(cam: FrameProvider, triangulator, target_control, show_preview=True):

    back_frames = cam.read_frames()
    if back_frames is None:
        print("Failed to read initial stereo frames.")
        return

    left_back, right_back, _ = back_frames
    cv2.imshow("Stereo Preview", np.hstack((left_back, right_back)))
    cv2.waitKey(0)
    cv2.destroyWindow("Stereo Preview")

    left_detector = MotionBallDetector()
    right_detector = MotionBallDetector()
    counter = 0
    left_records, left_times = [], []
    right_records, right_times = [], []


    while cam.has_more_frames():

        frames = cam.read_frames()
        if frames is None:
            break

        detectors = (left_detector, right_detector)
        records = (left_records, right_records, left_times, right_times)

        center_points = find_balls(frames, detectors, records ,triangulator, record_frames=True)

        _, _, time = frames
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

    save_as_images(left_records, left_times, "images_captured_left", "left")
    save_as_images(right_records, right_times, "images_captured_right", "right")

    # if ball:
    #     trajectory.show_3d_graph(ball.center_points, ball.future_points)

    return


def main():
    RECORD_MODE = False
    if RECORD_MODE:
        cam = StereoCamera(left_idx=0, right_idx=2, width=640, height=480, fps=90)
        try:
            record_stereo_video(cam, num_frames=300)
        finally:
            cam.release()
        return

<<<<<<< HEAD
    cam = StereoCamera(left_idx=2, right_idx=1, width=640, height=480, fps=90)
    # cam = TestVideo()
    weapon = WeaponController(port="COM13", dry_run=True)
=======
    cam = StereoCamera(left_idx=0, right_idx=2, width=640, height=480, fps=90)
    #cam = TestVideo("test_new_3_balls_01/left_frames", "test_new_3_balls_01/right_frames")
    weapon = WeaponController(port=r"/dev/ttyACM0", dry_run=False)
>>>>>>> 7f170f566557f9125cd924bd15394905f4b2170d
    ball_queue = BallQueue(THROW_SPEED_THRESHOLD, MIN_FLIGHT_FRAMES, AREA, AREA)
    target = TargetController(ball_queue,weapon,MAX_AIM_FRAMES)

    try:
<<<<<<< HEAD
        run_calibration(cam)
=======
        # run_calibration(cam)
>>>>>>> 7f170f566557f9125cd924bd15394905f4b2170d
        mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()
        triangulator = StereoTriangulator(mtx1, mtx2, dist1, dist2, r, t)
        process_stereo_video(cam, triangulator, target, show_preview=False)

    finally:
        # target.draw_targets()
        weapon.reset_position()
        cam.release()


if __name__ == "__main__":
    main()


# while True:
#     #aim_weapon.send_tick_command(0,0,0,1,20)
#     center_points, left_images, right_images , aim_point= process_stereo_video(stereo_cam)

#     aim_weapon.send_tick_command(0,0,0,0,0)
#     save_as_images(left_images, "images_captured_left", "left")
#     save_as_images(right_images, "images_captured_right", "right")
