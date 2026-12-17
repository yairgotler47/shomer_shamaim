import time
import cv2
import numpy as np


class StereoCamera:
    def __init__(self, left_idx=1, right_idx=2, width=1920, height=1080, fps=90):
        self.cap_left = cv2.VideoCapture(left_idx, cv2.CAP_V4L2)
        self.cap_right = cv2.VideoCapture(right_idx, cv2.CAP_V4L2)

        for cap in (self.cap_left, self.cap_right):
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)

        if not (self.cap_left.isOpened() and self.cap_right.isOpened()):
            self.release()
            raise RuntimeError(
                f"Could not open webcams ({left_idx}, {right_idx}).")

    def read_frames(self):
        if not (self.cap_left.grab() and self.cap_right.grab()):
            return None

        timestamp_s = time.perf_counter()
        ret_l, frame_l = self.cap_left.retrieve()
        ret_r, frame_r = self.cap_right.retrieve()
        if not (ret_l and ret_r):
            return None

        left_gray = cv2.cvtColor(frame_l, cv2.COLOR_BGR2GRAY)
        right_gray = cv2.cvtColor(frame_r, cv2.COLOR_BGR2GRAY)
        return left_gray, right_gray, timestamp_s

    def capture_calibration_pairs(self, count):
        left_images: list[np.ndarray] = []
        right_images: list[np.ndarray] = []

        while len(left_images) < count:
            packet = self.read_frames()
            if packet is None:
                continue

            left, right, _ = packet
            cv2.imshow("Calibration", np.hstack((left, right)))
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                left_images.append(left.copy())
                right_images.append(right.copy())
                print(f"Captured {len(left_images)}/{count}")

        cv2.destroyAllWindows()
        return left_images, right_images

    def release(self) -> None:
        self.cap_left.release()
        self.cap_right.release()
