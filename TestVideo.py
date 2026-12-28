from FrameProvider import FrameProvider
import os
import cv2
import json
import numpy as np
from PIL import Image
from PIL.PngImagePlugin import PngInfo


class TestVideo(FrameProvider):
    def __init__(self, left_directory="left_frames", right_directory="right_frames"):
        self.left_directory = left_directory
        self.right_directory = right_directory
        self.frame_counter = 0
        self.num_frames = len([
            name for name in os.listdir(left_directory)
            if os.path.isfile(os.path.join(left_directory, name))
        ])

    def has_more_frames(self):
        return self.frame_counter < self.num_frames

    def read_frames(self):
        left_path = f"{self.left_directory}/frame_left_{self.frame_counter:03d}.png"
        right_path = f"{self.right_directory}/frame_right_{self.frame_counter:03d}.png"

        with Image.open(left_path) as pil_left:
            ts_str = pil_left.info.get("perf_counter")
            timestamp = float(ts_str) if ts_str is not None else None
            left_frame = np.array(pil_left.convert("L"))

        right_frame = cv2.imread(right_path, cv2.IMREAD_GRAYSCALE)

        self.frame_counter += 1
        return left_frame, right_frame, timestamp

    def release(self):
        pass
