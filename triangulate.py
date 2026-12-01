import cv2
import numpy as np
from scipy import linalg


class StereoTriangulator:
    def __init__(self, mtx1, mtx2, dist1, dist2, R, T):
        self.mtx1 = mtx1
        self.mtx2 = mtx2
        self.dist1 = dist1
        self.dist2 = dist2

        rt1 = np.hstack([np.eye(3), np.zeros((3, 1))])
        rt2 = np.hstack([R, T.reshape(3, 1)])
        self.P1 = mtx1 @ rt1
        self.P2 = mtx2 @ rt2

    def _dlt(self, pt1: np.ndarray, pt2: np.ndarray) -> np.ndarray:
        A = np.array([
            pt1[1] * self.P1[2, :] - self.P1[1, :],
            self.P1[0, :] - pt1[0] * self.P1[2, :],
            pt2[1] * self.P2[2, :] - self.P2[1, :],
            self.P2[0, :] - pt2[0] * self.P2[2, :],
        ], dtype=np.float64)

        _, _, vh = linalg.svd(A.T @ A, full_matrices=False)
        p3d = vh[3, :3] / vh[3, 3]
        p3d[1] = -p3d[1]
        return p3d

    def triangulate_point(self, image_point1: tuple[float, float], image_point2: tuple[float, float]) -> np.ndarray:
        p1 = np.array([[image_point1]], dtype=np.float64)
        p2 = np.array([[image_point2]], dtype=np.float64)

        undist1 = cv2.undistortPoints(p1, self.mtx1, self.dist1, P=self.mtx1)[0][0]
        undist2 = cv2.undistortPoints(p2, self.mtx2, self.dist2, P=self.mtx2)[0][0]
        return self._dlt(undist1, undist2)