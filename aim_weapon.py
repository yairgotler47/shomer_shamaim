import cv2
import numpy as np
import serial
import time
import math

import capture
import triangulate
import calibrate


# MIN_RAD_ROT = (np.pi*0)/100
# MAX_RAD_ROT = (np.pi*45)/100
ZERO_TOP = 20
G = 980
TRANSLATION_VEC = [-10, -5, 10]

def calc_rotation(point3d,shoot_speed, translation_vec: np.ndarray):
    curr = np.asarray(point3d, dtype=np.float64) + translation_vec
    possible_lats = [np.arctan(lat) for lat in np.roots([np.sqrt(point3d[0]**2+point3d[2]**2),(point3d[1]+(G/(2*(shoot_speed**2))*(point3d[0]**2+point3d[2]**2)*(-1),np.sqrt(point3d[0]**2+point3d[2]**2),-1*point3d[1]))])]

    lat = possible_lats[0]
    pitch = float(np.arctan2(curr[1], np.hypot(curr[2], curr[0])))
    return lat, pitch


class WeaponController:
    def __init__(
        self,
        port="COM13",
        baudrate=115200,
        translation_vec: np.ndarray = TRANSLATION_VEC,
        dry_run=False,
        shoot_speed=1000,
    ):
        self.translation_vec = np.asarray(translation_vec, dtype=np.float64)
        self.dry_run = dry_run
        self.shoot_speed=shoot_speed
        self.ser = None if dry_run else serial.Serial(
            port, baudrate, timeout=0.01)

    def send_tick_command(self, dir1, theta, dir2, phi, power_rifle=0):
        cmd = (
            f"{dir1};{int(round(theta)):03d};"
            f"{dir2};{int(round(phi)):03d};{power_rifle}"
        )
        if self.dry_run:
            print(f"dry run: {cmd}")
            return
        self.ser.write(cmd.encode())

    def send_angles(self, theta_rad, phi_rad, to_shoot=0):
        theta_steps = (theta_rad * 100.0) / np.pi
        dir_t = 1 if theta_steps < 0 else 0
        phi_steps = (phi_rad * 100.0) / np.pi - ZERO_TOP
        dir_p = 1 if phi_steps < 0 else 0
        self.send_tick_command(dir_t, abs(theta_steps),
                               dir_p, abs(phi_steps), to_shoot)

    def aim_at_point(self, point3d, to_shoot=0):
        theta, phi = calc_rotation(point3d, self.shoot_speed,self.translation_vec)
        self.send_angles(theta, phi, to_shoot=to_shoot)

    def reset_position(self):
        self.send_tick_command(0, 0, 0, 0, 0)

    def close(self):
        self.ser.close()


# def point_capture(event, x, y, flags, param):
#     state = param
#     if event == cv2.EVENT_LBUTTONDOWN:
#         print(f"Coordinate of Image: ({x}, {y})")
#         state["point"] = (x, y)
#         cv2.circle(state["image"], (x, y), radius=2,
#                    color=(180, 180, 255), thickness=-1)
#         cv2.putText(state["image"], f'({x}, {y})', (x+8, y-8),
#                     cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 255), 2)
#         cv2.imshow('image', state["image"])


# def pick_point_with_mouse(img):
#     state = {
#         "image": img.copy(),
#         "point": None,
#     }
#     cv2.imshow("image", state["image"])
#     cv2.setMouseCallback('image', point_capture, param=state)
#     cv2.waitKey(0)
#     cv2.destroyAllWindows()
#     print(state["point"])
#     return state["point"]


# def aim_at_clicked_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T, translation_vec, to_shoot):
#     _, l_frame, _, r_frame = capture.read_stereo_frames(cam_l, cam_r)
#     # l_frame = cv2.imread("lfram.png")
#     # r_frame = cv2.imread("rfram.png")
#     # print(l_frame,r_frame)
#     cv2.imwrite("lfram.png", l_frame)
#     cv2.imwrite("rfram.png", r_frame)

#     if l_frame is None or r_frame is None:
#         return False

#     pt1 = np.float64(pick_point_with_mouse(l_frame))
#     pt2 = np.float64(pick_point_with_mouse(r_frame))
#     if pt1 is None or pt2 is None:
#         return True
#     point3d = triangulate.triangulate_single(
#         mtx1, mtx2, dist1, dist2, pt1, pt2, R, T)

#     send_point_command(translation_vec, point3d, to_shoot)
#     return True


# def pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T):
#     _, l_frame, _, r_frame = capture.read_stereo_frames(cam_l, cam_r)
#     pt1 = np.float64(pick_point_with_mouse(l_frame))
#     pt2 = np.float64(pick_point_with_mouse(r_frame))
#     if pt1 is None or pt2 is None:
#         return True
#     point3d = triangulate.triangulate_single(
#         mtx1, mtx2, dist1, dist2, pt1, pt2, R, T)
#     return point3d


# def get_trans(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T):
#     black = pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T)
#     red = pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T)
#     return [black[0] - red[0], black[1] - red[1], black[2] - red[2]]


# def main():
#     cam_r = None
#     cam_l = None

#     print(cam_r)
#     cam_r = cv2.VideoCapture(2)
#     cam_l = cv2.VideoCapture(1)
#     mtx1, mtx2, dist1, dist2, R, T = calibrate.get_params()
#     # pt1 = pick_point_with_mouse(cam_r)
#     # pt2 = pick_point_with_mouse()
#     # to shoot tv = [-8,20,13]
#     translation_vec = TRANSLATION_VEC
#     while True:
#         send_tick_command(0, 0, 0, 0, 0)
#         to_shoot = input("enter one to make gun shoot: ")
#         if (to_shoot == '1'):
#             to_shoot = 1
#         else:
#             to_shoot = 0
#         aim_at_clicked_point(cam_l, cam_r, mtx1, mtx2, dist1,
#                              dist2, R, T, translation_vec, to_shoot)

#         chang = input("change: ")
#         if (chang):
#             a = float(input("1: "))
#             b = float(input("2: "))
#             c = float(input("3: "))
#             translation_vec = [a, b, c]
#             # translation_vec = get_trans(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T)

#         # if(chang == '1'):
#         #     a = float(input("1: "))
#         #     b= float(input("2: "))
#         #     c = float(input("3: "))
#         #     translation_vec = [a,b,c]

#     aim_at_clicked_point(cam_l, cam_r, mtx1, mtx2, dist1,
#                          dist2, R, T, translation_vec)


# if __name__ == "__main__":
#     main()
