import cv2
import numpy as np
import serial
import time
import math

import capture
import triangulate
import calibrate
from Stereo_Camera import StereoCamera
from trajectory import solve_elevation_angle


# MIN_RAD_ROT = (np.pi*0)/100
# MAX_RAD_ROT = (np.pi*45)/100
ZERO_TOP = 20
G = 980
TRANSLATION_VEC = [-10, -5, 10]
START_THETA = 0
START_PHI = 0
BOT_RATIO = 2.25
TOP_RATIO = 2
ACCELARAION = 3000
MAX_SPEED = 3000
SHOOT_DELAY = 0.12
SHOOT_SPEED = 1700
T_M = 0.2

def calc_rotation(point,shoot_speed, translation_vec: np.ndarray):
    curr = np.asarray(point, dtype=np.float64) + translation_vec
    pitch = solve_elevation_angle(curr[0],curr[1],curr[2],shoot_speed)
    lat = float(np.arctan2(curr[0], curr[2]))
    return lat, pitch

def calc_rotation_nb(point,shoot_speed,translation_vec: np.ndarray):
    dx,dy,dz = np.asarray(point, dtype=np.float64) + translation_vec
    pitch = np.atan2(dy,np.hypot(dx, dz))
    lat = float(np.arctan2(dx, dz))
    return lat,pitch

def calc_time_rotation(steps,accelaration,max_speed):
    t1 = max_speed/accelaration
    dx1 = 0.5*t1*(accelaration**2)

    if dx1 < 0.5*steps:
        left_steps = steps - 2*dx1
        t2 = left_steps/max_speed
        return t2+t1

    t2 = steps/(accelaration**2)
    return 2*t2


class WeaponController:
    def __init__(
        self,
        port="COM13",
        baudrate=115200,
        translation_vec: np.ndarray = TRANSLATION_VEC,
        dry_run=False,
        shoot_speed=1700,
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
        print(f"command: {cmd}")
        if self.dry_run:
            # print(f"dry run: {cmd}")
            return
        self.ser.write(cmd.encode())

    def send_angles(self, theta_rad, phi_rad, to_shoot=0):
        theta_steps = ((theta_rad * 100.0) / np.pi)*BOT_RATIO
        dir_t = 1 if theta_steps < 0 else 0
        phi_steps = ((phi_rad * 100.0) / np.pi)*TOP_RATIO
        dir_p = 1 if phi_steps < 0 else 0
        #translete the gear ratio
        theta_steps = BOT_RATIO*theta_steps
        phi_steps = TOP_RATIO*phi_steps
        self.send_tick_command(dir_t, abs(theta_steps),
                               dir_p, abs(phi_steps), to_shoot)

    def aim_at_point(self, point3d, to_shoot=0):
        theta, phi = calc_rotation_nb(point3d, self.shoot_speed,self.translation_vec)
        # print(f"theta: {np.rad2deg(theta)}, phi = {np.rad2deg(phi)}")
        self.send_angles(-(theta-START_THETA), (phi-START_PHI), to_shoot=to_shoot)

    def reset_position(self):
        self.send_tick_command(0, 0, 0, 0, 0)

    def close(self):
        self.ser.close()

    def calc_rotation_time(self,point):
        lat,pitch = calc_rotation_nb(point,self.shoot_speed,self.translation_vec)
        theta_steps = ((lat * 100.0) / np.pi)*BOT_RATIO
        phi_steps = ((pitch * 100.0) / np.pi)*TOP_RATIO
        lat_time = calc_time_rotation(theta_steps,ACCELARAION,MAX_SPEED)
        pitch_time = calc_time_rotation(phi_steps,ACCELARAION,MAX_SPEED)
        return max(lat_time,pitch_time)

    def calc_fly_time(self,point):
        lat,pitch = calc_rotation_nb(point,self.shoot_speed,self.translation_vec)
        x,y,z = point + self.translation_vec
        return np.hypot(x,z)/(self.shoot_speed*np.cos(pitch))

    def calc_aim_time(self,point):
        # return SHOOT_DELAY+self.calc_rotation_time(point)+self.fly_time(point)
        return 0.5




def point_capture(event, x, y, flags, param):
    state = param
    if event == cv2.EVENT_LBUTTONDOWN:
        print(f"Coordinate of Image: ({x}, {y})")
        state["point"] = (x, y)
        cv2.circle(state["image"], (x, y), radius=2,
                   color=(180, 180, 255), thickness=-1)
        cv2.putText(state["image"], f'({x}, {y})', (x+8, y-8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 255), 2)
        cv2.imshow('image', state["image"])


def pick_point_with_mouse(img):
    state = {
        "image": img.copy(),
        "point": None,
    }
    cv2.imshow("image", state["image"])
    cv2.setMouseCallback('image', point_capture, param=state)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
    print(state["point"])
    return state["point"]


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


def pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T):
    _, l_frame, _, r_frame = capture.read_stereo_frames(cam_l, cam_r)
    pt1 = np.float64(pick_point_with_mouse(l_frame))
    pt2 = np.float64(pick_point_with_mouse(r_frame))
    if pt1 is None or pt2 is None:
        return True
    point3d = triangulate.triangulate_single(
        mtx1, mtx2, dist1, dist2, pt1, pt2, R, T)
    return point3d


def get_trans(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T):
    black = pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T)
    red = pick_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T)
    return [black[0] - red[0], black[1] - red[1], black[2] - red[2]]


def main(): 
    cam = StereoCamera(left_idx=0, right_idx=2, width=640, height=480, fps=90)
    mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()
    triangulator = triangulate.StereoTriangulator(mtx1, mtx2, dist1, dist2, r, t)
    weapon = WeaponController(port=r"/dev/ttyACM1", dry_run=False)
    try:
        while True:
            frames = cam.read_frames()
            left_back, right_back, _ = frames
            
            p_left = triangulator.rectify_points(pick_point_with_mouse(left_back), is_left=True)
            p_right = triangulator.rectify_points(pick_point_with_mouse(right_back), is_left=False)
            points = triangulator.triangulate_matched_points(np.asarray(p_left), np.asarray(p_right))
            p = np.asarray(points[0])
            weapon.aim_at_point(points[0])
            input()
            weapon.reset_position()
        # input()
        # weapon.reset_position()

    except:
        weapon.reset_position()
        



if __name__ == "__main__":
    main()
