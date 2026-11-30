import cv2
import numpy as np
import serial
import time
import math

import capture
import triangulate
import calibrate
import aim_weapon
import image_process
SHOOT = 0

def leaser_accuracy_test(cam_l,cam_r):

    mtx1, mtx2, dist1, dist2, R, T = calibrate.get_params()
    shoot_right = False
    translation_vec = aim_weapon.TRANSLATION_VEC
    again = True
    while (again == True):
        aim_weapon.send_tick_command(0, 0, 0, 0, 0)
        to_shoot = input("enter one to make gun shoot: ")
        if to_shoot == "1":
            shoot_right = not shoot_right
            to_shoot = 1
        else:
            to_shoot = 0
        aim_weapon.aim_at_clicked_point(cam_l, cam_r, mtx1, mtx2, dist1, dist2, R, T, translation_vec, to_shoot)

        chang = input("change: ")
        if (chang):
            a = float(input("1: "))
            b = float(input("2: "))
            c = float(input("3: "))
            translation_vec = [a, b, c]

        run_ag = input("Go again?: ")
        if run_ag == "no":
           again = False
    turn_of_gun = 1 if again == True else 0
    aim_weapon.send_tick_command(0, 0, 0, 0, turn_of_gun)

def spead_test():


    angles_1 = [(180,0),(0,-30), (-100,-10),(50,-15*1.8), (-170,10), (130,0), (1,0), (0,20*1.8)]
    angles_2 = [(180, 0), (0,0), (180, 0), (0,0), (180, 0), (0,0), (180, 0), (0,0), (180, 0), (0,0)] #ADD
    seq_num = int(input("Input angles (1,2 or set sequences, anything else a new sequence): "))
    if seq_num == 1:
        angles = angles_1
    elif seq_num == 2:
        angles = angles_2
    else:
        angles = []
        while True:
            phi = float(input("enter phi: ")) * np.pi / 180
            theta = float(input("enter theta: ")) * np.pi / 180
            angles.append((theta, phi))

            again = input("Add another point? (y/n): ").strip().lower()
            if again not in ("y", "yes"):
                break

    for ang in angles:
        aim_weapon.send_angles((ang[0] * np.pi / 180, ang[1] * np.pi / 180))
        time.sleep(0.1)
    time.sleep(5)
    aim_weapon.send_tick_command(0, 0, 0, 0, 0)
    return

def spead_test_ticks():
    input("hi: ")
    ticks = [100, 0 ,100,0]
    for tick in ticks:
        aim_weapon.send_tick_command(0,tick,0,0,0)
        time.sleep(0.2)
    aim_weapon.send_tick_command(0, 0, 0, 0, 0)


def triangulation_test(left_cap,right_cap):
    mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()

    left_ret, left_back, right_ret, right_back = capture.read_stereo_frames(
        left_cap, right_cap
    )
    if not (left_ret and right_ret):
        print("Failed to read initial stereo frames.")
        return

    cv2.imshow("left background", left_back)
    cv2.imshow("right background", right_back)
    cv2.waitKey(0)
    cv2.destroyWindow("left background")
    cv2.destroyWindow("right background")
    count = 0
    center_points = []
    while True:
        left_ret, left_frame, right_ret, right_frame = capture.read_stereo_frames(
            left_cap, right_cap
        )
        if not (left_ret and right_ret):
            break

        left_x, left_y, left_img, left_rad = image_process.find_object_center(left_frame, "left_image", True)
        right_x, right_y, right_img, right_rad = image_process.find_object_center(right_frame, "right_image", True)
        left_point = (left_x, left_y)
        right_point = (right_x, right_y)
        
        if left_x and left_y and right_x and right_y and np.abs(left_rad-right_rad)<=15:
            center_point = triangulate.triangulate_single(
                mtx1, mtx2, dist1, dist2, left_point, right_point, r, t
            )
            center_points.append(center_point)
        
        count+=1
        if count==600:
            break
    return center_points

def main():
    cam_r = cv2.VideoCapture(2)
    cam_l = cv2.VideoCapture(1)

    print("Lets start testing!")
    while True:
        test_name = input("What test would you like to do? (s for speed, a for accuracy, t for triangulation): ")
        if test_name == "t":
            points = triangulation_test(cam_l,cam_r)
        elif test_name == "s":
            spead_test()
        elif test_name == "a":
            leaser_accuracy_test(cam_l,cam_r)
        else:
            print("Test name not valid")
    # leaser_accuracy_test(cam_l,cam_r)
    
    cam_r.release()
    cam_l.release()
        
        

if __name__ == "__main__":
    main()
