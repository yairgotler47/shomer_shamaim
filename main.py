from copy import deepcopy
import time
import cv2
import numpy as np
import calibrate
import capture
import trajectory
import triangulate
import image_process
import os
import aim_weapon
import Ball
import Camera
import Stereo_Camera

CAL_IMAGE_NUM = 15
THROW_SPEED_THRESHOLD = 170.0  # cm/s
MIN_FLIGHT_FRAMES = 6
T_M=0.5
SHOOT_SPEED=1000

def save_as_images(images, folder="saved_frames", img_name = ""):
    for filename in os.listdir(folder):
        if filename.endswith('.png'):
            os.remove(os.path.join(folder, filename))
            print(f"deleted: {filename}")
    valid_images = [img for img in images if img is not None]
    if not valid_images:
        print("No images in the folder")
        return

    os.makedirs(folder, exist_ok=True)
    for idx, img in enumerate(valid_images):
        filepath = os.path.join(folder, f"frame_{img_name}_{idx:03d}.png")
        cv2.imwrite(filepath, img)
    print(f"Saved {len(valid_images)} images to {folder}")


def process_stereo_video(stereo_camera):
    H, Q, R, P = trajectory.init_filter_matrices()

    left_ret, left_back, right_ret, right_back = capture.read_stereo_frames(stereo_camera)
    if not (left_ret and right_ret):
        print("Failed to read initial stereo frames.")
        return

    cv2.imshow("left background", left_back)
    cv2.imshow("right background", right_back)
    cv2.waitKey(0)
    cv2.destroyWindow("left background")
    cv2.destroyWindow("right background")

    count = 0
    prev_point = None
    prev_time = None
    last_step_time = None
    left_images = []
    right_images = []

    while True:
        count+=1
        if count==600:
            break

        left_ret, left_frame, right_ret, right_frame = capture.read_stereo_frames(stereo_camera)
        now = time.perf_counter()

        if not (left_ret and right_ret):
            break

        left_circle, left_img= image_process.find_object_center(left_frame, "left_image", True)
        right_circle, right_img= image_process.find_object_center(right_frame, "right_image", True)


        if left_circle and right_circle and np.abs(left_circle.radius-right_circle.radius)<=15:
            continue
        
        center_point = triangulate.triangulate_single(
            stereo_camera.left_camera.mtx, stereo_camera.right_camera.mtx, stereo_camera.left_camera.dist, stereo_camera.right_camera.dist, left_circle.center, right_circle.center, stereo_camera.rotation,stereo_camera.translation)
        ball=Ball(center_point)
        left_images.append(left_img)
        right_images.append(right_img)

        if ball.in_flight:
            dt = max(now - last_step_time, 1e-4)
            last_step_time = now
            F, B_u = trajectory.build_motion_matrices(dt)
            state, P = trajectory.predict(state, P, B_u, F, Q)

            if not prev_point:
                prev_point = center_point
                prev_time = now
                continue

            dt_meas = max(now - prev_time, 1e-4)
            raw_vel = (center_point - prev_point) / dt_meas
            raw_speed = np.linalg.norm(raw_vel)
            prev_point = center_point
            prev_time = now

            state, P = trajectory.update(state, P, H, R, center_point)
            ball.update_state(state)
            ball.update_pred_mtx(P)
            ball.flight_frames += 1


        else:
            if raw_speed < THROW_SPEED_THRESHOLD:
                continue
            print("IN FLIGHT!!")
            ball.update_state(np.array([
                center_point[0], center_point[1], center_point[2],
                raw_vel[0], raw_vel[1], raw_vel[2]], dtype=np.float64))      
            last_step_time = now
            ball.in_flight=True
            ball.flight_frames += 1
            continue

        if ball.flight_frames >= MIN_FLIGHT_FRAMES and not ball.future_points:
            ball.future_points = trajectory.predict_trajectory(
                ball.state, P, Q)
            hit_index=trajectory.choose_hit_index(ball.future_points,T_M,SHOOT_SPEED,dt)
            if hit_index!=-1:
                aim_weapon.send_point_command(aim_weapon.TRANSLATION_VEC, ball.future_points[hit_index], 0)
                    

    
    cv2.destroyAllWindows()
    aim_weapon.send_tick_command(0,0,0,0,0)
    trajectory.show_3d_graph(ball.center_points, ball.future_points)

    return ball.center_points, left_images,right_images,ball.future_points[4]


left_cap = cv2.VideoCapture(1)
right_cap = cv2.VideoCapture(2)
# capture_and_calibrate_stereo(left_cap, right_cap)
mtx1, mtx2, dist1, dist2, r, t = calibrate.get_params()
left_cam=Camera(left_cap,mtx1,dist1)
right_cam=Camera(right_cap,mtx2,dist2)
stereo_cam=Stereo_Camera(left_cam,right_cam,r,t)
while True:
    #aim_weapon.send_tick_command(0,0,0,1,20)
    center_points, left_images, right_images , aim_point= process_stereo_video(stereo_cam)

    aim_weapon.send_tick_command(0,0,0,0,0)
    save_as_images(left_images, "images_captured_left", "left")
    save_as_images(right_images, "images_captured_right", "right")

left_cap.release()
right_cap.release()