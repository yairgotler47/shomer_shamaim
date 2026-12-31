import numpy as np
import trajectory

from aim_weapon import SHOOT_SPEED,T_M

class Ball:
    counter = 0

    def __init__(self, center, timestamp):
        pos = np.asarray(center, dtype=np.float64)
        self.center_points = [pos]
        self.future_points = []
    
        self.last_pos = pos
        self.last_time = timestamp

        # State vector [x, y, z, vx, vy, vz]
        self.state = np.array(
            [pos[0], pos[1], pos[2], 0.0, 0.0, 0.0], dtype=np.float64)
        self.H, self.Q, self.R, self.P = trajectory.init_filter_matrices()

        self.in_flight = False
        self.flight_frames = 0
        self.has_aimed = False
        self.ready = False
        self.hit_index = -1

        Ball.counter += 1
        self.id = Ball.counter

    def predict(self, now):
        if not self.in_flight:
            return
        dt = max(now - self.last_time, 1e-4)
        self.last_time = now
        F, B_u = trajectory.build_motion_matrices(dt)
        self.state, self.P = trajectory.predict(
            self.state, self.P, B_u, F, self.Q)

    def update(self, center, now, throw_speed_threshold, min_flight_frames):
        pos = np.asarray(center, dtype=np.float64)
        dt = max(now - self.last_time, 1e-4)

        self.center_points.append(pos)

        if not self.in_flight:
            raw_vel = (pos - self.last_pos) / dt
            raw_speed = float(np.linalg.norm(raw_vel))
            self.last_pos = pos
            self.last_time = now
            self.state[:3] = pos

            if raw_speed >= throw_speed_threshold:
                print(f"BALL {self.id} IN FLIGHT!")
                self.state = np.concatenate([pos, raw_vel])
                self.in_flight = True
                self.flight_frames = 1
            return

        self.last_pos = pos
        self.last_time = now
        self.state, self.P = trajectory.update(
            self.state, self.P, self.H, self.R, pos
        )
        self.flight_frames += 1

        if self.flight_frames >= min_flight_frames and not self.future_points:
            self.future_points = trajectory.predict_trajectory(
                self.state, self.P, self.Q
            )
            self.ready = True
            self.hit_index = trajectory.choose_hit_index(
                self.future_points, T_M, SHOOT_SPEED, 0.033
            )
        
        

    def match_ball_score(self, center, now=None):
        pos = np.asarray(center, dtype=np.float64)
        if not self.in_flight or now is None:
            return float(np.linalg.norm(pos - self.state[:3]))

        dt = max(now - self.last_time, 1e-4)
        F, B_u = trajectory.build_motion_matrices(dt)
        pred_pos = (F @ self.state + B_u)[:3]
        return float(np.linalg.norm(pos - pred_pos))

    def in_area(self, area):
        return point_in_area(self.state[:3],area)

    def in_hit_area(self,area):
        point = self.future_points[self.hit_index]
        return point_in_area(point,area)

def point_in_area(point,area):
    for i in range(3):
        if point[i] < area[i][0] or point[i] > area[i][1]:
            return False
    return True
