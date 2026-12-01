import numpy as np
import trajectory


class Ball:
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
        raw_vel = (pos - self.last_pos) / dt
        raw_speed = float(np.linalg.norm(raw_vel))

        self.last_pos = pos
        self.last_time = now
        self.center_points.append(pos)

        if not self.in_flight:
            self.state[:3] = pos
            if raw_speed >= throw_speed_threshold:
                print(f"IN FLIGHT!")
                self.state = np.concatenate([pos, raw_vel])
                self.in_flight = True
                self.flight_frames = 1
            return False

        self.state, self.P = trajectory.update(
            self.state, self.P, self.H, self.R, pos)
        self.flight_frames += 1

        if self.flight_frames >= min_flight_frames and not self.future_points:
            self.future_points = trajectory.predict_trajectory(
                self.state, self.P, self.Q)
            return True
        return False
