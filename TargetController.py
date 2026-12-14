class TargetController:
    def __init__(self,ball_queue,weapon,max_aim_frames):
        self.ball_queue = ball_queue
        self.weapon = weapon
        self.target = None
        self.aimed_frames = 0
        self.max_aim_frames = max_aim_frames

    def refresh(self,center_points,time):
        self.ball_queue.update_queue(center_points, time)
        self.acquire_target()

        if self.target() is not None:
            self.aim_target()
            self.aimed_frames += 1
            return

        self.weapon.reset_position()
        return

    def acquire_target(self):
        if self.target:
            if self.aimed_frames == self.max_aim_frames:
                self.ball_queue.pop()
                self.target = None
            else:
                return

        if self.ball_queue.is_empty() or self.ball_queue.balls[0].hit_index == -1:
            self.target = None
            return

        self.target = self.ball_queue.balls[0]
        return

    def aim_target(self):
        self.weapon.aim_at_point(
                        self.target.future_points[self.target.hit_index], to_shoot=0)

        