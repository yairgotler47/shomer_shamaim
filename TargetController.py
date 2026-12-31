from detector import draw_detections
class TargetController:
    def __init__(self,ball_queue,weapon,max_aim_frames):
        self.ball_queue = ball_queue
        self.weapon = weapon
        self.target = None
        self.aimed_frames = 0
        self.max_aim_frames = max_aim_frames

    def refresh(self,center_points,time):
        self.ball_queue.update_queue(center_points, time)
        if len(self.ball_queue.balls) != 0:
            print("NUM BALLS: ",len(self.ball_queue.balls))
        self.acquire_target()

        if self.target is not None:
            print(f"ON TARGET {self.target.id}")
            self.aim_target()
            self.aimed_frames += 1
            return

        self.weapon.reset_position()
        return

    def acquire_target(self):
        target_element = self.ball_queue.find_ball(self.target)
        if self.target and target_element:
            if self.aimed_frames == self.max_aim_frames:
                self.ball_queue.remove(target_element)
                self.target = None
                self.aimed_frames = 0
            else:
                return

        if self.ball_queue.is_empty() or self.ball_queue.balls[0][0].hit_index == -1:
            self.target = None
            self.aimed_frames = 0
            return

        self.target = self.ball_queue.balls[0][0]
        return

    def aim_target(self):
        self.weapon.aim_at_point(
                        self.target.future_points[self.target.hit_index], to_shoot=0)
        print("confused")

    def draw_targets(self,records):
        left_record , right_record = records
        for ball, _ in self.ball_queue.balls:
            if ball == self.target:
                continue
            left_record = draw_detections(left_record,[ball.left_detection])
            right_record = draw_detections(right_record,[ball.right_detection])