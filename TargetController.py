<<<<<<< HEAD
from detector import draw_detections
=======
import matplotlib.pyplot as plt
from Ball import Ball
>>>>>>> 7f170f566557f9125cd924bd15394905f4b2170d
class TargetController:
    def __init__(self,ball_queue,weapon,max_aim_frames):
        self.ball_queue = ball_queue
        self.weapon = weapon
        self.target: Ball = None
        self.aimed_frames = 0
        self.max_aim_frames = max_aim_frames
        self.circles_for_frame = []

    def refresh(self,center_points,time):
        self.ball_queue.update_queue(center_points, time)
        if len(self.ball_queue.balls) != 0:
            print("NUM BALLS: ",len(self.ball_queue.balls))
        self.acquire_target()
        self.save_targets()
        if self.target is not None and not self.target.has_aimed:
            print(f"ON TARGET {self.target.id}")
            self.aim_target()
            self.aimed_frames += 1
            return

        return

    def acquire_target(self):
        target_element = self.ball_queue.find_ball(self.target)
        if self.target and target_element:
            if self.aimed_frames == self.max_aim_frames:
                self.ball_queue.down_ball(target_element)
                self.target = None
                self.aimed_frames = 0
            else:
                return

        if self.ball_queue.is_empty() or self.ball_queue.balls[0][0].hit_index == -1:
            self.target = None
            self.aimed_frames = 0
            return

        self.target = self.ball_queue.balls[0][0]
        print(f"here: {self.target.hit_index}")
        return

    def aim_target(self):
        self.weapon.aim_at_point(
                        self.target.future_points[self.target.hit_index], to_shoot=0)
<<<<<<< HEAD
        print("confused")

    def draw_targets(self,records):
        left_record , right_record = records
        for ball, _ in self.ball_queue.balls:
            if ball == self.target:
                continue
            left_record = draw_detections(left_record,[ball.left_detection])
            right_record = draw_detections(right_record,[ball.right_detection])
=======
        self.target.has_aimed = True

    def save_targets(self):
        # generate circles
        circles = []
        for ball,_ in self.ball_queue.balls:
            if ball == self.target:
                continue
            circles.append(((ball.state[0],ball.state[1]),'g',ball.id))
        for ball in self.ball_queue.down_balls:
            circles.append(((ball.state[0],ball.state[1]),'b',ball.id))
        if self.target:
            circles.append(((self.target.state[0],self.target.state[1]),'r',self.target.id))
        if circles:
            self.circles_for_frame.append(circles)
        return

    def draw_targets(self):
        for i in range(len(self.circles_for_frame)):
            for circle,color,id in self.circles_for_frame[i]:
                plt.plot(circle[0],circle[1],10,marker = 'o',color = color)
                plt.text(circle[0],circle[1],f"{id}")
            plt.savefig(f"target_view/targets_frame_{i}.png")
            plt.cla()
        return

        

>>>>>>> 7f170f566557f9125cd924bd15394905f4b2170d
