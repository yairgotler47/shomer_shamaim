import matplotlib.pyplot as plt
import os
from Ball import Ball
class TargetController:
    def __init__(self,ball_queue,weapon):
        self.ball_queue = ball_queue
        self.weapon = weapon
        self.target: Ball = None
        self.aim_time = 0
        self.time = None
        self.circles_for_frame = []

    def refresh(self,center_points,time):
        self.ball_queue.update_queue(center_points, time)
        # if len(self.ball_queue.balls) != 0:
        #     print("NUM BALLS: ",len(self.ball_queue.balls))
        try:
            if not self.time:
                raise Exception("TIME")
            # print(f"TARGET CONTROLLER TIME: {self.time}")
            self.acquire_target()
            self.save_targets()
            if not self.target:
                raise Exception("TARGET")
            if not self.target.has_aimed:
                print(f"ON TARGET {self.target.id}")
                self.aim_target()
            self.aim_time += time - self.time
        except Exception as e:
            if str(e) != "TIME" and str(e) != "TARGET":
                print(str(e))
        finally:
            self.time = time
        return

    def acquire_target(self):
        if self.target:
            aim_time = self.weapon.calc_aim_time(self.target.future_points[self.target.hit_index])
            if self.aim_time >= aim_time:
                self.ball_queue.down_ball(self.target)
                print(f"DOWNED BALL {self.target.id}!")
                self.target = None
                self.aim_time = 0
            else:
                return
        if self.ball_queue.is_empty() or self.ball_queue.balls[0][0].hit_index == -1:
            self.target = None
            self.aimed_time = 0
            return

        self.target = self.ball_queue.balls[0][0]
        return

    def aim_target(self):
        self.weapon.aim_at_point(
                        self.target.future_points[self.target.hit_index], to_shoot=0)
        self.target.has_aimed = True
        print("SHOT BALL!")

    def save_targets(self):
        # generate circles
        circles = []
        for ball,_ in self.ball_queue.balls:
            if ball == self.target:
                continue
            circles.append(((ball.state[0],ball.state[1],ball.state[2]),'g',ball.id))
        for ball,_ in self.ball_queue.down_balls:
            circles.append(((ball.state[0],ball.state[1],ball.state[2]),'b',ball.id))
        if self.target:
            circles.append(((self.target.state[0],self.target.state[1],self.target.state[2]),'r',self.target.id))
        if circles:
            self.circles_for_frame.append(circles)
        return

    def draw_targets(self):
        folder = "target_view"
        os.makedirs(folder, exist_ok=True)
        for filename in os.listdir(folder):
            if filename.endswith(".png"):
                os.remove(os.path.join(folder, filename))
                print(f"deleted: {filename}")
        fig = plt.figure(figsize=(8,8))
        ax = fig.add_subplot(111,projection='3d')
        
        for i in range(len(self.circles_for_frame)):
            for (x,y,z),color,id in self.circles_for_frame[i]:
                ax.scatter(x,y,z,s=100,marker='o',color = color)
                ax.text(x+5,y+5,z+5,f"{id}")

            ax.view_init(elev=5, azim=0, vertical_axis="y")
            ax.set_xlabel("X")
            ax.set_ylabel("Y")
            ax.set_zlabel("Z")
            ax.set_xlim(self.ball_queue.area[0][0],self.ball_queue.area[0][1])
            ax.set_ylim(self.ball_queue.area[1][0],self.ball_queue.area[1][1])
            ax.set_zlim(self.ball_queue.area[2][0],self.ball_queue.area[2][1])

            plt.savefig(f"target_view/targets_frame_{i}.png")
            ax.cla()
        plt.close(fig)
        return

        

