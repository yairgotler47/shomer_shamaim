from Ball import Ball


class BallQueue:

    def __init__(self,speed_thresh,min_flight_frames,area,priority_area):
        self.balls = []
        self.throw_speed_threshold = speed_thresh
        self.min_flight_frames = min_flight_frames
        self.area = area
        self.priority_area = priority_area

    def is_empty(self):
        if self.balls == []:
            return True
        return False
    
    def add_ball(self,ball):
        score = self.score(ball)
        for i in range(len(self.balls)):
            if score > self.balls[i].hit_index:
                self.balls.insert(i,(ball,score))
                return
        self.balls.append((ball,score))
    

    def update_queue(self,center_points,time):

        updated_balls = []
        priority_area_balls = []
        if not center_points:
            return

        for center_point in center_points:
            ball_tuple = self.match_ball(center_point)
            if not ball_tuple:
                ball = Ball(center_point,time)
                if ball.in_area(self.priority_area):
                    priority_area_balls.append((ball,self.score(ball)))
                else:
                    updated_balls.append((ball,self.score(ball)))
                continue

            matching_ball, _ = ball_tuple
            matching_ball.predict(time)
            matching_ball.update(center_point, time,
                self.throw_speed_threshold, self.min_flight_frames)
            if matching_ball.in_area(self.priority_area):
                priority_area_balls.append((matching_ball,self.score(matching_ball)))
            else:
                updated_balls.append((matching_ball,self.score(matching_ball)))

        for ball, p in updated_balls:
            if not ball.in_area(self.area):
                print(f"REMOVED BALL {ball.id}: OUT OF RANGE")
                updated_balls.remove((ball,p))


        sorted_balls = sorted(updated_balls, key=lambda x: x[1])
        sorted_priority_balls = sorted(priority_area_balls, key=lambda x: x[1])


        self.balls = sorted_priority_balls + sorted_balls

    def match_ball(self,center):
        if self.is_empty():
            return None
        
        min_score = self.balls[0][0].match_ball_score(center)
        min_index = 0
        for i in range(len(self.balls)):
            score = self.balls[i][0].match_ball_score(center)
            if score < min_score:
                min_score = score
                min_index = i
        if min_score < 20 :
            return self.balls[min_index]
        return None

    def score(self,ball):
        return ball.hit_index
    
    def pop(self):
        self.balls=self.balls[1:]

    def find_ball(self,ball):
        element = None
        for match_ball,priority in self.balls:
            if match_ball == ball:
                element = (match_ball,priority)
        return element


