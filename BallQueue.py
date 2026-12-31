from Ball import Ball


class BallQueue:

    def __init__(self,speed_thresh,min_flight_frames,area,priority_area, max_missed_frames=5):
        self.balls = []
        self.down_balls = []
        self.missed_frames = {}
        self.max_missed_frames = max_missed_frames
        self.throw_speed_threshold = speed_thresh
        self.min_flight_frames = min_flight_frames
        self.area = area
        self.priority_area = priority_area

    def is_empty(self):
        return len(self.balls) == 0
    
    def add_ball(self, ball):
        score = self.score(ball)
        self.missed_frames[ball] = 0
        for i in range(len(self.balls)):
            if score < self.balls[i][1]:
                self.balls.insert(i, (ball, score))
                return
        self.balls.append((ball, score))
    

    def update_queue(self, center_points, time):
        center_points = center_points or []
        updated_balls = []
        priority_area_balls = []
        used_balls = set()
        for center_point in center_points:
            ball_tuple = self.match_ball(center_point, used_balls, time)
            if not ball_tuple:
                ball = Ball(center_point, time)
                self.missed_frames[ball] = 0
                used_balls.add(ball)
                if ball.in_area(self.priority_area):
                    priority_area_balls.append((ball, self.score(ball)))
                else:
                    updated_balls.append((ball, self.score(ball)))
                continue

            matching_ball, _ = ball_tuple
            used_balls.add(matching_ball)
            self.missed_frames[matching_ball] = 0
            matching_ball.predict(time)
            matching_ball.update(
                center_point, time, self.throw_speed_threshold, self.min_flight_frames
            )
            if matching_ball in self.down_balls:
                continue
            if matching_ball.hit_index != -1 and matching_ball.in_hit_area(self.priority_area):
                priority_area_balls.append((matching_ball, self.score(matching_ball)))
            else:
                updated_balls.append((matching_ball, self.score(matching_ball)))

        for ball, _ in self.balls+self.down_balls:
            if ball in used_balls:
                continue
            self.missed_frames[ball] = self.missed_frames.get(ball, 0) + 1
            if self.missed_frames[ball] <= self.max_missed_frames:
                ball.predict(time)
                if (ball,_) in self.down_balls:
                    continue
                if ball.in_area(self.priority_area):
                    priority_area_balls.append((ball, self.score(ball)))
                else:
                    updated_balls.append((ball, self.score(ball)))
            else:
                print(f"REMOVED BALL {ball.id}: LOST TRACK")
                self.missed_frames.pop(ball, None)
                if (ball,_) in self.down_balls:
                    self.down_balls.remove((ball,_))

        filtered_balls = []
        filtered_down_balls = []
        for ball, p in updated_balls:
            if not ball.in_area(self.area):
                print(f"REMOVED BALL {ball.id}: OUT OF RANGE")
                self.missed_frames.pop(ball, None)
            else:
                filtered_balls.append((ball, p))

        for ball,p in self.down_balls:
            if not ball.in_area(self.area):
                print(f"REMOVED BALL {ball.id}: OUT OF RANGE")
                self.missed_frames.pop(ball, None)
            else:
                filtered_down_balls.append((ball, p))

        sorted_balls = sorted(filtered_balls, key=lambda x: x[1])
        sorted_priority_balls = sorted(priority_area_balls, key=lambda x: x[1])

        self.balls = sorted_priority_balls + sorted_balls
        self.down_balls = filtered_down_balls

    def match_ball(self, center, used_balls=None, time=None):
        if self.is_empty():
            return None

        used_balls = used_balls or set()
        min_score = float("inf")
        min_index = -1
        for i, (ball, _) in enumerate(self.balls+self.down_balls):
            if ball in used_balls:
                continue
            score = ball.match_ball_score(center, time)
            if score < min_score:
                min_score = score
                min_index = i

        if min_index != -1 and min_score < 45:
            if min_index < len(self.balls):
                return self.balls[min_index]
            return self.down_balls[min_index - len(self.balls)]
        return None

    def score(self,ball):
        return ball.hit_index
    
    def pop(self):
        if self.balls:
            self.missed_frames.pop(self.balls[0][0], None)
            self.balls = self.balls[1:]

    def remove(self, element):
        if element in self.balls:
            self.balls.remove(element)
            self.missed_frames.pop(element[0], None)
            return True
        return False

    def find_ball(self,ball):
        element = None
        for match_ball,priority in self.balls:
            if match_ball == ball:
                element = (match_ball,priority)
        return element

    def down_ball(self,ball):
        element = self.find_ball(ball)
        if not element:
            return
        res = self.remove(element)
        if res:
            self.down_balls.append(element)


