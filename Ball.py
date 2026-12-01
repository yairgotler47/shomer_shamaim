import numpy as np
class Ball:
    def __init__(self,center):
        # location
        self.center_points=[center]
        self.future_points=[]

        # kalman
        self.state=np.zeros(6, dtype=np.float64)
        self.pred_mtx=np.diag([4.0, 4.0, 4.0, 10000.0, 10000.0, 10000.0])
        self.in_flight=False
        self.flight_frames=0

    def update_state(self,state):
        self.state=state

    def update_pred_mtx(self,mtx):
        self.pred_mtx=mtx