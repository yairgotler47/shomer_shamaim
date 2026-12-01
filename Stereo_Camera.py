class Stereo_Camera:
    def __init__(self,left_cam,right_cam,r,t):
        self.left_cam=left_cam
        self.right_cam=right_cam
        self.rotation=r
        self.translation=t