from abc import ABC, abstractmethod

class FrameProvider(ABC):
    @abstractmethod
    def has_more_frames(self):
        """states if there are more frames"""

    @abstractmethod
    def read_frames(self):
        """returns the next frames"""

    @abstractmethod
    def release(self):
        """releases the camera"""
    
