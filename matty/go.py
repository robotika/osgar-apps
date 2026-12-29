"""One measured Matty drive with camera pose recording."""

from osgar.bus import BusShutdownException
from osgar.go import Go


class MattyGo(Go):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        self.front = self.rear = None
        self.pose_ready = False

    def on_pose2d(self, data):
        if self.pose_ready:
            super().on_pose2d(data)

    def on_bumpers_front(self, data):
        self.front = data

    def on_bumpers_rear(self, data):
        self.rear = data

    def on_data_time_us(self, data):
        self.pose_ready = True

    def run(self):
        try:
            while True:
                channel = self.update()
                if self.emergency_stop or self.front or self.rear:
                    return
                if (self.pose_ready and channel == 'pose2d'
                        and None not in (self.emergency_stop, self.front, self.rear)):
                    break

            start = self.time
            speed = self.speed if self.dist >= 0 else -self.speed
            if self.dist and self.timeout.total_seconds() > 0:
                self.send_speed_cmd(speed, steering_angle=self.desired_steering_angle)
                while self.traveled_dist < abs(self.dist) and self.time - start < self.timeout:
                    self.update()
                    if self.emergency_stop or self.front or self.rear:
                        return
        except BusShutdownException:
            return
        finally:
            self.send_speed_cmd(0, steering_angle=0)
