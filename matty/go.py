"""One measured Matty drive with camera pose recording."""

from datetime import timedelta

from osgar.bus import BusShutdownException
from osgar.go import Go


class MattyGo(Go):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        self.front = self.rear = None
        self.initial_pause = timedelta(seconds=config.get('initial_pause', 0))
        self.ready_at = None
        self.stop_on_map = config.get('stop_on_map', False) and self.speed * self.dist > 0
        self.front_blocked = None

    def on_front_blocked(self, data):
        self.front_blocked = data

    def should_stop(self):
        return self.emergency_stop or self.front or self.rear or (self.stop_on_map and self.front_blocked)

    def on_pose2d(self, data):
        if (self.ready_at is not None and self.time >= self.ready_at
                and (not self.stop_on_map or self.front_blocked is not None)
                and None not in (self.emergency_stop, self.front, self.rear)):
            super().on_pose2d(data)

    def on_bumpers_front(self, data):
        self.front = data

    def on_bumpers_rear(self, data):
        self.rear = data

    def on_data_time_us(self, data):
        if self.ready_at is None:
            self.ready_at = self.time + self.initial_pause

    def run(self):
        try:
            while True:
                self.update()
                if self.should_stop():
                    return
                if self.start_pose is not None:
                    break

            start = self.time
            speed = self.speed if self.dist >= 0 else -self.speed
            if self.dist and self.timeout.total_seconds() > 0:
                self.send_speed_cmd(speed, steering_angle=self.desired_steering_angle)
                while self.traveled_dist < abs(self.dist) and self.time - start < self.timeout:
                    self.update()
                    if self.should_stop():
                        return
        except BusShutdownException:
            return
        finally:
            self.send_speed_cmd(0, steering_angle=0)
