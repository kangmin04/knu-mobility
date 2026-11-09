"""Provided command validation and arming. No ROS or hardware imports."""
import math


class CommandGate:
    """Fresh-frame gate with optional lane-loss pause and automatic recovery."""
    def __init__(self, timeout=0.4, max_power=100.0, max_angle=25.0, required=3,
                 lane_grace=0.2, auto_resume_on_lane_return=False):
        if not (0 < timeout <= 2 and 0 <= max_power <= 100 and 0 < max_angle <= 30
                and isinstance(required, int) and required >= 1
                and 0 <= lane_grace < timeout
                and isinstance(auto_resume_on_lane_return, bool)):
            raise ValueError('Invalid command limits')
        self.timeout, self.max_power, self.max_angle = timeout, max_power, max_angle
        self.required = required
        self.lane_grace = lane_grace
        self.auto_resume_on_lane_return = auto_resume_on_lane_return
        self.armed = False
        self.streak = 0
        self.last_receive = None
        self.last_stamp = None
        self.last_valid_receive = None
        self.last_valid_stamp = None
        self.command = (0.0, 0.0)
        self.stop_reason = 'manual'

    def disarm(self, reason='manual'):
        self.armed = False
        self.streak = 0
        self.command = (0.0, 0.0)
        self.last_valid_receive = None
        self.last_valid_stamp = None
        self.stop_reason = reason

    def fresh(self, monotonic_now, ros_now):
        return (self.last_receive is not None and self.last_stamp is not None and
                0 <= monotonic_now-self.last_receive <= self.timeout and
                ros_now-self.last_stamp <= self.timeout)

    def receive(self, stamp, ros_now, monotonic_now, valid, power, angle):
        if not all(math.isfinite(v) for v in (stamp, ros_now, monotonic_now, power, angle)):
            self.disarm('non-finite command')
            return False
        if ros_now-stamp > self.timeout:
            self.disarm('stale frame')
            return False
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.disarm('duplicate frame')
            return False
        if not 0 <= power <= self.max_power or abs(angle) > self.max_angle:
            self.disarm('command outside limits')
            return False
        if not valid:
            if self.auto_resume_on_lane_return and self.armed:
                if not self.fresh(monotonic_now, ros_now):
                    self.disarm('command timeout')
                    return False
                # Ignore a brief missed detection without extending its grace
                # period. Longer loss pauses motion but keeps the run request.
                within_grace = (self.last_valid_receive is not None and
                                monotonic_now-self.last_valid_receive <= self.lane_grace and
                                ros_now-self.last_valid_stamp <= self.lane_grace)
                self.last_receive, self.last_stamp = monotonic_now, stamp
                self.streak = 0
                if within_grace:
                    return True
                self.command = (0.0, 0.0)
                self.stop_reason = 'lane lost'
                return False
            # A brief missing boundary is common during motion. Hold the last
            # verified command, but never extend its original acquisition time.
            if (self.armed and self.fresh(monotonic_now, ros_now)
                    and monotonic_now-self.last_receive <= self.lane_grace
                    and ros_now-self.last_stamp <= self.lane_grace):
                return True
            self.disarm('lane lost')
            return False
        if not self.fresh(monotonic_now, ros_now):
            self.disarm('command timeout')
        self.last_receive, self.last_stamp = monotonic_now, stamp
        self.last_valid_receive, self.last_valid_stamp = monotonic_now, stamp
        self.streak += 1
        self.command = (power, angle)
        return True

    def arm(self, monotonic_now, ros_now):
        self.armed = self.streak >= self.required and self.fresh(monotonic_now, ros_now)
        return self.armed

    def output(self, monotonic_now, ros_now):
        if not self.fresh(monotonic_now, ros_now):
            self.disarm('command timeout')
        return self.command if self.armed else (0.0, 0.0)
