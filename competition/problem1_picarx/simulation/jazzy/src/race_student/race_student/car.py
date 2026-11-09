"""PiCar-X-style commands shared by the simulator and the real ROS driver."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DriveProfile:
    speed_per_power: float
    wheelbase: float
    max_power: float = 100.0
    max_angle: float = 25.0

    def __post_init__(self):
        if not (math.isfinite(self.speed_per_power) and self.speed_per_power > 0
                and math.isfinite(self.wheelbase) and self.wheelbase > 0
                and 0 < self.max_power <= 100 and 0 < self.max_angle <= 25):
            raise ValueError("Invalid drive profile")


def simulation_profile(settings):
    return (DriveProfile(.005, .10) if settings.get("lap_count")
            else DriveProfile(.005, .25))


class Car:
    """One tick of buffered commands. Angles are degrees: +right, -left."""
    def __init__(self, profile):
        self.profile = profile
        self.power = 0.0
        self.angle = 0.0

    def forward(self, power):
        power = float(power)
        if not math.isfinite(power):
            raise ValueError("Power must be finite")
        self.power = max(0.0, min(self.profile.max_power, power))

    def set_dir_servo_angle(self, angle):
        angle = float(angle)
        if not math.isfinite(angle):
            raise ValueError("Steering must be finite")
        self.angle = max(-self.profile.max_angle, min(self.profile.max_angle, angle))

    def stop(self):
        self.power = 0.0


def drive_step(controller, observation, profile):
    # Fresh buffer prevents a missing forward()/exception from retaining motion.
    car = Car(profile)
    controller.drive(car, observation)
    return car


def to_twist(car):
    """Only the simulator translates PiCar-X units into ROS Twist units."""
    speed = car.power * car.profile.speed_per_power
    yaw_rate = -speed * math.tan(math.radians(car.angle)) / car.profile.wheelbase
    return speed, yaw_rate
