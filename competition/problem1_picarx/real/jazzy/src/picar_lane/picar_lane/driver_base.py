"""Provided motor safety, arming and lifecycle for both driver variants."""
import math
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from .command_gate import CommandGate


class DriverBase(Node):
    def __init__(self):
        super().__init__('picar_driver')
        for k, v in dict(hardware=False, camera_pan_deg=0.0, camera_tilt_deg=-15.0,
                         timeout=0.4, max_power=100.0, max_angle=25.0,
                         lane_grace=0.2,
                         auto_resume_on_lane_return=False).items():
            self.declare_parameter(k, v)
        p = lambda k: self.get_parameter(k).value
        self.gate = CommandGate(p('timeout'), p('max_power'), p('max_angle'),
                                lane_grace=p('lane_grace'),
                                auto_resume_on_lane_return=p('auto_resume_on_lane_return'))
        self.car = None
        self.fault = False
        self.last_output = None
        pan, tilt = p('camera_pan_deg'), p('camera_tilt_deg')
        if not (math.isfinite(pan) and math.isfinite(tilt) and -90 <= pan <= 90 and -35 <= tilt <= 65):
            raise ValueError('Camera angles outside driver limits')
        if p('hardware'):
            from picarx import Picarx
            self.car = Picarx()
            try:
                self.car.stop()
                self.car.set_dir_servo_angle(0)
                # These are the ONLY camera angle writes in this application.
                # Picarx constructor also initializes to its stored calibration.
                self.car.set_cam_pan_angle(pan)
                self.car.set_cam_tilt_angle(tilt)
            except Exception:
                self.car.stop()
                raise
        self.subscribe_commands()
        self.create_service(SetBool, '/picar/arm', self.arm)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'hardware={p("hardware")} DISARMED. Camera angles fixed at startup.')

    def subscribe_commands(self):
        raise NotImplementedError('Implement the command subscription')

    def drive_car(self, power, angle):
        raise NotImplementedError('Implement PiCar-X steering and forward calls')

    def times(self):
        return time.monotonic(), self.get_clock().now().nanoseconds/1e9

    def receive(self, msg):
        mono, now = self.times()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        accepted = self.gate.receive(stamp, now, mono, msg.lane_valid,
                                     msg.motor_power, msg.steering_angle_deg)
        if not accepted:
            self.apply(0.0, 0.0)

    def arm(self, request, response):
        if not request.data:
            self.gate.disarm()
            self.apply(0.0, 0.0)
            response.success, response.message = True, 'Disarmed'
        elif self.fault:
            response.success, response.message = False, 'Hardware fault: restart driver after inspection'
        else:
            response.success = self.gate.arm(*self.times())
            response.message = ('Armed' if response.success else
                                'Need at least 3 consecutive fresh valid lane frames')
        return response

    def apply(self, power, angle):
        if self.fault:
            power, angle = 0.0, 0.0
        try:
            if self.car:
                if power <= 0:
                    self.car.stop()
                else:
                    self.drive_car(power, angle)
            if (power > 0) != bool(self.last_output and self.last_output[0] > 0):
                self.get_logger().info('DRIVE' if power > 0 else
                                       f'STOP / {self.gate.stop_reason}')
            self.last_output = (power, angle)
        except Exception as exc:
            self.fault = True
            self.gate.disarm()
            self.get_logger().error(f'HARDWARE FAULT: {exc}')
            if self.car:
                try:
                    self.car.stop()
                except Exception as stop_exc:
                    self.get_logger().error(f'Stop failed; switch HAT OFF: {stop_exc}')

    def tick(self):
        self.apply(*self.gate.output(*self.times()))

    def close(self):
        self.gate.disarm()
        if self.car:
            # Avoid Picarx.reset()/close(): they move the camera back to zero.
            self.car.stop()


def run_driver(driver_class, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = driver_class()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            try:
                node.close()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
