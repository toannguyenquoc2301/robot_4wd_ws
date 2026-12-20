"""Bridge the installed Yahboom firmware to ROS velocity and encoder odometry."""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray, Float64MultiArray
from tf2_ros import TransformBroadcaster
import serial

from .wheel_speed import WheelSpeed


def signed_delta(current, previous):
    return (current - previous + 2**31) % 2**32 - 2**31


class MotionBridge(Node):
    def __init__(self):
        super().__init__('motion_bridge')
        defaults = {
            'port': '', 'cmd_topic': '/cmd_vel', 'enable_motion': False,
            'closed_loop': False, 'speed_kp': 300.0, 'speed_ki': 2000.0,
            'calibration_drive': False, 'left_channels': [0, 0], 'right_channels': [0, 0],
            'meters_per_count': [0.0] * 4, 'track_width': 0.0,
            'max_pwm': 120, 'min_pwm': 0, 'max_linear': 0.14, 'max_angular': 0.4,
            'start_pwm': 35.0, 'turn_start_pwm': 60.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        self.left = self.cfg['left_channels']
        self.right = self.cfg['right_channels']
        if not 0 <= self.cfg['min_pwm'] < self.cfg['max_pwm'] <= 255:
            raise ValueError('Expected 0 <= min_pwm < max_pwm <= 255')
        if not all(math.isfinite(self.cfg[k]) and self.cfg[k] > 0
                   for k in ('max_linear', 'max_angular')):
            raise ValueError('Speed scales must be finite and positive')
        scales = self.cfg['meters_per_count']
        valid_layout = (len(self.left) == len(self.right) == 2
                        and sorted(map(abs, self.left + self.right)) == [1, 2, 3, 4])
        self.calibrated = (valid_layout
                           and len(scales) == 4 and all(math.isfinite(s) and s for s in scales)
                           and math.isfinite(self.cfg['track_width'])
                           and self.cfg['track_width'] > 0)
        if self.cfg['enable_motion']:
            if not valid_layout:
                raise ValueError('Configure two motor channels on each side')
            if not self.calibrated and not self.cfg['calibration_drive']:
                raise ValueError('Calibrate the encoders before enabling motion')

        self.port = None
        self.buffer = b''
        self.retry_at = 0.0
        self.query_at = 0.0
        self.ready = False
        self.previous = None
        self.encoder_at = -math.inf
        self.command_at = -math.inf
        self.target = (0.0, 0.0)
        self.wheel_velocities = [0.] * 4
        self.feedback_at = -math.inf
        self.control_at = None
        self.speed_controller = WheelSpeed(self.cfg['max_pwm'], self.cfg['max_linear'],
                                           self.cfg['speed_kp'], self.cfg['speed_ki'],
                                           self.cfg['start_pwm'], self.cfg['turn_start_pwm'])
        self.x = self.y = self.yaw = 0.0
        self.control_debug = self.create_publisher(Float64MultiArray, '/wheel_control', 10)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.counts = self.create_publisher(Int64MultiArray, '/wheel_counts', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, self.cfg['cmd_topic'], self.on_command, 1)
        self.create_timer(0.05, self.tick)

    def on_command(self, msg):
        target = msg.linear.x, msg.angular.z
        self.target = target if all(map(math.isfinite, target)) else (0.0, 0.0)
        self.command_at = time.monotonic()

    def connect(self, now):
        if now < self.retry_at:
            return
        self.retry_at = now + 1.0
        try:
            self.port = serial.Serial(self.cfg['port'], 115200, timeout=0,
                                      write_timeout=0.03, exclusive=True)
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warning(f'Waiting for Yahboom USB: {exc}', throttle_duration_sec=5.0)
            return
        self.ready = False
        self.speed_controller.reset()
        self.control_at = None
        self.feedback_at = -math.inf
        self.previous = None
        self.buffer = b''
        self.query_at = now
        self.encoder_at = self.command_at = -math.inf
        self.get_logger().info(f'Yahboom USB opened: {self.cfg["port"]}')

    def close_serial(self):
        if self.port is None:
            return
        try:
            self.port.write(b'STOP\n')
        except (serial.SerialException, OSError):
            pass
        finally:
            self.port.close()
            self.port = None

    def pwm(self, now):
        if (not self.cfg['enable_motion'] or not self.ready
                or now - self.command_at > 0.35 or now - self.encoder_at > 0.5):
            self.speed_controller.reset()
            self.control_at = None
            return [0] * 4
        if self.cfg['closed_loop'] and self.calibrated:
            return self.speed_pwm(now)
        linear, angular = self.target
        drive = linear / self.cfg['max_linear']
        turn = angular / self.cfg['max_angular']
        left, right = drive - turn, drive + turn
        scale = max(1.0, abs(left), abs(right))
        output = [0] * 4
        # Vòng hở (quét bản đồ): PWM thấp nhất = mức khởi động để lệnh nhỏ vẫn làm bánh quay.
        start = self.cfg['turn_start_pwm'] if left * right < 0 else self.cfg['start_pwm']
        for channels, demand in ((self.left, left), (self.right, right)):
            demand /= scale
            duty = 0
            if demand:
                low = min(max(self.cfg['min_pwm'], start), self.cfg['max_pwm'] - 1)
                high = self.cfg['max_pwm']
                duty = round(math.copysign(low + (high - low) * abs(demand), demand))
            for channel in channels:
                output[abs(channel) - 1] = duty if channel > 0 else -duty
        return output

    def speed_pwm(self, now):
        if now - self.feedback_at > .5:
            self.speed_controller.reset()
            self.control_at = None
            return [0] * 4
        linear, angular = self.target
        half_width = self.cfg['track_width'] / 2.
        left, right = linear - angular * half_width, linear + angular * half_width
        scale = max(1., abs(left) / self.cfg['max_linear'],
                    abs(right) / self.cfg['max_linear'])
        targets = [0.] * 4
        signs = [1] * 4
        for channels, target in ((self.left, left), (self.right, right)):
            for channel in channels:
                targets[abs(channel) - 1] = target / scale
                signs[abs(channel) - 1] = 1 if channel > 0 else -1
        dt = min(.1, max(.001, now - self.control_at)) if self.control_at is not None else .05
        self.control_at = now
        duties = self.speed_controller.update(targets, self.wheel_velocities, dt,
                                              turning=left * right < 0)
        physical = [duty * sign for duty, sign in zip(duties, signs)]
        self.control_debug.publish(Float64MultiArray(
            data=targets + self.wheel_velocities + [float(v) for v in physical]))
        return physical

    def tick(self):
        now = time.monotonic()
        if self.port is None:
            self.connect(now)
            if self.port is None:
                return
        try:
            self.buffer += self.port.read(4096)
            while b'\n' in self.buffer:
                line, self.buffer = self.buffer.split(b'\n', 1)
                self.handle_line(line.strip(), now)
            if len(self.buffer) > 512:
                self.buffer = b''
            if now >= self.query_at:
                self.port.write(b'?\n')
                self.query_at = now + 1.0
            packet = 'M ' + ' '.join(map(str, self.pwm(now))) + '\n'
            self.port.write(packet.encode('ascii'))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Yahboom serial lost: {exc}')
            self.close_serial()

    def handle_line(self, line, now):
        if line.startswith(b'# STATUS '):
            was_ready = self.ready
            self.ready = b'ready=1' in line.split()
            if self.ready and not was_ready:
                self.command_at = -math.inf
                self.get_logger().info('Yahboom confirmed ready')
            return
        if line.startswith(b'# ERR '):
            self.ready = False
            self.command_at = -math.inf
            self.get_logger().warning(line.decode(errors='replace'), throttle_duration_sec=2.0)
        if not line or line.startswith(b'#'):
            return
        fields = line.split(b',')
        if len(fields) != 5:
            return
        try:
            millis, *counts = map(int, fields)
        except ValueError:
            return
        if not 0 <= millis < 2**32 or not all(-2**31 <= count < 2**31 for count in counts):
            return
        self.encoder_at = now
        self.counts.publish(Int64MultiArray(data=counts))
        previous, self.previous = self.previous, (millis, counts)
        if not previous or not self.calibrated:
            return
        elapsed = (millis - previous[0]) % 2**32
        if not 0 < elapsed <= 500:
            return
        distances = [
            signed_delta(current, old) * scale
            for current, old, scale in zip(counts, previous[1], self.cfg['meters_per_count'])
        ]
        left = sum(distances[abs(channel) - 1] for channel in self.left) / 2
        right = sum(distances[abs(channel) - 1] for channel in self.right) / 2
        ds = (left + right) / 2
        dyaw = (right - left) / self.cfg['track_width']
        dt = elapsed / 1000
        self.wheel_velocities = [distance / dt for distance in distances]
        self.feedback_at = now
        self.publish_odom(ds, dyaw, dt)

    def publish_odom(self, ds, dyaw, dt):
        mid = self.yaw + dyaw / 2
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.remainder(self.yaw + dyaw, math.tau)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = ds / dt
        odom.twist.twist.angular.z = dyaw / dt
        for idx, variance in zip((0, 7, 14, 21, 28, 35), (0.02, 0.08, 99999., 99999., 99999., 0.10)):
            odom.pose.covariance[idx] = variance
            odom.twist.covariance[idx] = variance
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = None
    try:
        node = MotionBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_serial()
            node.destroy_node()
        rclpy.try_shutdown()
