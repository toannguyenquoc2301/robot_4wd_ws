"""Run the main workflow or a separate, gamepad-driven encoder calibration."""

import argparse
from contextlib import contextmanager
import fcntl
import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from evdev import ecodes
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile
import rclpy
from std_msgs.msg import Int64MultiArray, UInt16
import yaml

from .motion_bridge import signed_delta
from .workflow import Workflow


class CounterReader(Node):
    def __init__(self):
        super().__init__('yahboom_calibration')
        self.counts = None
        self.sample_at = -math.inf
        self.drive = None
        self.neutral = False
        self.command = self.create_publisher(Twist, '/calibration/cmd_vel', 1)
        self.create_subscription(Int64MultiArray, '/wheel_counts', self.update, QoSProfile(depth=1))
        self.create_subscription(Twist, '/cmd_vel_joy', self.joystick, 1)
        self.create_subscription(UInt16, '/gamepad/button_code', self.button, 10)

    def update(self, msg):
        if len(msg.data) == 4:
            self.counts = list(msg.data)
            self.sample_at = time.monotonic()

    def joystick(self, msg):
        if self.drive is not None:
            if not self.neutral:
                self.neutral = msg.linear.x == 0. and msg.angular.z == 0.
                return
            command = Twist()
            if self.drive == 'straight':
                command.linear.x = msg.linear.x
            else:
                command.angular.z = msg.angular.z
            self.command.publish(command)

    def button(self, msg):
        if msg.data == ecodes.BTN_SOUTH and self.drive is not None:
            self.drive = None
            self.command.publish(Twist())

    def stopped_sample(self):
        self.drive = None
        self.command.publish(Twist())
        # Allow the board to stop and ensure the sample was taken after settling.
        after = time.monotonic() + .7
        limit = after + 5
        while self.sample_at < after and time.monotonic() < limit:
            rclpy.spin_once(self, timeout_sec=.1)
        if self.counts is None or self.sample_at < after:
            raise RuntimeError('Không nhận được encoder mới từ Yahboom. Kiểm tra cổng USB.')
        return self.counts.copy()

    def measure_leg(self, mode, instructions):
        print(instructions, flush=True)
        self.neutral = False
        self.drive = mode
        try:
            while self.drive is not None:
                rclpy.spin_once(self, timeout_sec=.2)
                if time.monotonic() - self.sample_at > 1.5:
                    raise RuntimeError('Mất dữ liệu encoder trong lúc hiệu chuẩn.')
        finally:
            self.drive = None
            self.command.publish(Twist())
        return self.stopped_sample()


def calibration(before, straight, turned, distance, angle, left, right):
    counts = [signed_delta(b, a) for a, b in zip(before, straight)]
    if min(map(abs, counts)) < 10:
        raise ValueError('Mỗi bánh cần thay đổi ít nhất 10 xung trong chặng đi thẳng.')
    scales = [distance / count for count in counts]
    travel = [signed_delta(b, a) * scale for a, b, scale in zip(straight, turned, scales)]
    left_distance = sum(travel[abs(channel) - 1] for channel in left) / 2
    right_distance = sum(travel[abs(channel) - 1] for channel in right) / 2
    width = (right_distance - left_distance) / angle
    if not .05 <= width <= .8 or not left_distance < 0 < right_distance:
        raise ValueError('Chặng quay không hợp lệ. Xoay tại chỗ ngược kim đồng hồ đúng một vòng.')
    return scales, width


def state_path():
    return Path.home() / 'robot_4wd_ws' / 'yahboom_state' / 'hardware.yaml'


@contextmanager
def exclusive_session(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with (path.parent / 'session.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Yahboom đang chạy. Hãy dừng phiên hiện tại trước.') from None
        yield


def calibrate(path, config, distance):
    # The launcher needs a hardware file before the first successful calibration.
    # Leave the saved hardware.yaml untouched until both measurements succeed.
    temporary = path.with_name('hardware.calibration.tmp.yaml')
    temporary.write_text(yaml.safe_dump(config, sort_keys=False))
    process = None
    node = None
    try:
        rclpy.init()
        node = CounterReader()
        process = subprocess.Popen(
            ['ros2', 'launch', 'yahboom_4wd', 'robot.launch.py',
             'mode:=calibration', 'enable_motion:=true', f'hardware:={temporary}'],
            start_new_session=True,
        )
        print('Đặt xe ở vạch xuất phát và đánh dấu hướng ban đầu. Nhấn Enter khi xe đã đứng yên.',
              flush=True)
        input()
        before = node.stopped_sample()
        straight = node.measure_leg(
            'straight',
            f'Giữ D-pad Lên (hoặc Xuống) lái thẳng tới vạch {distance:g} m. Nhả nút rồi bấm A để chốt.',
        )
        turned = node.measure_leg(
            'turn',
            'Giữ D-pad Trái xoay xe tại chỗ ngược chiều kim đồng hồ đúng một vòng. Nhả nút rồi bấm A.',
        )
        scales, width = calibration(before, straight, turned, distance, math.tau,
                                    config['left_channels'], config['right_channels'])
        config['meters_per_count'] = scales
        config['track_width'] = width
        config['wheel_diameter_mm'] = 60.0
        config['estimated_counts_per_wheel_revolution'] = [
            round(math.pi * .060 / abs(scale), 2) for scale in scales
        ]
        temporary.write_text(yaml.safe_dump(config, sort_keys=False))
        temporary.replace(path)
        print(f'Đã lưu hiệu chuẩn: {path}', flush=True)
        print(f'm/count={scales}; khoảng cách hiệu dụng={width:.3f} m', flush=True)
    finally:
        Workflow.stop(process)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        temporary.unlink(missing_ok=True)


def calibrate_main():
    parser = argparse.ArgumentParser(description='Hiệu chuẩn bằng tay cầm trên quãng đường đã đo.')
    parser.add_argument('--distance', type=float, default=1.0, help='Quãng đường đo trên sàn, mét.')
    args = parser.parse_args()
    if not math.isfinite(args.distance) or args.distance < .2:
        parser.error('Quãng đường phải ít nhất 0,2 m.')
    path = state_path()
    share = Path(get_package_share_directory('yahboom_4wd'))
    with exclusive_session(path):
        source = path if path.exists() else share / 'config/hardware.yaml'
        config = yaml.safe_load(source.read_text())
        try:
            calibrate(path, config, args.distance)
        except (KeyboardInterrupt, EOFError):
            pass
        except (RuntimeError, ValueError) as exc:
            raise SystemExit(f'Hiệu chuẩn bị dừng: {exc}') from None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', nargs='?', choices=['auto', 'mapping'], default='auto')
    args = parser.parse_args()
    path = state_path()
    with exclusive_session(path):
        config = yaml.safe_load(path.read_text()) if path.is_file() else {}
        if not config.get('meters_per_count') or not config.get('track_width'):
            raise SystemExit('Chưa có hiệu chuẩn hợp lệ. Chạy riêng: ros2 run yahboom_4wd calibrate')
        try:
            subprocess.run(['ros2', 'launch', 'yahboom_4wd', 'workflow.launch.py',
                            f'hardware:={path}', f'start_mapping:={str(args.mode == "mapping").lower()}'], check=True)
        except KeyboardInterrupt:
            pass
