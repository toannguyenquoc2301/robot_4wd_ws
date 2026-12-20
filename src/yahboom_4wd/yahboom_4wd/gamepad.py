#!/usr/bin/env python3
"""Read the ShanWan gamepad and optionally publish ROS 2 Twist commands.

Mặc định lái bằng D-pad:
  Lên / Xuống   : tiến / lùi (lùi bằng một nửa tốc độ)
  Trái / Phải   : xoay tại chỗ; giữ kèm Lên/Xuống để đi cong
  L1 / R1       : giảm / tăng mức tốc độ (40 %, 70 %, 100 %)
Nhả hết nút là dừng ngay. Tốc độ tăng mềm, giảm tức thì.
Dùng lại cần analog: --input stick.
"""

import argparse
from contextlib import suppress
import errno
import math
from pathlib import Path
import select
import signal
import time

from evdev import InputDevice, ecodes as ec
from rclpy.utilities import remove_ros_args


USB_ID = (0x2563, 0x0526)
JOYSTICK_LINK = Path("/dev/input/by-id/usb-SHANWAN_Android_Gamepad-event-joystick")
PUBLISH_PERIOD = 0.05
RESCAN_PERIOD = 0.5


def receiver_status():
    for device in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if ((device / "idVendor").read_text().strip() != "2563"
                    or (device / "idProduct").read_text().strip() != "0526"):
                continue
            interfaces = list(device.parent.glob(device.name + ":*"))
            if not interfaces or not (device / "bConfigurationValue").read_text().strip():
                return "Bộ thu ShanWan chưa được USB cấu hình. Rút riêng đầu thu rồi cắm sang cổng khác. Có thể mở SLAM bằng ~/robot_4wd_ws/run_robot.sh mapping."
            if any(not (interface / "driver").exists() for interface in interfaces):
                return "ShanWan USB detected, but its HID driver is missing. Run recover_gamepad.py with sudo."
            return "ShanWan USB detected. Waiting for its joystick interface."
        except OSError:
            continue
    return "Waiting for ShanWan USB receiver 2563:0526."


DPAD_KEYS = {
    ec.BTN_DPAD_UP: 'up', ec.BTN_DPAD_DOWN: 'down',
    ec.BTN_DPAD_LEFT: 'left', ec.BTN_DPAD_RIGHT: 'right',
}
HAT_AXES = (ec.ABS_HAT0X, ec.ABS_HAT0Y)
SPEED_LEVELS = (0.4, 0.7, 1.0)


def has_dpad(caps):
    return (set(HAT_AXES) <= set(caps.get(ec.EV_ABS, []))
            or set(DPAD_KEYS) <= set(caps.get(ec.EV_KEY, [])))


def find_gamepad(axes):
    """`axes`: các trục ABS bắt buộc, hoặc hàm kiểm tra capabilities (chế độ D-pad)."""
    paths = [JOYSTICK_LINK, *sorted(Path("/dev/input").glob("event*"))]
    seen = set()
    access_denied = False
    for path in paths:
        target = path.resolve()
        if target in seen:
            continue
        seen.add(target)
        try:
            device = InputDevice(target)
        except PermissionError:
            if target == JOYSTICK_LINK.resolve():
                access_denied = True
            else:
                with suppress(OSError):
                    uevent = Path("/sys/class/input", target.name, "device/uevent")
                    access_denied |= any(
                        line.lower().split("/")[1:3] == ["2563", "526"]
                        for line in uevent.read_text().splitlines()
                        if line.startswith("PRODUCT=")
                    )
            continue
        except OSError:
            continue
        selected = False
        try:
            info = device.info
            if info.bustype != ec.BUS_USB or (info.vendor, info.product) != USB_ID:
                continue
            caps = device.capabilities(absinfo=False)
            selected = (axes(caps) if callable(axes)
                        else set(axes) <= set(caps.get(ec.EV_ABS, [])))
            if selected:
                return device, access_denied
        except OSError:
            continue
        finally:
            if not selected:
                device.close()
    return None, access_denied


def normalize(raw, axis, deadzone):
    center = (axis.min + axis.max) / 2
    span = (axis.max - axis.min) / 2
    if span <= 0:
        raise ValueError("Joystick axis has an invalid range")
    value = max(-1.0, min(1.0, (raw - center) / span))
    deadzone = max(deadzone, axis.flat / span)
    if abs(value) <= deadzone:
        return 0.0
    return math.copysign((abs(value) - deadzone) / (1 - deadzone), value)


class Gamepad:
    def __init__(self, device, args):
        self.device = device
        self.args = args
        self.dpad_mode = getattr(args, 'input', 'stick') == 'dpad'
        self.centered = False
        if self.dpad_mode:
            caps = device.capabilities(absinfo=False)
            self.hat = set(HAT_AXES) <= set(caps.get(ec.EV_ABS, []))
            self.axes = {code: device.absinfo(code) for code in HAT_AXES} if self.hat else {}
            self.values = {code: axis.value for code, axis in self.axes.items()}
            self.pressed = set()
            self.level = len(SPEED_LEVELS) - 1
            self.linear = self.angular = 0.0
            self.last = None
            return
        self.axes = {code: device.absinfo(code) for code in (args.turn_axis, args.drive_axis)}
        for axis in self.axes.values():
            normalize(axis.value, axis, args.deadzone)
        self.values = {code: axis.value for code, axis in self.axes.items()}

    def dpad(self):
        """(drive, turn) mỗi giá trị -1, 0 hoặc 1. turn = +1 là xoay trái (ngược kim đồng hồ)."""
        if self.hat:
            drive = -self.values.get(ec.ABS_HAT0Y, 0)
            turn = -self.values.get(ec.ABS_HAT0X, 0)
        else:
            drive = ('up' in self.pressed) - ('down' in self.pressed)
            turn = ('left' in self.pressed) - ('right' in self.pressed)
        return max(-1, min(1, drive)), max(-1, min(1, turn))

    def dpad_command(self, now):
        drive, turn = self.dpad()
        dt = 0.0 if self.last is None else min(0.2, max(0.0, now - self.last))
        self.last = now
        if not (drive or turn):
            self.centered = True
            self.linear = self.angular = 0.0
            return 0.0, 0.0
        if not self.centered:
            return 0.0, 0.0
        level = SPEED_LEVELS[self.level]
        linear = drive * self.args.linear * level * (1.0 if drive > 0 else self.args.reverse_ratio)
        angular = turn * self.args.angular * level * (self.args.arc_ratio if drive else 1.0)
        self.linear = self.ramp(self.linear, linear, self.args.linear_accel * dt)
        self.angular = self.ramp(self.angular, angular, self.args.angular_accel * dt)
        return self.linear, self.angular

    @staticmethod
    def ramp(current, target, step):
        """Tăng mềm theo gia tốc; nhả nút, đổi chiều hay giảm tốc thì áp dụng ngay (an toàn)."""
        if target == 0 or current * target < 0:
            current = 0.0
        if target == 0 or abs(target) <= abs(current):
            return target
        return current + math.copysign(min(step, abs(target) - abs(current)), target)

    def change_level(self, step):
        self.level = max(0, min(len(SPEED_LEVELS) - 1, self.level + step))
        print(f"Mức tốc độ D-pad: {SPEED_LEVELS[self.level]:.0%}", flush=True)

    def sticks(self):
        turn = normalize(self.values[self.args.turn_axis], self.axes[self.args.turn_axis],
                         self.args.deadzone)
        drive = normalize(self.values[self.args.drive_axis], self.axes[self.args.drive_axis],
                          self.args.deadzone)
        return drive, turn

    def command(self, now):
        if self.dpad_mode:
            return self.dpad_command(now)
        drive, turn = self.sticks()
        if not (drive or turn):
            self.centered = True
            return 0.0, 0.0
        if not self.centered:
            return 0.0, 0.0
        return -drive * self.args.linear, -turn * self.args.angular

    def read(self, button):
        for event in self.device.read():
            if event.type == ec.EV_SYN and event.code == ec.SYN_DROPPED:
                raise OSError(errno.EOVERFLOW, "Lost gamepad input events")
            if event.type == ec.EV_KEY and self.dpad_mode and event.code in DPAD_KEYS:
                name = DPAD_KEYS[event.code]
                if event.value:
                    self.pressed.add(name)
                else:
                    self.pressed.discard(name)
                continue
            if event.type == ec.EV_KEY and event.value == 1:
                if self.dpad_mode and event.code in (ec.BTN_TL, ec.BTN_TR):
                    self.change_level(1 if event.code == ec.BTN_TR else -1)
                button(event.code)
            if event.type == ec.EV_ABS and event.code in self.axes:
                self.values[event.code] = event.value

def run(args, emit, button=lambda _code: None):
    pad = None
    next_scan = 0.0
    next_publish = 0.0
    last_status = None
    try:
        while True:
            now = time.monotonic()
            if pad is None and now >= next_scan:
                device, denied = find_gamepad(has_dpad if args.input == 'dpad'
                                              else (args.turn_axis, args.drive_axis))
                status = ("Access denied for ShanWan joystick." if denied
                          else receiver_status())
                if device is not None:
                    try:
                        pad = Gamepad(device, args)
                    except (OSError, ValueError) as error:
                        device.close()
                        status = str(error)
                    else:
                        status = f"Connected: {device.name} ({device.path})"
                if status != last_status:
                    print(status, flush=True)
                    last_status = status
                next_scan = now + RESCAN_PERIOD

            if now >= next_publish:
                emit(*(pad.command(now) if pad else (0.0, 0.0)))
                next_publish = now + PUBLISH_PERIOD

            wait = max(0.0, next_publish - time.monotonic())
            if pad is None:
                time.sleep(wait)
                continue
            try:
                readable, _, _ = select.select([pad.device.fd], [], [], wait)
                if readable:
                    if args.diagnose:
                        for event in pad.device.read():
                            if event.type in (ec.EV_ABS, ec.EV_KEY):
                                name = ec.bytype[event.type].get(event.code, event.code)
                                print(f"{name}: {event.value}", flush=True)
                            if event.type == ec.EV_SYN and event.code == ec.SYN_DROPPED:
                                raise OSError(errno.EOVERFLOW, "Lost gamepad input events")
                        continue
                    pad.command(time.monotonic())
                    pad.read(button)
            except BlockingIOError:
                continue
            except OSError as error:
                emit(0.0, 0.0)
                print(f"Gamepad disconnected or input lost: {error}", flush=True)
                pad.device.close()
                pad = None
                next_scan = time.monotonic() + RESCAN_PERIOD
    finally:
        if pad is not None:
            pad.device.close()
        emit(0.0, 0.0)


def event_code(name):
    try:
        return ec.ecodes[name]
    except KeyError:
        raise argparse.ArgumentTypeError(f"Unknown Linux input code: {name}") from None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--publish", action="store_true", help="Enable ROS publishing")
    mode.add_argument("--diagnose", action="store_true", help="Print raw axes and buttons")
    parser.add_argument("--topic", default="/cmd_vel_joy")
    parser.add_argument("--drive-axis", type=event_code, default="ABS_Y")
    parser.add_argument("--turn-axis", type=event_code, default="ABS_X")
    parser.add_argument("--linear", type=float, default=0.12, help="Maximum m/s")
    parser.add_argument("--angular", type=float, default=0.6, help="Maximum rad/s")
    parser.add_argument("--deadzone", type=float, default=0.16)
    parser.add_argument("--input", choices=("dpad", "stick"), default="dpad",
                        help="dpad (mặc định) hoặc cần analog trái")
    parser.add_argument("--reverse-ratio", type=float, default=0.5, help="Tốc độ lùi / tiến")
    parser.add_argument("--arc-ratio", type=float, default=0.6,
                        help="Tỉ lệ tốc độ xoay khi giữ cả Lên/Xuống và Trái/Phải")
    parser.add_argument("--linear-accel", type=float, default=0.35, help="m/s^2 khi tăng tốc")
    parser.add_argument("--angular-accel", type=float, default=1.5, help="rad/s^2 khi tăng tốc")
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.drive_axis == args.turn_axis or not 0 <= args.deadzone < 1
            or not all(math.isfinite(x) and x > 0 for x in
                       (args.linear, args.angular, args.reverse_ratio, args.arc_ratio,
                        args.linear_accel, args.angular_accel))):
        parser.error("Invalid axes, deadzone or speed limits")


    def stop(_signal, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    if args.diagnose:
        print("Move sticks and press buttons to see their Linux codes.", flush=True)
        try:
            run(args, lambda _linear, _angular: None)
        except KeyboardInterrupt:
            pass
        return


    if not args.publish:
        print("Preview only. Nhả hết D-pad/cần rồi bấm để thử. No button is needed.", flush=True)
        last = None

        def preview(linear, angular):
            nonlocal last
            command = (round(linear, 3), round(angular, 3))
            if command != last:
                print(f"linear.x={command[0]:.3f} angular.z={command[1]:.3f}", flush=True)
                last = command

        try:
            run(args, preview)
        except KeyboardInterrupt:
            pass
        return

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import UInt16
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("shanwan_gamepad")
    publisher = node.create_publisher(Twist, args.topic, 1)
    buttons = node.create_publisher(UInt16, '/gamepad/button_code', 10)

    def publish(linear, angular):
        message = Twist()
        message.linear.x = linear
        message.angular.z = angular
        publisher.publish(message)

    try:
        run(args, publish, lambda code: buttons.publish(UInt16(data=code)))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
