#!/usr/bin/env python3
"""Reinitialize only USB ShanWan 2563:0526 and check its joystick interface."""

import os
from pathlib import Path
import subprocess
import time


def joystick_ready():
    for device in Path('/sys/class/input').glob('event*/device'):
        try:
            vendor = (device / 'id/vendor').read_text().strip().lower()
            product = (device / 'id/product').read_text().strip().lower()
            if vendor == '2563' and product == '0526':
                properties = subprocess.run(
                    ['udevadm', 'info', '-q', 'property', '-p', str(device.parent.resolve())],
                    capture_output=True, text=True, check=False,
                ).stdout
                if 'ID_INPUT_JOYSTICK=1' in properties:
                    print(f'Joystick sẵn sàng: /dev/input/{device.parent.name}', flush=True)
                    return True
        except OSError:
            continue
    return False


def wait_for_joystick():
    for _ in range(30):
        if joystick_ready():
            return True
        time.sleep(.2)
    return False


def main():
    if os.geteuid() != 0:
        raise SystemExit('Chạy lệnh này với sudo để khôi phục trình điều khiển USB.')
    matches = []
    for device in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if ((device / 'idVendor').read_text().strip() == '2563'
                    and (device / 'idProduct').read_text().strip() == '0526'):
                matches.append(device)
        except OSError:
            continue
    if len(matches) != 1:
        raise SystemExit('Cần đúng một bộ thu ShanWan 2563:0526 đang cắm USB.')
    device = matches[0]
    (device / 'power/control').write_text('on')
    if joystick_ready():
        return
    subprocess.run(['modprobe', 'usbhid'], check=True)
    # Retry the interfaces that failed to bind, without changing other USB devices.
    for interface in device.parent.glob(device.name + ':*'):
        if (interface / 'driver').exists():
            continue
        try:
            Path('/sys/bus/usb/drivers/usbhid/bind').write_text(interface.name)
        except OSError as error:
            print(f'Khởi tạo {interface.name}: {error}', flush=True)
    subprocess.run(['udevadm', 'settle', '--timeout=5'], check=False)
    if wait_for_joystick():
        return
    # Reinitialize this receiver if a descriptor read failed during enumeration.
    try:
        (device / 'authorized').write_text('0')
        time.sleep(1)
    except OSError as error:
        print(f'Không thể tạm ngắt bộ thu: {error}', flush=True)
    finally:
        # Always restore authorization, even if the receiver rejects its configuration.
        try:
            (device / 'authorized').write_text('1')
        except OSError as error:
            print(f'Bộ thu không nhận cấu hình USB: {error}', flush=True)
    subprocess.run(['udevadm', 'settle', '--timeout=5'], check=False)
    if not wait_for_joystick():
        raise SystemExit('Bộ thu vẫn lỗi USB. Rút bộ thu, cắm cổng USB khác rồi thử lại.')


if __name__ == '__main__':
    main()
