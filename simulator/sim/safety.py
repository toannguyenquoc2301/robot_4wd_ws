"""Collision monitor kiểu 'approach' (nav2_collision_monitor): giảm tốc để còn >= N giây trước va chạm."""

import math

import numpy as np


def approach_scale(cmd_v, cmd_w, points_robot, half_length, half_width, time_before, simulate_time, step=0.05):
    """points_robot: điểm lidar trong khung robot hiện tại. Trả về (hệ số 0..1, thời gian tới va chạm)."""
    if len(points_robot) == 0 or (abs(cmd_v) < 1e-4 and abs(cmd_w) < 1e-4):
        return 1.0, math.inf
    t = np.arange(step, simulate_time + 1e-9, step)
    th = cmd_w * t
    if abs(cmd_w) > 1e-6:
        dx = cmd_v / cmd_w * np.sin(th)
        dy = cmd_v / cmd_w * (1 - np.cos(th))
    else:
        dx, dy = cmd_v * t, np.zeros_like(t)
    px = points_robot[None, :, 0] - dx[:, None]
    py = points_robot[None, :, 1] - dy[:, None]
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    qx, qy = c * px + s * py, -s * px + c * py
    inside = (np.abs(qx) <= half_length) & (np.abs(qy) <= half_width)
    # Điểm đã nằm trong footprint từ đầu (nhiễu, sát tường) thì bỏ qua để không khoá chết robot.
    already = (np.abs(points_robot[:, 0]) <= half_length) & (np.abs(points_robot[:, 1]) <= half_width)
    inside &= ~already[None, :]
    hit = inside.any(axis=1)
    if not hit.any():
        return 1.0, math.inf
    collision_time = float(t[int(np.argmax(hit))])
    if collision_time >= time_before:
        return 1.0, collision_time
    return max(collision_time / time_before - step / time_before, 0.0), collision_time
