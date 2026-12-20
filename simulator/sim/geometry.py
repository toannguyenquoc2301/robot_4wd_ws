"""Hình học 2D dùng chung: góc, footprint, va chạm, tia lidar."""

import math

import numpy as np


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def to_world(pose, points):
    """Điểm trong khung robot -> khung thế giới. pose = (x, y, theta)."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    pts = np.asarray(points, float)
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]


def to_robot(pose, points):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    d = np.asarray(points, float) - (x, y)
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def rect_corners(half_length, half_width):
    return np.array([[half_length, half_width], [-half_length, half_width],
                     [-half_length, -half_width], [half_length, -half_width]])


def obb_hits_aabb(corners, box):
    """Định lý trục phân tách: hình chữ nhật xoay (4 góc) với hộp thẳng trục (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = box
    if corners[:, 0].max() < x0 or corners[:, 0].min() > x1:
        return False
    if corners[:, 1].max() < y0 or corners[:, 1].min() > y1:
        return False
    box_pts = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    for edge in (corners[1] - corners[0], corners[2] - corners[1]):
        axis = np.array([-edge[1], edge[0]])
        a, b = corners @ axis, box_pts @ axis
        if a.max() < b.min() or b.max() < a.min():
            return False
    return True


def obb_hits_circle(pose, half_length, half_width, centre, radius):
    local = to_robot(pose, [centre])[0]
    nearest = np.clip(local, (-half_length, -half_width), (half_length, half_width))
    return float(np.hypot(*(local - nearest))) < radius


def ray_cast(origin, angles, boxes, circles, max_range):
    """Khoảng cách tới vật gần nhất theo từng tia. boxes (N,4) x0 y0 x1 y1, circles (M,3) x y r."""
    ox, oy = origin
    dx, dy = np.cos(angles), np.sin(angles)
    best = np.full(len(angles), np.inf)
    if len(boxes):
        b = np.asarray(boxes, float)
        with np.errstate(divide='ignore', invalid='ignore'):
            inv_x = np.where(np.abs(dx) > 1e-12, 1 / dx, np.inf)[:, None]
            inv_y = np.where(np.abs(dy) > 1e-12, 1 / dy, np.inf)[:, None]
            tx1, tx2 = (b[:, 0] - ox) * inv_x, (b[:, 2] - ox) * inv_x
            ty1, ty2 = (b[:, 1] - oy) * inv_y, (b[:, 3] - oy) * inv_y
        tx1, tx2 = np.nan_to_num(tx1, nan=-np.inf), np.nan_to_num(tx2, nan=np.inf)
        ty1, ty2 = np.nan_to_num(ty1, nan=-np.inf), np.nan_to_num(ty2, nan=np.inf)
        t_min = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
        t_max = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
        hit = (t_max >= t_min) & (t_max > 0)
        t = np.where(hit, np.maximum(t_min, 0), np.inf)
        best = np.minimum(best, t.min(axis=1))
    if len(circles):
        c = np.asarray(circles, float)
        fx, fy = ox - c[:, 0], oy - c[:, 1]
        b_half = dx[:, None] * fx + dy[:, None] * fy
        cc = fx ** 2 + fy ** 2 - c[:, 2] ** 2
        disc = b_half ** 2 - cc
        root = np.sqrt(np.maximum(disc, 0))
        t = np.where(disc >= 0, -b_half - root, np.inf)
        t = np.where((disc >= 0) & (t < 0) & (-b_half + root > 0), 0, t)
        t = np.where(t < 0, np.inf, t)
        best = np.minimum(best, t.min(axis=1))
    return np.minimum(best, max_range)
