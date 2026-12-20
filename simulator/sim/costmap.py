"""Costmap kiểu Nav2: lớp tĩnh (bản đồ) + lớp vật cản lidar (đánh dấu/xoá theo tia) + inflation."""

import numpy as np
from scipy import ndimage

LETHAL, INSCRIBED = 254, 253


class Costmap:
    def __init__(self, world, cfg, layer, inscribed_radius):
        c = cfg['costmap']
        self.res = c['resolution']
        self.mark_range = c['mark_range']
        self.clear_range = c['clear_range']
        self.inflation = c[f'{layer}_inflation']
        self.scaling = c[f'{layer}_scaling']
        self.window = c['local_window'] if layer == 'local' else None
        self.use_static = layer == 'global'
        self.inscribed = inscribed_radius
        self.nx = int(np.ceil(world.width / self.res))
        self.ny = int(np.ceil(world.height / self.res))
        self.obstacles = np.zeros((self.ny, self.nx), bool)
        self.set_static(world)
        self.centre = None
        self.compute()

    # ---------- lưới ----------
    def cell(self, xy):
        xy = np.asarray(xy, float)
        return (np.floor(xy[..., 1] / self.res).astype(int), np.floor(xy[..., 0] / self.res).astype(int))

    def world_xy(self, row, col):
        return np.c_[(np.asarray(col) + .5) * self.res, (np.asarray(row) + .5) * self.res]

    def set_static(self, world):
        """Raster hoá các vật in_map (giống bản đồ SLAM đã lưu)."""
        self.static = np.zeros((self.ny, self.nx), bool)
        if not self.use_static:
            return
        ys = (np.arange(self.ny) + .5) * self.res
        xs = (np.arange(self.nx) + .5) * self.res
        gx, gy = np.meshgrid(xs, ys)
        for x0, y0, x1, y1 in world.boxes(known_only=True):
            self.static |= (gx >= x0 - self.res / 2) & (gx <= x1 + self.res / 2) & \
                           (gy >= y0 - self.res / 2) & (gy <= y1 + self.res / 2)
        for cx, cy, r in world.circles(known_only=True):
            self.static |= np.hypot(gx - cx, gy - cy) <= r + self.res / 2

    # ---------- cập nhật từ lidar ----------
    def update(self, origin, angles, ranges, range_max, robot_xy=None):
        ox, oy = origin
        step = self.res / 2
        clear_to = np.minimum(ranges, self.clear_range) - self.res
        samples = np.arange(0, self.clear_range, step)
        dist = np.where(samples[None, :] < clear_to[:, None], samples[None, :], np.nan)
        px = ox + np.cos(angles)[:, None] * dist
        py = oy + np.sin(angles)[:, None] * dist
        ok = ~np.isnan(px)
        rows, cols = self.cell(np.c_[px[ok], py[ok]])
        inside = (rows >= 0) & (rows < self.ny) & (cols >= 0) & (cols < self.nx)
        self.obstacles[rows[inside], cols[inside]] = False
        hit = (ranges < min(self.mark_range, range_max - 0.05))
        hx, hy = ox + np.cos(angles[hit]) * ranges[hit], oy + np.sin(angles[hit]) * ranges[hit]
        rows, cols = self.cell(np.c_[hx, hy])
        inside = (rows >= 0) & (rows < self.ny) & (cols >= 0) & (cols < self.nx)
        self.obstacles[rows[inside], cols[inside]] = True
        if self.window is not None and robot_xy is not None:
            self.centre = robot_xy
            r, c = self.cell(np.asarray(robot_xy))
            half = int(self.window / 2 / self.res)
            mask = np.ones_like(self.obstacles)
            mask[max(r - half, 0):r + half + 1, max(c - half, 0):c + half + 1] = False
            self.obstacles[mask] = False
        self.compute()

    def clear(self):
        self.obstacles[:] = False
        self.compute()

    def compute(self):
        occupied = self.static | self.obstacles
        if occupied.any():
            dist = ndimage.distance_transform_edt(~occupied) * self.res
        else:
            dist = np.full(occupied.shape, np.inf)
        cost = np.where(dist <= self.inflation,
                        252 * np.exp(-self.scaling * np.maximum(dist - self.inscribed, 0)), 0)
        cost = np.where(dist <= self.inscribed, INSCRIBED, cost)
        cost = np.where(occupied, LETHAL, cost)
        self.cost = cost.astype(np.float32)

    def cost_at(self, xy):
        rows, cols = self.cell(xy)
        inside = (rows >= 0) & (rows < self.ny) & (cols >= 0) & (cols < self.nx)
        out = np.full(rows.shape, float(LETHAL), np.float32)
        out[inside] = self.cost[rows[inside], cols[inside]]
        if self.window is not None and self.centre is not None:
            far = np.max(np.abs(np.asarray(xy, float) - self.centre), axis=-1) > self.window / 2
            out[far & inside] = 0.0
        return out
