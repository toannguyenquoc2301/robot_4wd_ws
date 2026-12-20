"""Robot vi sai: vận tốc đáp ứng bậc nhất (như PI bánh), giới hạn gia tốc, trượt nhẹ, va chạm thật."""

import math

import numpy as np

from .geometry import wrap


class Robot:
    def __init__(self, cfg, pose, rng=None):
        self.cfg = cfg['robot']
        self.rng = rng or np.random.default_rng(0)
        self.reset(pose)

    def reset(self, pose):
        self.x, self.y, self.theta = map(float, pose)
        self.v = self.w = 0.0
        self.bumps = 0
        self.touching = False
        self.travelled = 0.0

    @property
    def pose(self):
        return (self.x, self.y, self.theta)

    def lidar_origin(self):
        lx = self.cfg['lidar_x']
        return (self.x + lx * math.cos(self.theta), self.y + lx * math.sin(self.theta))

    def step(self, dt, cmd_v, cmd_w, world):
        c = self.cfg
        cmd_v = float(np.clip(cmd_v, -c['max_linear'], c['max_linear']))
        cmd_w = float(np.clip(cmd_w, -c['max_angular'], c['max_angular']))
        alpha = 1 - math.exp(-dt / max(c['response_time'], 1e-3))
        self.v += (cmd_v - self.v) * alpha
        self.w += (cmd_w - self.w) * alpha
        slip = c.get('slip', 0.0)
        v = self.v * (1 + self.rng.normal(0, slip)) if slip else self.v
        w = self.w * (1 + self.rng.normal(0, 2 * slip)) if slip else self.w
        theta = self.theta + w * dt / 2
        new = (self.x + v * math.cos(theta) * dt, self.y + v * math.sin(theta) * dt,
               float(wrap(self.theta + w * dt)))
        hl, hw = c['footprint_half_length'], c['footprint_half_width']
        if world.collides(new, hl, hw):
            if not self.touching:
                self.bumps += 1
            self.touching = True
            self.v = self.w = 0.0
            return False
        self.touching = False
        self.travelled += math.hypot(new[0] - self.x, new[1] - self.y)
        self.x, self.y, self.theta = new
        return True
