"""Bộ điều khiển cục bộ: MPPI (mặc định) và Regulated Pure Pursuit, cùng giao diện compute()."""

import math

import numpy as np

from .costmap import INSCRIBED
from .geometry import wrap


def path_window(path, xy, length):
    """Cắt đoạn đường phía trước robot dài `length` mét, bắt đầu từ điểm gần robot nhất."""
    if path is None or len(path) == 0:
        return None
    start = int(np.argmin(np.hypot(*(path - xy).T)))
    seg = path[start:]
    if len(seg) > 1:
        dist = np.r_[0, np.cumsum(np.hypot(*np.diff(seg, axis=0).T))]
        seg = seg[:max(int(np.searchsorted(dist, length)) + 1, 2)]
    return seg


def point_along(seg, distance):
    if len(seg) == 1:
        return seg[0]
    dist = np.r_[0, np.cumsum(np.hypot(*np.diff(seg, axis=0).T))]
    return seg[min(int(np.searchsorted(dist, distance)), len(seg) - 1)]


class MPPI:
    """Model Predictive Path Integral, mô hình DiffDrive, các critic giống nav2_mppi_controller."""

    name = 'MPPI'

    def __init__(self, cfg, rng=None):
        self.p = cfg['mppi']
        self.max_v = cfg['robot']['max_linear']
        self.max_w = cfg['robot']['max_angular']
        self.rng = rng or np.random.default_rng(1)
        self.reset()
        self.samples = None
        self.optimal = None

    def reset(self):
        self.U = np.zeros((self.p['time_steps'], 2))
        vs = np.linspace(0, self.max_v, 4)
        ws = np.linspace(-self.max_w, self.max_w, 9)
        self.primitives = np.array([(v, w) for v in vs for w in ws] + [(self.p['vx_min'], 0.0)])

    def score(self, V, state, path, goal, costmap, check_yaw):
        """Mô phỏng K chuỗi lệnh V (K, T, 2) và chấm điểm. Trả về (costs, x, y, theta)."""
        p = self.p
        dt = p['model_dt']
        x0, y0, th0, _, _ = state
        K = len(V)
        th = th0 + np.cumsum(V[..., 1] * dt, axis=1)
        th_mid = th - V[..., 1] * dt / 2
        x = x0 + np.cumsum(V[..., 0] * np.cos(th_mid) * dt, axis=1)
        y = y0 + np.cumsum(V[..., 0] * np.sin(th_mid) * dt, axis=1)
        costs = np.zeros(K)
        xy0 = np.array([x0, y0])
        gx, gy, gyaw = goal
        dist_goal = math.hypot(gx - x0, gy - y0)

        # CostCritic: phạt đi gần vật cản, loại quỹ đạo đâm vào vùng inscribed.
        pts = np.stack([x[:, ::2], y[:, ::2]], axis=-1)
        c = costmap.cost_at(pts)
        costs += p['cost_weight'] * (c / 254.0).mean(axis=1)
        costs += 1e6 * (c >= INSCRIBED).any(axis=1)

        if dist_goal < p['goal_threshold']:          # GoalCritic
            costs += p['goal_weight'] * np.hypot(x - gx, y - gy).mean(axis=1)
        if check_yaw and dist_goal < p['goal_angle_threshold']:   # GoalAngleCritic
            costs += p['goal_angle_weight'] * np.abs(wrap(th - gyaw)).mean(axis=1)

        seg = path_window(path, xy0, 1.5)
        if seg is not None and len(seg) > 1:
            occupied = (costmap.cost_at(seg) >= INSCRIBED).mean()
            if dist_goal > p['path_align_threshold'] and occupied <= p['path_occupancy_ratio']:
                sub = np.stack([x[:, ::4], y[:, ::4]], axis=-1)              # PathAlignCritic
                d = np.hypot(sub[:, :, None, 0] - seg[None, None, :, 0],
                             sub[:, :, None, 1] - seg[None, None, :, 1]).min(axis=2)
                costs += p['path_align_weight'] * d.mean(axis=1)
            target = point_along(seg, p['path_follow_lookahead'])
            if dist_goal > p['goal_threshold']:                              # PathFollowCritic
                costs += p['path_follow_weight'] * np.hypot(x[:, -1] - target[0], y[:, -1] - target[1])
            heading = math.atan2(target[1] - y0, target[0] - x0)
            if dist_goal > p['path_align_threshold'] and abs(wrap(heading - th0)) > p['path_angle_max']:
                costs += p['path_angle_weight'] * np.abs(wrap(th - heading)).mean(axis=1)  # PathAngle
        if dist_goal > p['goal_angle_threshold']:                            # PreferForwardCritic
            costs += p['prefer_forward_weight'] * np.maximum(-V[..., 0], 0).sum(axis=1) * dt

        return costs, x, y, th

    def compute(self, state, path, goal, costmap, check_yaw):
        p = self.p
        T, K, dt = p['time_steps'], p['batch_size'], p['model_dt']
        x0, y0, th0, v0, w0 = state
        eps = self.rng.normal(size=(K, T, 2)) * (p['vx_std'], p['wz_std'])
        eps[0] = 0.0                                  # giữ một mẫu = chuỗi tối ưu cũ
        V = self.U[None] + eps
        # Thêm một lưới lệnh hằng (v, w): giúp thoát nhanh khi chuỗi cũ kém (khởi động, sau hồi phục).
        n = len(self.primitives)
        V[1:n + 1] = self.primitives[:, None, :]
        V[..., 0] = np.clip(V[..., 0], p['vx_min'], self.max_v)
        V[..., 1] = np.clip(V[..., 1], -self.max_w, self.max_w)
        v_prev, w_prev = np.full(K, v0), np.full(K, w0)
        for t in range(T):                            # giới hạn gia tốc
            V[:, t, 0] = np.clip(V[:, t, 0], v_prev + p['ax_min'] * dt, v_prev + p['ax_max'] * dt)
            V[:, t, 1] = np.clip(V[:, t, 1], w_prev - p['az_max'] * dt, w_prev + p['az_max'] * dt)
            v_prev, w_prev = V[:, t, 0], V[:, t, 1]
        costs, x, y, th = self.score(V, state, path, goal, costmap, check_yaw)
        best = costs.min()
        # Softmax với nhiệt độ tương đối: chia cho độ phân tán chi phí (median - min) của chu kỳ này,
        # nên temperature không phụ thuộc thang đo của các critic.
        finite = costs[costs < 1e5]
        spread = (np.median(finite) - best) if len(finite) > 1 else 1.0
        weights = np.exp(-(costs - best) / (p['temperature'] * max(spread, 1e-6)))
        weights /= weights.sum()
        self.U = np.tensordot(weights, V, axes=1)
        window = max(int(p.get('smoothing_window', 5)), 1)   # làm mượt kiểu Savitzky-Golay rút gọn
        if window > 1:
            kernel = np.ones(window) / window
            padded = np.r_[np.repeat(self.U[:1], window // 2, 0), self.U, np.repeat(self.U[-1:], window // 2, 0)]
            self.U = np.c_[np.convolve(padded[:, 0], kernel, 'valid'), np.convolve(padded[:, 1], kernel, 'valid')]
        cmd = self.U[0].copy()
        self.U = np.r_[self.U[1:], self.U[-1:]]

        idx = self.rng.choice(K, size=min(40, K), replace=False)
        self.samples = np.stack([x[idx], y[idx]], axis=-1)
        th_o = th0 + np.cumsum(np.r_[cmd[None], self.U[:-1]][:, 1] * dt)
        vo = np.r_[cmd[None], self.U[:-1]][:, 0]
        self.optimal = np.c_[x0 + np.cumsum(vo * np.cos(th_o) * dt), y0 + np.cumsum(vo * np.sin(th_o) * dt)]
        return float(cmd[0]), float(cmd[1])


class RPP:
    """Regulated Pure Pursuit: bám điểm nhìn trước, giảm tốc khi cua gắt / gần đích."""

    name = 'RPP'

    def __init__(self, cfg, rng=None):
        self.p = cfg['rpp']
        self.max_v = cfg['robot']['max_linear']
        self.max_w = cfg['robot']['max_angular']
        self.samples = None
        self.optimal = None
        self.lookahead_point = None

    def reset(self):
        pass

    def compute(self, state, path, goal, costmap, check_yaw):
        p = self.p
        x0, y0, th0, _, _ = state
        dist_goal = math.hypot(goal[0] - x0, goal[1] - y0)
        seg = path_window(path, np.array([x0, y0]), 2.0)
        target = np.array(goal[:2]) if seg is None or dist_goal < p['lookahead'] \
            else point_along(seg, p['lookahead'])
        self.lookahead_point = target
        dx, dy = target[0] - x0, target[1] - y0
        lx = math.cos(th0) * dx + math.sin(th0) * dy
        ly = -math.sin(th0) * dx + math.cos(th0) * dy
        angle = math.atan2(ly, lx)
        self.optimal = np.array([[x0, y0], target])
        if abs(angle) > p['rotate_to_heading_angle']:
            return 0.0, math.copysign(self.max_w, angle)
        curvature = 2 * ly / max(lx * lx + ly * ly, 1e-6)
        v = self.max_v
        if abs(curvature) > 1e-6 and 1 / abs(curvature) < p['regulated_radius']:
            v *= (1 / abs(curvature)) / p['regulated_radius']
        if dist_goal < p['approach_distance']:
            v *= dist_goal / p['approach_distance']
        v = max(v, p['min_speed'])
        return v, float(np.clip(v * curvature, -self.max_w, self.max_w))


def make(name, cfg):
    return MPPI(cfg) if name == 'mppi' else RPP(cfg)
