"""Ghép mọi thứ: thế giới + robot + lidar + costmap + planner + controller + collision monitor
+ hành vi hồi phục (behavior tree) + lượt điểm theo thứ tự đã chọn (workflow)."""

from collections import deque
import math
import time

import numpy as np

from . import controllers, planner, safety
from .costmap import INSCRIBED, Costmap
from .geometry import to_robot, wrap
from .robot import Robot


class Navigator:
    RECOVERIES = ('clear_wait', 'wait')     # như behavior tree trên robot: không lùi mù

    def __init__(self, sim):
        self.sim = sim
        self.waypoints = []           # điểm người dùng chọn (Publish Point)
        self.home = tuple(sim.robot.pose)
        self.legs = deque()
        self.state = 'idle'
        self.goal = None
        self.path = None
        self.log = deque(maxlen=9)
        self.completed = 0
        self.stats = {'legs_ok': 0, 'recoveries': 0, 'auto_retries': 0, 'replans': 0}
        self.scale = 1.0
        self.say('Sẵn sàng. Chọn điểm rồi bấm Space.')

    # ---------- nhật ký ----------
    def say(self, text):
        self.log.append(f'[{self.sim.time:6.1f}s] {text}')

    # ---------- điều khiển lượt ----------
    def start_round(self):
        if not self.waypoints:
            self.say('Chưa có điểm nào. Chế độ 1 rồi click lên bản đồ.')
            return
        self.legs = deque([(x, y, None, False, f'điểm {i + 1}') for i, (x, y) in enumerate(self.waypoints)])
        self.completed = 0
        self.say(f'Bắt đầu lượt: {len(self.waypoints)} điểm, dừng ở điểm cuối.')
        self.begin_leg(reset_auto=True)

    def cancel(self):
        self.state = 'idle'
        self.legs.clear()
        self.goal = self.path = None
        self.say('Đã huỷ lượt.')

    def resume(self):
        if self.state == 'paused' and self.legs:
            self.say('Thử lại chặng đang kẹt.')
            self.begin_leg(reset_auto=True)

    def begin_leg(self, reset_auto=False):
        x, y, yaw, check_yaw, label = self.legs[0]
        rx, ry, _ = self.sim.robot.pose
        if yaw is None:                 # như workflow: hướng đích = hướng đi tới nó
            yaw = math.atan2(y - ry, x - rx)
        self.goal = (x, y, yaw, check_yaw, label)
        self.state = 'active'
        self.path = None
        self.next_plan = self.sim.time
        self.plan_failures = 0
        self.recoveries = 0
        if reset_auto:
            self.auto_retries = 0
        self.anchor = (math.inf, self.sim.time)
        self.sim.controller.reset()

    # ---------- vòng lặp ----------
    def update(self):
        sim, t = self.sim, self.sim.time
        self.scale = 1.0
        if self.state in ('idle', 'paused', 'done'):
            return 0.0, 0.0
        if self.state == 'retry_wait':
            if t >= self.retry_at:
                self.begin_leg()
            return 0.0, 0.0
        if self.state == 'recovery':
            return self.run_recovery()

        robot = sim.robot
        gx, gy, gyaw, check_yaw, label = self.goal
        tol = sim.cfg['goal']
        dist = math.hypot(gx - robot.x, gy - robot.y)
        if dist < tol['xy_tolerance']:
            err = wrap(gyaw - robot.theta)
            if check_yaw and abs(err) > tol['yaw_tolerance']:
                w = float(np.clip(1.5 * err, -robot.cfg['max_angular'], robot.cfg['max_angular']))
                return 0.0, math.copysign(max(abs(w), 0.15), w)
            return self.leg_done()

        if t >= self.next_plan:
            self.next_plan = t + 1 / sim.cfg['planner']['rate']
            path = planner.plan(sim.global_costmap, (robot.x, robot.y), (gx, gy))
            self.stats['replans'] += 1
            if path is None:
                self.plan_failures += 1
                if self.plan_failures == 1:
                    sim.global_costmap.clear()          # ClearGlobalCostmap-Context
                    self.next_plan = t
                else:
                    self.path = None
                    return self.start_recovery('Không tìm được đường (đích bị chặn?)')
            else:
                self.plan_failures = 0
                self.path = self.keep_or_replace(path)
        if self.path is None:
            return 0.0, 0.0

        state = (robot.x, robot.y, robot.theta, robot.v, robot.w)
        v, w = sim.controller.compute(state, self.path, (gx, gy, gyaw), sim.local_costmap,
                                      check_yaw)
        v, w = self.guard(v, w)

        # Progress checker: quãng đường còn lại theo planner phải giảm >= progress_distance
        # trong progress_time. Đi vòng quanh vật đứng trên đích không làm đường ngắn lại -> hồi phục.
        remaining = self.remaining()
        best, at = self.anchor
        if remaining < best - sim.cfg['recovery']['progress_distance']:
            self.anchor = (remaining, t)
        elif t - at > sim.cfg['recovery']['progress_time']:
            return self.start_recovery('Không tiến triển (bị chặn)')
        return v, w

    def remaining(self):
        robot = self.sim.robot
        if self.path is None or len(self.path) < 2:
            return math.hypot(self.goal[0] - robot.x, self.goal[1] - robot.y)
        start = int(np.argmin(np.hypot(self.path[:, 0] - robot.x, self.path[:, 1] - robot.y)))
        rest = np.r_[[[robot.x, robot.y]], self.path[start + 1:]]
        return float(np.hypot(*np.diff(rest, axis=0).T).sum())

    def keep_or_replace(self, new):
        """Giữ đường cũ nếu vẫn thông và đường mới không ngắn hơn rõ rệt (tránh lắc giữa hai ngả)."""
        old = self.path
        if old is None or len(old) < 2:
            return new
        robot = self.sim.robot
        start = int(np.argmin(np.hypot(old[:, 0] - robot.x, old[:, 1] - robot.y)))
        rest = np.r_[[[robot.x, robot.y]], old[start + 1:]]
        if len(rest) < 2 or (self.sim.global_costmap.cost_at(rest[1:]) >= INSCRIBED).any():
            return new
        length = lambda p: float(np.hypot(*np.diff(p, axis=0).T).sum())
        return new if length(new) < 0.85 * length(rest) else rest

    def guard(self, v, w):
        sim = self.sim
        cm = sim.cfg['collision_monitor']
        if not cm['enabled'] or sim.scan_points is None:
            return v, w
        rc = sim.cfg['robot']
        pts = to_robot(sim.robot.pose, sim.scan_points)
        self.scale, _ = safety.approach_scale(v, w, pts, rc['footprint_half_length'], rc['footprint_half_width'],
                                              cm['time_before_collision'], cm['simulate_ahead_time'])
        return v * self.scale, w * self.scale

    def leg_done(self):
        _, _, _, _, label = self.goal
        self.legs.popleft()
        self.completed += 1
        self.stats['legs_ok'] += 1
        self.say(f'Tới {label}.')
        if not self.legs:
            self.state = 'done'
            self.goal = self.path = None
            self.waypoints.clear()
            self.say('Hoàn thành lượt, robot dừng tại điểm cuối.')
            return 0.0, 0.0
        self.begin_leg(reset_auto=True)
        return 0.0, 0.0

    # ---------- behavior tree: hồi phục ----------
    def start_recovery(self, reason):
        rc = self.sim.cfg['recovery']
        self.recoveries += 1
        self.stats['recoveries'] += 1
        if self.recoveries > rc['retries']:
            return self.leg_failed()
        action = self.RECOVERIES[(self.recoveries - 1) % len(self.RECOVERIES)]
        t = self.sim.time
        self.recovery = {'action': action, 'start': t, 'xy': (self.sim.robot.x, self.sim.robot.y)}
        if action == 'clear_wait':
            self.sim.local_costmap.clear()
            self.sim.global_costmap.clear()
            self.recovery['until'] = t + rc['wait_short']
            text = f'xoá costmap, chờ {rc["wait_short"]:g} s'
        elif action == 'backup':
            self.recovery['until'] = t + 5.0
            text = f'lùi {rc["backup_distance"] * 100:g} cm'
        else:
            self.recovery['until'] = t + rc['wait_long']
            text = f'chờ {rc["wait_long"]:g} s'
        self.state = 'recovery'
        self.say(f'{reason} -> hồi phục {self.recoveries}/{rc["retries"]}: {text}.')
        return 0.0, 0.0

    def run_recovery(self):
        rec, sim = self.recovery, self.sim
        rc = sim.cfg['recovery']
        done = sim.time >= rec['until']
        cmd = (0.0, 0.0)
        if rec['action'] == 'backup' and not done:
            moved = math.hypot(sim.robot.x - rec['xy'][0], sim.robot.y - rec['xy'][1])
            done = moved >= rc['backup_distance']
            cmd = self.guard(-rc['backup_speed'], 0.0)
        if done:
            self.state = 'active'
            self.path = None
            self.next_plan = sim.time
            self.anchor = (math.inf, sim.time)
            sim.controller.reset()
            return 0.0, 0.0
        return cmd

    # ---------- workflow: tự thử lại ----------
    def leg_failed(self):
        rc = self.sim.cfg['recovery']
        label = self.goal[4]
        if self.auto_retries < rc['auto_retries']:
            self.auto_retries += 1
            self.stats['auto_retries'] += 1
            self.state = 'retry_wait'
            self.retry_at = self.sim.time + rc['retry_delay']
            self.say(f'{label} bị chặn. Tự thử lại {self.auto_retries}/{rc["auto_retries"]} '
                     f'sau {rc["retry_delay"]:g} s, đích giữ nguyên.')
        else:
            self.state = 'paused'
            self.say(f'Tạm dừng ở {label}. Space: thử lại, C: huỷ lượt.')
        return 0.0, 0.0


class Simulation:
    def __init__(self, world, cfg, controller=None, seed=0):
        self.cfg = cfg
        self.world = world
        self.rng = np.random.default_rng(seed)
        self.time = 0.0
        self.dt = cfg['mppi']['model_dt']
        self.robot = Robot(cfg, world.start, np.random.default_rng(seed + 1))
        self.controller_name = controller or cfg.get('controller', 'mppi')
        self.controller = controllers.make(self.controller_name, cfg)
        self.scan = None
        self.scan_points = None
        self.next_scan = 0.0
        self.compute_ms = 0.0
        self.build_costmaps()
        self.nav = Navigator(self)
        self.cmd = (0.0, 0.0)

    def build_costmaps(self):
        rc = self.cfg['robot']
        inscribed = min(rc['footprint_half_length'], rc['footprint_half_width'])
        self.global_costmap = Costmap(self.world, self.cfg, 'global', inscribed)
        self.local_costmap = Costmap(self.world, self.cfg, 'local', inscribed)

    def map_changed(self):
        """Gọi khi thêm/xoá vật in_map (tương đương quét lại bản đồ)."""
        self.global_costmap.set_static(self.world)
        self.global_costmap.compute()

    def switch_controller(self, name=None):
        self.controller_name = name or ('rpp' if self.controller_name == 'mppi' else 'mppi')
        self.controller = controllers.make(self.controller_name, self.cfg)
        self.nav.say(f'Đổi bộ điều khiển sang {self.controller.name}.')

    def sense(self):
        lc = self.cfg['lidar']
        origin = self.robot.lidar_origin()
        angles, ranges = self.world.lidar(origin, self.robot.theta, lc['rays'], lc['range_max'],
                                          lc['noise'], self.rng)
        valid = ranges >= lc['range_min']
        self.scan = (origin, angles, ranges)
        hit = valid & (ranges < lc['range_max'] - 0.05)
        self.scan_points = np.c_[origin[0] + np.cos(angles[hit]) * ranges[hit],
                                 origin[1] + np.sin(angles[hit]) * ranges[hit]]
        a, r = angles[valid], ranges[valid]
        self.global_costmap.update(origin, a, r, lc['range_max'])
        self.local_costmap.update(origin, a, r, lc['range_max'], robot_xy=(self.robot.x, self.robot.y))

    def step(self):
        rc = self.cfg['robot']
        self.world.step(self.dt, self.robot.pose, rc['footprint_half_length'], rc['footprint_half_width'])
        if self.time >= self.next_scan:
            self.next_scan = self.time + 1 / self.cfg['lidar']['rate']
            self.sense()
        started = time.perf_counter()
        self.cmd = self.nav.update()
        self.compute_ms = 0.9 * self.compute_ms + 0.1 * (time.perf_counter() - started) * 1000
        for _ in range(5):
            self.robot.step(self.dt / 5, *self.cmd, self.world)
        self.time += self.dt
