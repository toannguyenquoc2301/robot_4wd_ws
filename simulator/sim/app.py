"""Cửa sổ mô phỏng (pygame). Chạy: python -m sim   hoặc F5 trong VS Code."""

import argparse
import math
import os
from pathlib import Path
import time

import numpy as np

from .config import CONFIG, ROOT, load
from .simulation import Simulation
from .world import World

WINDOW = (1320, 800)
PANEL = 360
MAP_W = WINDOW[0] - PANEL

MODES = [
    ('1', 'Điểm đích', 'Click: thêm điểm. Chuột phải: xoá điểm gần nhất.'),
    ('2', 'Hộp mới', 'Kéo chuột để vẽ hộp (robot chưa biết trước).'),
    ('3', 'Trụ tròn', 'Click: đặt trụ. Lăn chuột: đổi bán kính.'),
    ('4', 'Người đi lại', 'Click điểm A rồi điểm B. Lăn chuột: đổi tốc độ.'),
    ('5', 'Tường', 'Kéo chuột để vẽ tường (có sẵn trong bản đồ).'),
    ('6', 'Đặt robot', 'Click: vị trí, kéo: hướng.'),
]
KEYS = [
    ('Space', 'Bắt đầu lượt / thử lại'), ('C', 'Huỷ lượt, xoá điểm'),
    ('M', 'Đổi MPPI / RPP'), ('G', 'Bật/tắt collision monitor'),
    ('K', 'Costmap: tắt/global/local'), ('L', 'Lidar'), ('T', 'Quỹ đạo MPPI'),
    ('B', 'Vật dưới chuột: vào/ra bản đồ'), ('Chuột phải', 'Xoá vật (Shift: cả tường)'),
    ('S / O', 'Lưu / mở worlds/cua_toi.json'), ('N', 'Phòng trống mới'),
    ('F5', 'Nạp lại config/robot.yaml'), ('P', 'Tạm dừng'), ('+ / -', 'Tốc độ mô phỏng'),
]

C = {
    'bg': (24, 26, 30), 'floor': (236, 236, 232), 'grid': (215, 215, 210), 'wall': (55, 58, 64),
    'known': (120, 130, 150), 'unknown': (230, 130, 40), 'person': (40, 110, 220),
    'path': (0, 170, 220), 'optimal': (20, 190, 70), 'sample': (150, 150, 150), 'lidar': (230, 0, 200),
    'waypoint': (240, 190, 0), 'home': (210, 40, 40), 'panel': (32, 34, 40), 'text': (225, 228, 235),
    'muted': (150, 155, 165), 'accent': (255, 170, 40), 'ok': (90, 210, 120), 'warn': (255, 120, 90),
    'body': (108, 112, 120), 'wheel': (20, 20, 22), 'robot_fp': (40, 200, 90),
}
STATE_TEXT = {'idle': 'Chờ lệnh', 'active': 'Đang chạy', 'recovery': 'Hồi phục',
              'retry_wait': 'Chờ thử lại', 'paused': 'Tạm dừng (kẹt)', 'done': 'Hoàn thành'}


def font(pygame, size, bold=False):
    return pygame.font.SysFont('segoeui,arial,tahoma,dejavusans,liberationsans', size, bold=bold)


class App:
    def __init__(self, pygame, world_path, controller=None, headless=False):
        self.pg = pygame
        self.world_path = Path(world_path)
        self.cfg = load()
        self.sim = Simulation(World.load(self.world_path), self.cfg, controller)
        self.mode = 0
        self.cyl_radius = 0.12
        self.person_speed = 0.3
        self.show_cost = 1
        self.show_lidar = True
        self.show_traj = True
        self.paused = False
        self.speed = 1.0
        self.drag = None
        self.person_a = None
        self.flash = ''
        self.flash_until = 0.0
        self.font = font(pygame, 15)
        self.small = font(pygame, 13)
        self.big = font(pygame, 19, bold=True)
        self.layout()

    # ---------- toạ độ ----------
    def layout(self):
        w = self.sim.world
        self.scale = min((MAP_W - 30) / w.width, (WINDOW[1] - 30) / w.height)
        self.ox = (MAP_W - w.width * self.scale) / 2
        self.oy = (WINDOW[1] + w.height * self.scale) / 2

    def px(self, x, y):
        return (self.ox + x * self.scale, self.oy - y * self.scale)

    def world_xy(self, pos):
        return ((pos[0] - self.ox) / self.scale, (self.oy - pos[1]) / self.scale)

    def note(self, text):
        self.flash, self.flash_until = text, time.monotonic() + 3

    # ---------- sự kiện ----------
    def handle(self, event):
        pg, sim = self.pg, self.sim
        if event.type == pg.KEYDOWN:
            return self.key(event)
        if event.type == pg.MOUSEWHEEL:
            if self.mode == 2:
                self.cyl_radius = float(np.clip(self.cyl_radius + 0.02 * event.y, 0.04, 0.6))
                self.note(f'Bán kính trụ: {self.cyl_radius:.2f} m')
            elif self.mode == 3:
                self.person_speed = float(np.clip(self.person_speed + 0.05 * event.y, 0.05, 1.0))
                self.note(f'Tốc độ người: {self.person_speed:.2f} m/s')
            return True
        if event.type not in (pg.MOUSEBUTTONDOWN, pg.MOUSEBUTTONUP) or event.pos[0] >= MAP_W:
            return True
        x, y = self.world_xy(event.pos)
        inside = 0 <= x <= sim.world.width and 0 <= y <= sim.world.height
        if event.type == pg.MOUSEBUTTONDOWN and event.button == 3:
            self.right_click(x, y)
        elif event.type == pg.MOUSEBUTTONDOWN and event.button == 1 and inside:
            self.left_down(x, y)
        elif event.type == pg.MOUSEBUTTONUP and event.button == 1 and self.drag:
            self.left_up(x, y)
        return True

    def left_down(self, x, y):
        sim = self.sim
        if self.mode == 0:
            sim.nav.waypoints.append((x, y))
            self.note(f'Điểm {len(sim.nav.waypoints)}: ({x:.2f}, {y:.2f})')
        elif self.mode in (1, 4, 5):
            self.drag = (x, y)
        elif self.mode == 2:
            sim.world.add({'type': 'cylinder', 'x': x, 'y': y, 'r': self.cyl_radius, 'in_map': False})
        elif self.mode == 3:
            if self.person_a is None:
                self.person_a = (x, y)
                self.note('Chọn điểm B cho người đi lại.')
            else:
                sim.world.add({'type': 'person', 'a': list(self.person_a), 'b': [x, y],
                               'r': 0.17, 'speed': self.person_speed})
                self.person_a = None

    def left_up(self, x, y):
        sim, (x0, y0) = self.sim, self.drag
        self.drag = None
        if self.mode in (1, 4):
            if abs(x - x0) < 0.04 or abs(y - y0) < 0.04:
                return
            wall = self.mode == 4
            sim.world.add({'type': 'box', 'x0': min(x0, x), 'y0': min(y0, y), 'x1': max(x0, x),
                           'y1': max(y0, y), 'in_map': wall, 'wall': wall})
            if wall:
                sim.map_changed()
        elif self.mode == 5:
            theta = math.atan2(y - y0, x - x0) if math.hypot(x - x0, y - y0) > 0.05 else 0.0
            sim.robot.reset((x0, y0, theta))
            sim.world.start = [x0, y0, theta]
            sim.nav.home = (x0, y0, theta)
            sim.nav.cancel()
            self.note('Đã đặt robot.')

    def right_click(self, x, y):
        sim = self.sim
        if self.mode == 0 and sim.nav.waypoints:
            d = [math.hypot(px - x, py - y) for px, py in sim.nav.waypoints]
            if min(d) < 0.3:
                sim.nav.waypoints.pop(int(np.argmin(d)))
                return
        obj = sim.world.object_at(x, y)
        shift = self.pg.key.get_mods() & self.pg.KMOD_SHIFT
        if sim.world.remove_at(x, y, include_walls=bool(shift)):
            if obj and obj.get('in_map'):
                sim.map_changed()
            self.note('Đã xoá vật.')

    def key(self, event):
        pg, sim, k = self.pg, self.sim, event.key
        if k == pg.K_ESCAPE:
            return False
        digits = [pg.K_1, pg.K_2, pg.K_3, pg.K_4, pg.K_5, pg.K_6]
        pads = [pg.K_KP1, pg.K_KP2, pg.K_KP3, pg.K_KP4, pg.K_KP5, pg.K_KP6]
        if k in digits or k in pads:
            self.mode = (digits + pads).index(k) % 6
            self.drag = self.person_a = None
        elif k == pg.K_SPACE:
            sim.nav.resume() if sim.nav.state == 'paused' else (
                sim.nav.start_round() if sim.nav.state in ('idle', 'done') else None)
        elif k == pg.K_c:
            sim.nav.cancel()
            sim.nav.waypoints.clear()
        elif k == pg.K_m:
            sim.switch_controller()
        elif k == pg.K_g:
            cm = sim.cfg['collision_monitor']
            cm['enabled'] = not cm['enabled']
            self.note(f'Collision monitor: {"BẬT" if cm["enabled"] else "TẮT"}')
        elif k == pg.K_k:
            self.show_cost = (self.show_cost + 1) % 3
        elif k == pg.K_l:
            self.show_lidar = not self.show_lidar
        elif k == pg.K_t:
            self.show_traj = not self.show_traj
        elif k == pg.K_b:
            mx, my = self.world_xy(pg.mouse.get_pos())
            obj = sim.world.object_at(mx, my)
            if obj and obj['type'] != 'person' and not obj.get('wall'):
                obj['in_map'] = not obj['in_map']
                sim.map_changed()
                self.note('Vật đã ' + ('vào bản đồ (robot biết trước).' if obj['in_map']
                                       else 'ra khỏi bản đồ (chỉ thấy qua lidar).'))
        elif k == pg.K_s:
            path = ROOT / 'worlds' / 'cua_toi.json'
            sim.world.save(path)
            self.note(f'Đã lưu {path.name}')
        elif k == pg.K_o:
            path = ROOT / 'worlds' / 'cua_toi.json'
            if path.exists():
                self.load_world(World.load(path))
                self.note(f'Đã mở {path.name}')
            else:
                self.note('Chưa có worlds/cua_toi.json (bấm S để lưu trước).')
        elif k == pg.K_n:
            self.load_world(World.empty_room())
        elif k == pg.K_F5:
            self.cfg = load()
            controller = self.sim.controller_name
            self.load_world(self.sim.world, controller)
            self.note('Đã nạp lại config/robot.yaml')
        elif k == pg.K_p:
            self.paused = not self.paused
        elif k in (pg.K_PLUS, pg.K_EQUALS, pg.K_KP_PLUS):
            self.speed = min(self.speed * 2, 16)
        elif k in (pg.K_MINUS, pg.K_KP_MINUS):
            self.speed = max(self.speed / 2, 0.25)
        return True

    def load_world(self, world, controller=None):
        waypoints = list(self.sim.nav.waypoints)
        self.sim = Simulation(world, self.cfg, controller or self.sim.controller_name)
        self.sim.nav.waypoints = waypoints
        self.layout()

    # ---------- vẽ ----------
    def draw(self, screen):
        pg, sim = self.pg, self.sim
        screen.fill(C['bg'])
        w = sim.world
        x0, y1 = self.px(0, 0)
        x1, y0 = self.px(w.width, w.height)
        pg.draw.rect(screen, C['floor'], (x0, y0, x1 - x0, y1 - y0))
        if self.show_cost:
            self.draw_costmap(screen, sim.global_costmap if self.show_cost == 1 else sim.local_costmap)
        for gx in np.arange(0, w.width + 1e-6, 1.0):
            pg.draw.line(screen, C['grid'], self.px(gx, 0), self.px(gx, w.height))
        for gy in np.arange(0, w.height + 1e-6, 1.0):
            pg.draw.line(screen, C['grid'], self.px(0, gy), self.px(w.width, gy))
        self.draw_objects(screen)
        if self.show_lidar and sim.scan_points is not None:
            for x, y in sim.scan_points[::2]:
                pg.draw.circle(screen, C['lidar'], self.px(x, y), 2)
        if self.show_traj:
            ctrl = sim.controller
            if ctrl.samples is not None and sim.nav.state == 'active':
                for traj in ctrl.samples[::2]:
                    pg.draw.lines(screen, C['sample'], False, [self.px(*p) for p in traj[::3]], 1)
        if sim.nav.path is not None and len(sim.nav.path) > 1:
            pg.draw.lines(screen, C['path'], False, [self.px(*p) for p in sim.nav.path], 3)
        if self.show_traj and sim.controller.optimal is not None and sim.nav.state == 'active':
            pts = [self.px(*p) for p in sim.controller.optimal]
            if len(pts) > 1:
                pg.draw.lines(screen, C['optimal'], False, pts, 3)
        self.draw_goals(screen)
        self.draw_robot(screen)
        self.draw_preview(screen)
        self.draw_panel(screen)

    def draw_costmap(self, screen, costmap):
        pg = self.pg
        cost = costmap.cost
        rgba = np.zeros(cost.shape + (4,), np.uint8)
        inflated = (cost > 0) & (cost < 253)
        rgba[inflated] = (60, 120, 255, 0)
        rgba[..., 3][inflated] = (cost[inflated] / 252 * 120).astype(np.uint8)
        rgba[cost == 253] = (150, 60, 220, 150)
        rgba[cost >= 254] = (200, 30, 120, 200)
        surf = pg.image.frombuffer(np.ascontiguousarray(rgba[::-1]).tobytes(), (cost.shape[1], cost.shape[0]), 'RGBA')
        size = (int(cost.shape[1] * costmap.res * self.scale), int(cost.shape[0] * costmap.res * self.scale))
        top_left = self.px(0, cost.shape[0] * costmap.res)
        screen.blit(pg.transform.scale(surf, size), top_left)

    def draw_objects(self, screen):
        pg = self.pg
        for obj in self.sim.world.objects:
            if obj['type'] == 'box':
                x0, y0, x1, y1 = self.sim.world._box(obj)
                a, b = self.px(x0, y1), self.px(x1, y0)
                color = C['wall'] if obj.get('wall') else (C['known'] if obj['in_map'] else C['unknown'])
                pg.draw.rect(screen, color, (a[0], a[1], b[0] - a[0] + 1, b[1] - a[1] + 1))
            elif obj['type'] == 'cylinder':
                color = C['known'] if obj['in_map'] else C['unknown']
                pg.draw.circle(screen, color, self.px(obj['x'], obj['y']), obj['r'] * self.scale)
            else:
                a, b = self.px(*obj['a']), self.px(*obj['b'])
                self.dashed(screen, C['person'], a, b)
                centre = self.px(*obj['_pos'])
                pg.draw.circle(screen, C['person'], centre, obj['r'] * self.scale)
                pg.draw.circle(screen, (255, 255, 255), centre, obj['r'] * self.scale, 2)

    def dashed(self, screen, color, a, b, dash=8):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        for i in range(0, int(length), dash * 2):
            s, e = i / max(length, 1), min(i + dash, length) / max(length, 1)
            self.pg.draw.line(screen, color, (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s),
                              (a[0] + (b[0] - a[0]) * e, a[1] + (b[1] - a[1]) * e), 1)

    def draw_goals(self, screen):
        pg, nav = self.pg, self.sim.nav
        for i, (x, y) in enumerate(nav.waypoints):
            p = self.px(x, y)
            pg.draw.circle(screen, C['waypoint'], p, 9)
            pg.draw.circle(screen, (0, 0, 0), p, 9, 1)
            label = self.small.render(str(i + 1), True, (0, 0, 0))
            screen.blit(label, label.get_rect(center=p))
        if nav.goal is not None and nav.state != 'idle':
            gx, gy, gyaw = nav.goal[:3]
            g = self.px(gx, gy)
            pg.draw.circle(screen, C['optimal'], g, 14, 2)

    def draw_robot(self, screen):
        pg, sim = self.pg, self.sim
        rc = sim.cfg['robot']
        pose = sim.robot.pose
        from .geometry import rect_corners, to_world
        hl, hw = rc['footprint_half_length'], rc['footprint_half_width']
        fp_color = C['robot_fp'] if sim.nav.scale >= 0.999 else C['warn']
        body = to_world(pose, rect_corners(rc['body_length'] / 2, rc['body_width'] / 2))
        pg.draw.polygon(screen, C['body'], [self.px(*p) for p in body])
        r, ww = rc['wheel_diameter'] / 2, rc['wheel_width'] / 2
        for sx in (1, -1):
            for sy in (1, -1):
                cx, cy = sx * rc['wheelbase'] / 2, sy * rc['wheel_track'] / 2
                wheel = to_world(pose, rect_corners(r, ww) + (cx, cy))
                pg.draw.polygon(screen, C['wheel'], [self.px(*p) for p in wheel])
                for k in (-0.6, 0, 0.6):    # vạch con lăn mecanum
                    seg = to_world(pose, np.array([[cx + k * r - sx * sy * ww * .8, cy - ww * .8],
                                                   [cx + k * r + sx * sy * ww * .8, cy + ww * .8]]))
                    pg.draw.line(screen, (90, 90, 95), self.px(*seg[0]), self.px(*seg[1]), 1)
        pg.draw.polygon(screen, fp_color, [self.px(*p) for p in to_world(pose, rect_corners(hl, hw))], 2)
        lx, ly = sim.robot.lidar_origin()
        pg.draw.circle(screen, (15, 15, 18), self.px(lx, ly), 0.028 * self.scale)
        nose = to_world(pose, np.array([[0.0, 0], [hl + 0.06, 0]]))
        pg.draw.line(screen, C['accent'], self.px(*nose[0]), self.px(*nose[1]), 3)

    def draw_preview(self, screen):
        pg = self.pg
        mouse = pg.mouse.get_pos()
        if mouse[0] >= MAP_W:
            return
        mx, my = self.world_xy(mouse)
        if self.drag and self.mode in (1, 4):
            a, b = self.px(*self.drag), mouse
            rect = pg.Rect(min(a[0], b[0]), min(a[1], b[1]), abs(b[0] - a[0]), abs(b[1] - a[1]))
            pg.draw.rect(screen, C['wall'] if self.mode == 4 else C['unknown'], rect, 2)
        elif self.drag and self.mode == 5:
            pg.draw.line(screen, C['accent'], self.px(*self.drag), mouse, 2)
        elif self.mode == 2:
            pg.draw.circle(screen, C['unknown'], mouse, self.cyl_radius * self.scale, 1)
        elif self.mode == 3 and self.person_a is not None:
            self.dashed(screen, C['person'], self.px(*self.person_a), mouse)
        label = self.small.render(f'({mx:.2f}, {my:.2f}) m', True, C['muted'])
        screen.blit(label, (10, WINDOW[1] - 22))

    def text(self, screen, text, pos, color=None, fnt=None):
        surf = (fnt or self.font).render(text, True, color or C['text'])
        screen.blit(surf, pos)
        return pos[1] + surf.get_height() + 2

    def wrap(self, text, width, fnt):
        words, lines, line = text.split(), [], ''
        for word in words:
            trial = f'{line} {word}'.strip()
            if fnt.size(trial)[0] > width and line:
                lines.append(line)
                line = word
            else:
                line = trial
        return lines + ([line] if line else [])

    def draw_panel(self, screen):
        pg, sim, nav = self.pg, self.sim, self.sim.nav
        x = MAP_W + 14
        pg.draw.rect(screen, C['panel'], (MAP_W, 0, PANEL, WINDOW[1]))
        y = self.text(screen, 'Yahboom 4WD – mô phỏng Nav2', (x, 10), C['accent'], self.big) + 4
        state_color = {'active': C['ok'], 'recovery': C['accent'], 'retry_wait': C['accent'],
                       'paused': C['warn']}.get(nav.state, C['text'])
        y = self.text(screen, f'Trạng thái: {STATE_TEXT[nav.state]}', (x, y), state_color)
        legs = len(nav.legs)
        y = self.text(screen, f'Bộ điều khiển: {sim.controller.name}   còn {legs} chặng', (x, y))
        y = self.text(screen, f'v = {sim.robot.v:+.3f} m/s   ω = {sim.robot.w:+.2f} rad/s', (x, y))
        cm = sim.cfg['collision_monitor']['enabled']
        y = self.text(screen, f'Collision monitor: {"BẬT" if cm else "TẮT"}   hệ số {nav.scale:.2f}', (x, y),
                      C['text'] if nav.scale >= .999 else C['warn'])
        y = self.text(screen, f't = {sim.time:6.1f} s   x{self.speed:g}{"  (DỪNG)" if self.paused else ""}'
                              f'   tính {sim.compute_ms:4.1f} ms', (x, y))
        st = nav.stats
        y = self.text(screen, f'Va chạm: {sim.robot.bumps}   hồi phục: {st["recoveries"]}   '
                              f'tự thử lại: {st["auto_retries"]}', (x, y),
                      C['warn'] if sim.robot.bumps else C['text'])
        view = ['tắt', 'global', 'local'][self.show_cost]
        y = self.text(screen, f'Costmap: {view}   lidar: {"bật" if self.show_lidar else "tắt"}', (x, y), C['muted'])
        y += 8
        for i, (key, name, hint) in enumerate(MODES):
            active = i == self.mode
            y = self.text(screen, f'[{key}] {name}', (x, y), C['accent'] if active else C['text'], self.small)
            if active:
                for line in self.wrap(hint, PANEL - 40, self.small):
                    y = self.text(screen, '     ' + line, (x, y), C['muted'], self.small)
        y += 6
        for key, desc in KEYS:
            self.text(screen, key, (x, y), C['accent'], self.small)
            y = self.text(screen, desc, (x + 86, y), C['muted'], self.small)
        y += 6
        for entry in list(nav.log)[-7:]:
            for line in self.wrap(entry, PANEL - 28, self.small):
                if y > WINDOW[1] - 20:
                    break
                y = self.text(screen, line, (x, y), C['text'], self.small)
        if self.flash and time.monotonic() < self.flash_until:
            surf = self.font.render(self.flash, True, (0, 0, 0))
            box = surf.get_rect(midtop=(MAP_W / 2, 8)).inflate(16, 8)
            pg.draw.rect(screen, C['accent'], box, border_radius=6)
            screen.blit(surf, surf.get_rect(center=box.center))

    # ---------- vòng lặp ----------
    def tick(self, seconds):
        if self.paused:
            return
        steps = int(round(seconds * self.speed / self.sim.dt))
        budget = time.perf_counter() + 0.08
        for _ in range(max(steps, 1)):
            self.sim.step()
            if time.perf_counter() > budget:
                break


def main():
    parser = argparse.ArgumentParser(description='Mô phỏng 2D robot Yahboom 4WD.')
    parser.add_argument('--world', default=str(ROOT / 'worlds' / 'phong_khach.json'))
    parser.add_argument('--controller', choices=['mppi', 'rpp'])
    parser.add_argument('--shot', help='Chạy không cửa sổ rồi lưu ảnh PNG (để kiểm tra)')
    parser.add_argument('--waypoints', default='', help='"x,y;x,y" bắt đầu lượt ngay')
    parser.add_argument('--time', type=float, default=60.0, help='Số giây mô phỏng khi dùng --shot')
    args = parser.parse_args()
    if args.shot:
        os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
    import pygame
    pygame.init()
    pygame.display.set_caption('Yahboom 4WD – mô phỏng (config: ' + CONFIG.name + ')')
    screen = pygame.display.set_mode(WINDOW)
    app = App(pygame, args.world, args.controller)
    if args.waypoints:
        app.sim.nav.waypoints = [tuple(map(float, p.split(','))) for p in args.waypoints.split(';')]
        app.sim.nav.start_round()
    if args.shot:
        while app.sim.time < args.time and app.sim.nav.state not in ('done', 'paused'):
            app.sim.step()
        app.draw(screen)
        pygame.image.save(screen, args.shot)
        print(f'state={app.sim.nav.state} t={app.sim.time:.1f} bumps={app.sim.robot.bumps} -> {args.shot}')
        return
    clock = pygame.time.Clock()
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT or not app.handle(event):
                running = False
        app.tick(clock.tick(30) / 1000)
        app.draw(screen)
        pygame.display.flip()
    pygame.quit()


if __name__ == '__main__':
    main()
