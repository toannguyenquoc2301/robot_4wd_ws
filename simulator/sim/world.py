"""Thế giới mô phỏng: tường, vật cản tĩnh (hộp, trụ) và người di chuyển."""

import copy
import json
import math

import numpy as np

from . import geometry


class World:
    """Mỗi vật là một dict:
    {"type": "box", "x0", "y0", "x1", "y1", "in_map": bool, "wall": bool}
    {"type": "cylinder", "x", "y", "r", "in_map": bool}
    {"type": "person", "a": [x, y], "b": [x, y], "r", "speed"}   # đi qua lại giữa a và b

    in_map = True: vật đã có trong bản đồ lúc quét SLAM (robot biết trước).
    in_map = False: vật mới xuất hiện, robot chỉ thấy qua lidar.
    """

    def __init__(self, data):
        self.width = float(data['width'])
        self.height = float(data['height'])
        self.start = list(data.get('start', [0.5, 0.5, 0.0]))
        self.objects = [dict(o) for o in data.get('objects', [])]
        self.time = 0.0
        for obj in self.objects:
            self._init(obj)

    # ---------- lưu / nạp ----------
    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as handle:
            return cls(json.load(handle))

    def to_dict(self):
        keep = []
        for obj in self.objects:
            keep.append({k: v for k, v in obj.items() if not k.startswith('_')})
        return {'width': self.width, 'height': self.height, 'start': self.start, 'objects': keep}

    def save(self, path):
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(self.to_dict(), handle, ensure_ascii=False, indent=1)

    def copy(self):
        return World(copy.deepcopy(self.to_dict()))

    @classmethod
    def empty_room(cls, width=7.0, height=5.0, wall=0.08):
        w = wall
        objects = [
            {'type': 'box', 'x0': 0, 'y0': 0, 'x1': width, 'y1': w, 'in_map': True, 'wall': True},
            {'type': 'box', 'x0': 0, 'y0': height - w, 'x1': width, 'y1': height, 'in_map': True, 'wall': True},
            {'type': 'box', 'x0': 0, 'y0': 0, 'x1': w, 'y1': height, 'in_map': True, 'wall': True},
            {'type': 'box', 'x0': width - w, 'y0': 0, 'x1': width, 'y1': height, 'in_map': True, 'wall': True},
        ]
        return cls({'width': width, 'height': height, 'start': [0.6, 0.6, 0.0], 'objects': objects})

    # ---------- chỉnh sửa ----------
    def _init(self, obj):
        if obj['type'] == 'person':
            obj.setdefault('r', 0.17)
            obj.setdefault('speed', 0.35)
            obj['_s'] = 0.0          # vị trí trên đoạn a-b, 0..1
            obj['_dir'] = 1.0
            obj['_pos'] = list(obj['a'])
        obj.setdefault('in_map', obj['type'] != 'person' and obj.get('wall', False))
        return obj

    def add(self, obj):
        self.objects.append(self._init(dict(obj)))

    def remove_at(self, x, y, include_walls=False):
        """Xoá vật trên cùng nằm dưới con trỏ. Trả về True nếu xoá được."""
        for index in range(len(self.objects) - 1, -1, -1):
            obj = self.objects[index]
            if obj.get('wall') and not include_walls:
                continue
            if self.contains(obj, x, y, margin=0.04):
                del self.objects[index]
                return True
        return False

    def object_at(self, x, y):
        for obj in reversed(self.objects):
            if self.contains(obj, x, y, margin=0.04):
                return obj
        return None

    @staticmethod
    def contains(obj, x, y, margin=0.0):
        if obj['type'] == 'box':
            return (min(obj['x0'], obj['x1']) - margin <= x <= max(obj['x0'], obj['x1']) + margin
                    and min(obj['y0'], obj['y1']) - margin <= y <= max(obj['y0'], obj['y1']) + margin)
        cx, cy = (obj['x'], obj['y']) if obj['type'] == 'cylinder' else obj['_pos']
        return math.hypot(x - cx, y - cy) <= obj['r'] + margin

    # ---------- truy vấn hình học ----------
    @staticmethod
    def _box(obj):
        return (min(obj['x0'], obj['x1']), min(obj['y0'], obj['y1']),
                max(obj['x0'], obj['x1']), max(obj['y0'], obj['y1']))

    def boxes(self, known_only=False):
        out = [self._box(o) for o in self.objects
               if o['type'] == 'box' and (o['in_map'] or not known_only)]
        return np.array(out, float).reshape(-1, 4)

    def circles(self, known_only=False):
        out = []
        for o in self.objects:
            if o['type'] == 'cylinder' and (o['in_map'] or not known_only):
                out.append((o['x'], o['y'], o['r']))
            elif o['type'] == 'person' and not known_only:
                out.append((*o['_pos'], o['r']))
        return np.array(out, float).reshape(-1, 3)

    def collides(self, pose, half_length, half_width):
        corners = geometry.to_world(pose, geometry.rect_corners(half_length, half_width))
        for box in self.boxes():
            if geometry.obb_hits_aabb(corners, box):
                return True
        for cx, cy, r in self.circles():
            if geometry.obb_hits_circle(pose, half_length, half_width, (cx, cy), r):
                return True
        return False

    def lidar(self, origin, heading, rays, range_max, noise, rng):
        angles = heading + np.linspace(-np.pi, np.pi, rays, endpoint=False)
        ranges = geometry.ray_cast(origin, angles, self.boxes(), self.circles(), range_max)
        if noise > 0:
            ranges = ranges + rng.normal(0, noise, ranges.shape)
        return angles, np.clip(ranges, 0, range_max)

    # ---------- động ----------
    def step(self, dt, robot_pose=None, half_length=0.12, half_width=0.10):
        """Người đi qua lại. Nếu bước tiếp theo đè lên robot thì đứng chờ (như người thật)."""
        self.time += dt
        for obj in self.objects:
            if obj['type'] != 'person':
                continue
            a, b = np.array(obj['a'], float), np.array(obj['b'], float)
            length = float(np.hypot(*(b - a)))
            if length < 1e-6:
                continue
            s = obj['_s'] + obj['_dir'] * obj['speed'] * dt / length
            if s > 1 or s < 0:
                obj['_dir'] *= -1
                s = min(max(s, 0.0), 1.0)
            pos = a + (b - a) * s
            current = np.array(obj['_pos'])
            closer = robot_pose is not None and (
                np.hypot(*(pos - robot_pose[:2])) < np.hypot(*(current - robot_pose[:2])))
            if closer and geometry.obb_hits_circle(
                    robot_pose, half_length + .03, half_width + .03, pos, obj['r']):
                obj['_blocked'] = obj.get('_blocked', 0.0) + dt
                if obj['_blocked'] > obj.get('patience', 3.0):     # đứng chờ 3 s rồi quay lại
                    obj['_dir'] *= -1
                    obj['_blocked'] = 0.0
                continue
            obj['_blocked'] = 0.0
            obj['_s'] = s
            obj['_pos'] = [float(pos[0]), float(pos[1])]
