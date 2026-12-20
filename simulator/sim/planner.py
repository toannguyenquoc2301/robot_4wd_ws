"""Planner A* 8 hướng trên global costmap, giống NavFn (use_astar: true)."""

import heapq
import math

import numpy as np

from .costmap import INSCRIBED

NEUTRAL = 50.0       # NavFn: chi phí ô trống
FACTOR = 0.8         # NavFn: hệ số cộng costmap
STEPS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def plan(costmap, start_xy, goal_xy):
    """Trả về mảng (N, 2) toạ độ đường đi, hoặc None nếu không tới được."""
    cost = costmap.cost
    ny, nx = cost.shape
    sr, sc = costmap.cell(np.asarray(start_xy))
    gr, gc = costmap.cell(np.asarray(goal_xy))
    sr, sc, gr, gc = int(sr), int(sc), int(gr), int(gc)
    if not (0 <= gr < ny and 0 <= gc < nx) or cost[gr, gc] >= INSCRIBED:
        return None
    if not (0 <= sr < ny and 0 <= sc < nx):
        return None
    step_cost = NEUTRAL + FACTOR * cost
    blocked = cost >= INSCRIBED
    # Robot đang nép sát vật cản: cho phép rời khỏi vùng inscribed quanh chỗ đứng (không qua ô LETHAL).
    escape = int(round(0.15 / costmap.res))
    r0, r1, c0, c1 = max(sr - escape, 0), sr + escape + 1, max(sc - escape, 0), sc + escape + 1
    blocked = blocked.copy()
    blocked[r0:r1, c0:c1] &= cost[r0:r1, c0:c1] >= 254
    g = np.full(cost.shape, np.inf)
    parent = np.full(cost.shape + (2,), -1, int)
    g[sr, sc] = 0.0
    heap = [(0.0, sr, sc)]
    while heap:
        _, r, c = heapq.heappop(heap)
        if r == gr and c == gc:
            break
        base = g[r, c]
        for dr, dc, d in STEPS:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < ny and 0 <= cc < nx) or blocked[rr, cc]:
                continue
            if dr and dc and (blocked[r, cc] or blocked[rr, c]):
                continue        # không cắt góc qua ô cấm
            ng = base + d * step_cost[rr, cc]
            if ng < g[rr, cc]:
                g[rr, cc] = ng
                parent[rr, cc] = (r, c)
                h = NEUTRAL * math.hypot(gr - rr, gc - cc)
                heapq.heappush(heap, (ng + h, rr, cc))
    if not np.isfinite(g[gr, gc]):
        return None
    cells = [(gr, gc)]
    while cells[-1] != (sr, sc):
        cells.append(tuple(parent[cells[-1]]))
    cells.reverse()
    path = costmap.world_xy([r for r, _ in cells], [c for _, c in cells])
    path[0] = start_xy
    path[-1] = goal_xy
    return smooth(path)


def smooth(path, iterations=30, weight_data=0.5, weight_smooth=0.3):
    """Làm mượt nhẹ đường bậc thang của lưới (giữ hai đầu)."""
    if len(path) < 3:
        return path
    out = path.copy()
    for _ in range(iterations):
        out[1:-1] += weight_data * (path[1:-1] - out[1:-1]) + \
            weight_smooth * (out[:-2] + out[2:] - 2 * out[1:-1])
    return out
