import math
import os
from pathlib import Path

import numpy as np
import pytest

from sim import geometry, planner, safety
from sim.config import load
from sim.costmap import INSCRIBED
from sim.simulation import Simulation
from sim.world import World

ROOT = Path(__file__).resolve().parents[1]


def test_ray_cast_box_and_circle():
    angles = np.array([0.0, np.pi / 2, np.pi])
    ranges = geometry.ray_cast((0, 0), angles, [(1, -1, 2, 1)], [(0, 3, 0.5)], 10)
    assert ranges == pytest.approx([1.0, 2.5, 10.0])


def test_footprint_collision():
    world = World.empty_room(4, 3)
    assert not world.collides((2, 1.5, 0.3), 0.12, 0.10)
    assert world.collides((0.12, 1.5, 0.0), 0.12, 0.10)
    world.add({'type': 'cylinder', 'x': 2.2, 'y': 1.5, 'r': 0.1})
    assert world.collides((2, 1.5, 0.0), 0.12, 0.10)


def test_planner_goes_around_wall():
    world = World.empty_room(5, 4)
    world.add({'type': 'box', 'x0': 2.4, 'y0': 0, 'x1': 2.6, 'y1': 3.0, 'in_map': True, 'wall': True})
    sim = Simulation(world, load())
    path = planner.plan(sim.global_costmap, (1, 1), (4, 1))
    assert path is not None and path[:, 1].max() > 3.0      # vòng qua đầu tường
    assert (sim.global_costmap.cost_at(path[1:-1]) < INSCRIBED).all()
    assert planner.plan(sim.global_costmap, (1, 1), (2.5, 1)) is None   # đích trong tường


def test_collision_monitor_slows_before_obstacle():
    points = np.array([[0.20, 0.0]])          # cách mũi xe 8 cm
    scale, ttc = safety.approach_scale(0.14, 0, points, 0.12, 0.10, 1.0, 2.0)
    assert 0 <= scale < 1 and ttc == pytest.approx(0.6, abs=0.06)
    assert safety.approach_scale(-0.05, 0, points, 0.12, 0.10, 1.0, 2.0)[0] == 1.0


def run(sim, limit):
    while sim.time < limit and sim.nav.state not in ('done', 'paused'):
        sim.step()


@pytest.mark.parametrize('controller', ['mppi', 'rpp'])
def test_reaches_goal_in_empty_room(controller):
    world = World.empty_room(6, 4)
    world.start = [1, 1, 0]
    sim = Simulation(world, load(), controller)
    sim.nav.waypoints = [(4.5, 3.0)]
    sim.nav.start_round()
    run(sim, 150)
    assert sim.nav.state == 'done' and sim.robot.bumps == 0
    assert math.hypot(sim.robot.x - 4.5, sim.robot.y - 3.0) < 0.1      # dừng tại điểm cuối, không về HOME


def test_avoids_unknown_box_dropped_on_path():
    world = World.empty_room(6, 3)
    world.start = [0.8, 1.5, 0]
    sim = Simulation(world, load(), 'mppi')
    sim.nav.waypoints = [(5.0, 1.5)]
    sim.nav.start_round()
    for _ in range(40):
        sim.step()
    world.add({'type': 'box', 'x0': 2.6, 'y0': 1.1, 'x1': 3.0, 'y1': 1.9, 'in_map': False})
    while sim.time < 120 and sim.nav.stats['legs_ok'] == 0:
        sim.step()
    assert sim.nav.stats['legs_ok'] == 1 and sim.robot.bumps == 0


def test_blocked_goal_retries_then_succeeds():
    world = World.empty_room(5, 3)
    world.start = [0.8, 1.5, 0]
    sim = Simulation(world, load(), 'rpp')
    sim.nav.waypoints = [(4.0, 1.5)]
    sim.nav.start_round()
    world.add({'type': 'cylinder', 'x': 4.0, 'y': 1.5, 'r': 0.25})     # có người/vật đứng trên đích
    while sim.time < 60:
        sim.step()
    assert sim.nav.stats['recoveries'] > 0 and sim.nav.state != 'done'
    world.remove_at(4.0, 1.5)                                          # vật đi khỏi
    run(sim, 400)
    assert sim.nav.state == 'done'


def test_full_scenario_with_people():
    sim = Simulation(World.load(ROOT / 'worlds' / 'phong_khach.json'), load(), 'mppi')
    sim.nav.waypoints = [(6.3, 1.6), (6.3, 4.3), (1.2, 3.0)]
    sim.nav.start_round()
    run(sim, 500)
    assert sim.nav.state == 'done' and sim.robot.bumps == 0


def test_world_roundtrip(tmp_path):
    world = World.load(ROOT / 'worlds' / 'phong_khach.json')
    world.add({'type': 'person', 'a': [1, 1], 'b': [2, 2]})
    world.save(tmp_path / 'w.json')
    again = World.load(tmp_path / 'w.json')
    assert len(again.objects) == len(world.objects)
    assert all(not k.startswith('_') for o in again.to_dict()['objects'] for k in o)


def test_ui_edit_with_mouse(tmp_path):
    os.environ['SDL_VIDEODRIVER'] = 'dummy'
    import pygame
    from sim import app as app_module
    pygame.init()
    screen = pygame.display.set_mode(app_module.WINDOW)
    app = app_module.App(pygame, ROOT / 'worlds' / 'phong_khach.json', 'rpp')
    count = len(app.sim.world.objects)

    def click(button, xy, up=False):
        kind = pygame.MOUSEBUTTONUP if up else pygame.MOUSEBUTTONDOWN
        app.handle(pygame.event.Event(kind, button=button, pos=app.px(*xy)))

    app.mode = 1                                    # vẽ hộp
    click(1, (1.0, 1.0)); click(1, (1.5, 1.4), up=True)
    assert len(app.sim.world.objects) == count + 1
    click(3, (1.2, 1.2))                            # chuột phải xoá
    assert len(app.sim.world.objects) == count
    app.mode = 3                                    # người: A rồi B
    click(1, (1.0, 1.0)); click(1, (2.0, 1.0))
    assert app.sim.world.objects[-1]['type'] == 'person'
    app.mode = 0
    click(1, (2.0, 3.0))
    assert app.sim.nav.waypoints == [pytest.approx((2.0, 3.0), abs=0.01)]
    app.handle(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE, mod=0))
    assert app.sim.nav.state == 'active'
    for key in (pygame.K_m, pygame.K_k, pygame.K_k, pygame.K_l, pygame.K_t, pygame.K_g):
        app.handle(pygame.event.Event(pygame.KEYDOWN, key=key, mod=0))
    app.tick(0.5)
    app.draw(screen)
    assert app.sim.controller.name == 'MPPI'
    pygame.quit()
