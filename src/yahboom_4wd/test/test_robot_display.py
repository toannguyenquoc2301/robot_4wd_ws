from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from yahboom_4wd.robot_model import robot_urdf

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_robot_geometry_and_views():
    hw = yaml.safe_load((CONFIG/'hardware.yaml').read_text())
    root = ET.fromstring(robot_urdf(hw))
    assert root.find("link[@name='base_link']") is not None
    assert root.find("link[@name='laser']") is None
    wheels = [v for v in root.iter('visual') if v.get('name').startswith('wheel_')]
    assert len(wheels) == 4
    assert all(float(w.find('geometry/cylinder').get('radius')) == .03 for w in wheels)
    for mode in ('navigation', 'mapping'):
        ui = yaml.safe_load((CONFIG/(mode+'.rviz')).read_text())['Visualization Manager']
        assert any(d['Class'].endswith('/RobotModel') and d['Enabled'] and
                   d['Description Topic']['Value'] == '/robot_description'
                   for d in ui['Displays'])


def test_costmaps_accept_laser_plane():
    hw = yaml.safe_load((CONFIG/'hardware.yaml').read_text())
    cfg = yaml.safe_load((CONFIG/'nav2.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        scan = cfg[name][name]['ros__parameters']['obstacle_layer']['scan']
        assert scan['marking'] and scan['clearing']
        assert scan['min_obstacle_height'] < hw['lidar_pose'][2] < scan['max_obstacle_height']
        assert scan['obstacle_min_range'] <= .15
    assert cfg['collision_monitor']['ros__parameters']['FootprintApproach']['enabled']


def test_model_is_smaller_than_safety_footprint():
    hw = yaml.safe_load((CONFIG/'hardware.yaml').read_text())
    root = ET.fromstring(robot_urdf(hw))
    base = next(v for v in root.iter('visual') if v.get('name') == 'base')
    length = float(base.find('geometry/box').get('size').split()[0])
    xs = [p[0] for p in hw['footprint']]
    assert abs((max(xs) - min(xs)) - length - .035) < 1e-9
    wheels = [v for v in root.iter('visual') if v.get('name').startswith('wheel_')]
    outer = max(abs(float(w.find('origin').get('xyz').split()[1])) + float(
        w.find('geometry/cylinder').get('length')) / 2 for w in wheels)
    ys = [p[1] for p in hw['footprint']]
    assert outer <= max(ys) - .035 / 2 + 1e-9
    assert len(wheels) == 4
