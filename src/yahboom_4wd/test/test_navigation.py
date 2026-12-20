import pytest
from types import SimpleNamespace
from collections import deque
from unittest.mock import Mock
from geometry_msgs.msg import PoseStamped
from yahboom_4wd.motion_bridge import MotionBridge
from yahboom_4wd.wheel_speed import WheelSpeed
from yahboom_4wd.workflow import Workflow


def test_slow_turn_and_stop():
    b = SimpleNamespace(cfg=dict(enable_motion=True, closed_loop=True,
                        track_width=.35389, max_linear=.14), calibrated=True,
                        left=[1, 2], right=[3, 4], ready=True, target=(0., .1037),
                        wheel_velocities=[0.] * 4, control_at=None, control_debug=Mock(),
                        speed_controller=WheelSpeed(120, .14, 300., 2000.))
    b.speed_pwm = lambda now: MotionBridge.speed_pwm(b, now)
    for i in range(60):
        now = i * .05
        b.encoder_at = b.feedback_at = b.command_at = now
        pwm = MotionBridge.pwm(b, now)
        assert -120 <= pwm[0] < 0 < pwm[2] <= 120
        assert pwm[0] == pwm[1] == -pwm[2] == -pwm[3]
    assert pwm[2] > 100
    b.target = (0., 0.)
    assert MotionBridge.pwm(b, now) == [0]*4
    assert b.speed_controller.integral == [0.]*4
    b.target = (.14, 0.)
    assert MotionBridge.pwm(b, now+.4) == [0]*4
    b.command_at = now+.6
    assert MotionBridge.pwm(b, now+.6) == [0]*4


def test_route():
    points = [PoseStamped() for _ in range(3)]
    for i, point in enumerate(points):
        point.pose.position.x = float(i)
    w = Mock(joy_active=False, points=deque(points[1:]), home=points[0], generation=3)
    Workflow.confirm(w)
    assert [p.pose.position.x for p in w.round] == [1., 2.]      # chỉ các điểm đã chọn, không về HOME
    assert not w.points and w.phase == 'round'
    w.send_next.assert_called_once_with(3)


def test_pause_retry_preserves_remaining_goals():
    from action_msgs.msg import GoalStatus
    from std_msgs.msg import UInt16
    from evdev import ecodes
    w = Mock(generation=8, phase='round', completed=0, round=deque([1, 2, 0]),
             retries=0, max_retries=0, retry_delay=4.)
    w.fail_round.side_effect = lambda: Workflow.fail_round(w)
    w.leg_failed.side_effect = lambda: Workflow.leg_failed(w)
    future = Mock()
    future.exception.return_value = None
    future.result.return_value.status = GoalStatus.STATUS_SUCCEEDED
    Workflow.goal_done(w, future, 8)
    assert list(w.round) == [2, 0]
    future.result.return_value.status = GoalStatus.STATUS_ABORTED
    Workflow.goal_done(w, future, 8)
    assert w.phase == 'paused' and list(w.round) == [2, 0]
    Workflow.button(w, UInt16(data=ecodes.BTN_X))
    assert w.phase == 'round' and list(w.round) == [2, 0]
    Workflow.goal_done(w, future, 7)
    assert w.phase == 'round' and w.completed == 1


def test_reverse_only_when_idle_and_centered():
    from geometry_msgs.msg import Twist
    w = Mock(phase='navigation', joy_active=False, joy_centered=False)
    reverse = Twist()
    reverse.linear.x = -.14
    Workflow.joystick(w, reverse)
    w.nav_manual.publish.assert_not_called()
    Workflow.joystick(w, Twist())
    Workflow.joystick(w, reverse)
    assert w.nav_manual.publish.call_args.args[0].linear.x == -.07
    Workflow.joystick(w, Twist())
    assert w.nav_manual.publish.call_args.args[0].linear.x == 0.
    w.phase = 'round'
    Workflow.joystick(w, reverse)
    assert w.nav_manual.publish.call_count == 2
    assert all(duty < 0 for duty in WheelSpeed(120, .14, 300., 2000.).update(
        [-.07]*4, [0.]*4, .05))


def test_planning_map_never_smooths_or_changes_walls():
    from nav_msgs.msg import OccupancyGrid
    from yahboom_4wd.map_display import planning_grid
    m = OccupancyGrid()
    m.info.width, m.info.height = 3, 1
    m.info.resolution = .05
    m.info.origin.position.x = -1.2
    m.data = [-1, 100, 0]
    g = planning_grid(m)
    assert list(g.data) == [-1,-1,100,100,0,0]*2
    assert (g.info.height,g.info.width) == (2,6)
    assert m.info.width == 3 and g.info.resolution == m.info.resolution / 2
    assert g.info.origin == m.info.origin


def test_acceleration_limit_and_priority_stop():
    c = WheelSpeed(120, .14, 300., 2000.)
    for i in range(1,7):
        assert c.update([.14]*4, [0.]*4, .05) == [i*20]*4
    assert c.update([0.]*4, [0.]*4, .05) == [0]*4
    assert c.update([-.14]*4, [0.]*4, .05) == [-20]*4


def test_pause_retains_pending_waypoint():
    from evdev import ecodes
    from std_msgs.msg import UInt16
    w = Mock(phase='round', generation=3, round=deque([2, 0]))
    Workflow.button(w, UInt16(data=ecodes.BTN_B))
    w.goal.cancel_goal_async.assert_called_once()
    assert w.phase == 'canceling'
    Workflow.goal_done(w, Mock(), 3)
    assert w.phase == 'paused' and list(w.round) == [2,0]


def test_no_blind_backup_and_turn_can_reach_starting_pwm():
    from pathlib import Path
    import xml.etree.ElementTree as ET
    import yaml
    config = Path(__file__).resolve().parents[1] / 'config'
    for name in ('home','waypoint','reverse'):
        tree = ET.parse(config / (name+'.xml'))
        assert tree.find('.//BackUp') is None
        assert tree.find('.//ComputePathToPose') is not None
    cfg = yaml.safe_load((config/'nav2.yaml').read_text())['controller_server']['ros__parameters']
    target = cfg['FollowPath']['max_angular_accel']/cfg['controller_frequency']*.35389/2
    c = WheelSpeed(120,.14,300.,2000.)
    for i in range(60):
        pwm = c.update([-target,-target,target,target],[0.]*4,.05)
    assert pwm[0] < -110 and pwm[-1] > 110
    assert c.update([0.]*4,[0.]*4,.05)==[0]*4


def test_blocked_leg_retries_same_goal_before_pausing():
    w = Mock(phase='round', completed=1, round=deque([2, 0]), retries=0, max_retries=3,
             retry_delay=4., retry_at=None)
    w.fail_round.side_effect = lambda: Workflow.fail_round(w)
    for attempt in range(1, 4):
        Workflow.leg_failed(w)
        assert w.phase == 'round' and w.retries == attempt and w.retry_at is not None
        assert list(w.round) == [2, 0]
    Workflow.leg_failed(w)
    assert w.phase == 'paused' and w.retry_at is None and list(w.round) == [2, 0]


def test_b_pauses_while_waiting_to_retry():
    from evdev import ecodes
    from std_msgs.msg import UInt16
    w = Mock(phase='round', goal=None, retry_at=123.)
    Workflow.button(w, UInt16(data=ecodes.BTN_B))
    assert w.phase == 'paused' and w.retry_at is None


def test_dynamic_obstacle_navigation_config():
    from pathlib import Path
    import xml.etree.ElementTree as ET
    import yaml
    config = Path(__file__).resolve().parents[1] / 'config'
    nav = yaml.safe_load((config / 'nav2.yaml').read_text())
    server = nav['controller_server']['ros__parameters']
    assert set(server['controller_plugins']) == {'FollowPath', 'FollowPathMPPI', 'ReversePath'}
    rpp = server['FollowPath']
    assert rpp['plugin'].endswith('RegulatedPurePursuitController')
    assert not rpp['use_collision_detection']            # không tự bỏ cuộc khi thấy người
    local = nav['local_costmap']['local_costmap']['ros__parameters']
    assert rpp['inflation_cost_scaling_factor'] == local['inflation_layer']['cost_scaling_factor']
    mppi = server['FollowPathMPPI']
    assert mppi['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert abs(mppi['model_dt'] - 1 / server['controller_frequency']) < 1e-9
    assert local['resolution'] == 0.05 and 'denoise_layer' in local['plugins']
    for name in ('home', 'waypoint', 'reverse'):
        tree = ET.parse(config / (name + '.xml'))
        rate = tree.find('.//RateController')
        assert rate.find('.//ComputePathToPose') is not None and rate.find('.//IsPathValid') is not None
        assert float(tree.find('.//PathExpiringTimer').get('seconds')) >= 2.0   # không đổi đường liên tục
        assert int(tree.getroot()[0][0].get('number_of_retries')) >= 20
        assert tree.find('.//BackUp') is None
    assert ET.parse(config / 'home.xml').find('.//ControllerSelector').get('default_controller') == 'FollowPath'


def test_dpad_drive_ramps_and_stops_on_release():
    from types import SimpleNamespace
    from evdev import ecodes as ec
    from yahboom_4wd.gamepad import Gamepad
    events = []
    device = Mock()
    device.capabilities.return_value = {ec.EV_ABS: [ec.ABS_HAT0X, ec.ABS_HAT0Y]}
    device.absinfo.return_value = SimpleNamespace(value=0)
    device.read.side_effect = lambda: events
    args = SimpleNamespace(input='dpad', linear=.14, angular=.4, reverse_ratio=.5, arc_ratio=.6,
                           linear_accel=.35, angular_accel=1.5)
    pad = Gamepad(device, args)

    def press(code, value):
        events[:] = [SimpleNamespace(type=ec.EV_ABS, code=code, value=value)]
        pad.read(lambda _c: None)

    assert pad.command(0.) == (0., 0.)                 # nhả hết -> mở khoá
    press(ec.ABS_HAT0Y, -1)                            # Lên
    speeds = [pad.command(t * .05)[0] for t in range(1, 12)]
    assert speeds[0] < speeds[3] < speeds[-1] == .14   # tăng mềm tới tối đa
    press(ec.ABS_HAT0X, -1)                            # thêm Trái -> đi cong sang trái
    v, w = pad.command(.65)
    assert v == .14 and 0 < w <= .4 * .6
    press(ec.ABS_HAT0Y, 0)
    press(ec.ABS_HAT0X, 0)
    assert pad.command(.7) == (0., 0.)                 # nhả -> dừng ngay
    press(ec.ABS_HAT0Y, 1)                             # Xuống: lùi chậm hơn
    v = [pad.command(.7 + t * .05)[0] for t in range(1, 12)][-1]
    assert v == -.07
    press(ec.ABS_HAT0Y, -1)                            # đổi chiều: về 0 trước rồi mới tăng
    assert 0 <= pad.command(1.3)[0] < .05


def test_dpad_requires_release_after_connect_and_speed_levels():
    from types import SimpleNamespace
    from evdev import ecodes as ec
    from yahboom_4wd.gamepad import Gamepad
    device = Mock()
    device.capabilities.return_value = {ec.EV_KEY: [ec.BTN_DPAD_UP, ec.BTN_DPAD_DOWN,
                                                    ec.BTN_DPAD_LEFT, ec.BTN_DPAD_RIGHT]}
    args = SimpleNamespace(input='dpad', linear=.14, angular=.4, reverse_ratio=.5, arc_ratio=.6,
                           linear_accel=10., angular_accel=10.)
    pad = Gamepad(device, args)
    pad.pressed = {'left'}                             # đang giữ nút lúc vừa kết nối
    assert pad.command(0.) == (0., 0.) and pad.command(.1) == (0., 0.)
    pad.pressed = set()
    pad.command(.2)
    pad.pressed = {'left'}
    pad.command(.25)
    assert pad.command(.3) == (0., .4)                  # xoay trái tại chỗ
    pad.change_level(-1)
    pad.change_level(-1)
    assert pad.command(.35) == (0., pytest.approx(.4 * .4))


def test_breakaway_kick_moves_stalled_wheel_quickly():
    c = WheelSpeed(120, .14, 300., 2000., 35., 60.)
    duties = [c.update([.01] * 4, [0.] * 4, .05)[0] for _ in range(6)]
    assert duties[-1] >= 35                             # không chờ tích phân 2-3 s
    turn = WheelSpeed(120, .14, 300., 2000., 35., 60.)
    duty = [turn.update([-.009, -.009, .009, .009], [0.] * 4, .05, turning=True)[2] for _ in range(6)][-1]
    assert duty >= 60
    before = turn.breakaway[1]
    turn.update([-.009, -.009, .009, .009], [-.01, -.01, .01, .01], .05, turning=True)
    assert turn.breakaway[1] != before                  # đã học mức khởi động
    # Tắt bù (start_pwm = 0): đầu ra giống hệt bộ PI không bù ma sát.
    plain = WheelSpeed(120, .14, 300., 2000.)
    seq = [([.01] * 4, [0.] * 4), ([.05] * 4, [.02] * 4), ([.14] * 4, [.1] * 4), ([-.05] * 4, [.03] * 4)]
    assert [plain.update(t, m, .05) for t, m in seq] == [[13] * 4, [33] * 4, [53] * 4, [-20] * 4]


def test_round_ends_at_last_picked_point_without_home():
    from action_msgs.msg import GoalStatus
    points = [PoseStamped() for _ in range(2)]
    w = Mock(joy_active=False, points=deque(points), home=None, generation=5)
    Workflow.confirm(w)                                      # không cần HOME để chạy
    assert list(w.round) == points and w.phase == 'round'
    w.send_next.side_effect = lambda g: Workflow.send_next(w, g)
    w.round.clear()
    Workflow.send_next(w, 5)
    assert w.phase == 'navigation'                           # hết điểm thì dừng, không thêm chặng
    w.action.send_goal_async.assert_not_called()
