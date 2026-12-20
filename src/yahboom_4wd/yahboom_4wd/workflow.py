"""Operate mapping and confirmed navigation rounds from one ROS session."""

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from collections import deque
from copy import deepcopy
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

from evdev import ecodes
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from std_msgs.msg import UInt16, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener

from .map_filter import filter_saved_map


class Workflow(Node):
    def __init__(self):
        super().__init__('yahboom_workflow')
        self.hardware = Path(self.declare_parameter('hardware', '').value)
        self.show_rviz = self.declare_parameter('show_rviz', True).value
        self.enable_motion = self.declare_parameter('enable_motion', True).value
        self.max_retries = self.declare_parameter('auto_retries', 3).value
        self.retry_delay = self.declare_parameter('retry_delay', 4.0).value
        self.retries = 0
        self.retry_at = None
        self.directory = self.hardware.parent
        self.map_dir = self.directory / 'current_map'
        self.stack = None
        self.saver = None
        self.pending_map = None
        self.phase = 'idle'
        self.home = None
        self.handoff = None
        self.seen_amcl = False
        self.points = deque()
        self.round = deque()
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.navigation_manager = self.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.navigation_starting = False
        self.navigation_started = False
        self.navigation_retry_at = 0.
        self.nav_active = False
        self.next_nav_check = 0.
        self.goal = None
        self.generation = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.initialpose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nav_manual = self.create_publisher(Twist, '/cmd_vel_nav', 1)
        self.joy_centered = False
        self.joy_active = False
        self.manual = self.create_publisher(Twist, '/mapping_cmd_vel', 1)
        route_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route = self.create_publisher(RosPath, '/yahboom/queued_goals', route_qos)
        self.goal_markers = self.create_publisher(MarkerArray, '/yahboom/goal_markers', route_qos)
        self.create_subscription(UInt16, '/gamepad/button_code', self.button, 10)
        self.create_subscription(Twist, '/cmd_vel_joy', self.joystick, 1)
        self.create_subscription(PointStamped, '/clicked_point', self.add_point, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl, 10)
        self.waiting_path = False
        self.create_subscription(GoalStatusArray, '/compute_path_to_pose/_action/status',
                                 self.planner_status, 5)
        self.drive_samples = {}
        self.create_subscription(Twist, '/cmd_vel_nav', lambda m: self.drive_sample('nav', (m.linear.x, m.angular.z)), 1)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.drive_sample('cmd', (m.linear.x, m.angular.z)), 1)
        self.create_subscription(Float64MultiArray, '/wheel_control', lambda m: self.drive_sample('wheels', m.data), 1)
        self.create_timer(1., self.drive_report)
        self.create_timer(.2, self.tick)
        self.get_logger().info('Y: quét mới. X: lưu SLAM hoặc xác nhận các điểm.')
        if self.declare_parameter('start_mapping', False).value:
            self.begin_mapping()
        elif (self.map_dir / 'room.yaml').is_file():
            self.phase = 'localizing'
            self.next_seed = math.inf
            self.launch('navigation')
            self.get_logger().info('Đã mở bản đồ cũ. Dùng 2D Pose Estimate để đặt vị trí và hướng xe.')

    def joystick(self, msg):
        if self.phase == 'mapping' and self.home is not None:
            self.manual.publish(msg)
        elif self.phase == 'navigation':
            if not (msg.linear.x or msg.angular.z):
                self.joy_centered = True
                if self.joy_active:
                    self.nav_manual.publish(Twist())
                    self.joy_active = False
            elif self.joy_centered and self.pose() is not None:
                cmd = Twist()
                cmd.linear.x = max(-.07, min(.14, msg.linear.x))
                cmd.angular.z = max(-.4, min(.4, msg.angular.z))
                self.nav_manual.publish(cmd)
                self.joy_active = True
            elif self.joy_active:
                self.nav_manual.publish(Twist())
                self.joy_active = self.joy_centered = False
        else:
            self.joy_centered = False

    def pose(self, max_age=2.0, frame='map'):
        try:
            transform = self.tf.lookup_transform(frame, 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        age = self.get_clock().now() - rclpy.time.Time.from_msg(transform.header.stamp)
        if age.nanoseconds > max_age * 1e9:
            return None
        pose = PoseStamped()
        pose.header = transform.header
        t = transform.transform.translation
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, 0.
        pose.pose.orientation = transform.transform.rotation
        return pose

    @staticmethod
    def stop(process):
        if process is None or process.poll() is not None:
            return
        for sig, timeout in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
            try:
                if sig == signal.SIGINT:
                    process.send_signal(sig)
                else:
                    os.killpg(process.pid, sig)
                process.wait(timeout=timeout)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue

    def launch(self, mode):
        arguments = [
            'ros2', 'launch', 'yahboom_4wd', 'robot.launch.py',
            f'mode:={mode}', f'hardware:={self.hardware}', f'enable_motion:={str(self.enable_motion).lower()}',
            'gamepad:=false', 'mapping_cmd_topic:=/mapping_cmd_vel',
            f'rviz:={str(self.show_rviz).lower()}',
        ]
        if mode == 'navigation':
            arguments.append(f'map:={self.map_dir / "room.yaml"}')
        self.stack = subprocess.Popen(arguments, start_new_session=True)
        self.started = time.monotonic()
        if mode == 'navigation':
            # Allow lifecycle clients on the Pi to finish DDS discovery.
            self.navigation_retry_at = self.started + 6.

    def drive_sample(self, key, values):
        self.drive_samples[key] = (time.monotonic(), values)

    def drive_report(self):
        if self.phase != 'round':
            return
        now = time.monotonic()
        def recent(key):
            stamp, values = self.drive_samples.get(key, (0., ()))
            return list(values) if now - stamp < .5 else []
        def fmt(values):
            return ','.join(f'{x:.3f}' for x in values) or '-'
        w = recent('wheels')
        self.get_logger().info(
            f"Chặng {self.completed+1} | Nav2 {fmt(recent('nav'))} | sau chống va chạm {fmt(recent('cmd'))}"
            f" | tốc độ bánh {fmt(w[4:8])} | PWM {[int(x) for x in w[8:12]]}")

    def planner_status(self, msg):
        if self.phase != 'round' or not msg.status_list:
            return
        status = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec,
                                                     s.goal_info.stamp.nanosec)).status
        if status == GoalStatus.STATUS_ABORTED and not self.waiting_path:
            self.waiting_path = True
            self.get_logger().warning('Chưa tìm được đường. Đang thử lại, xe có thể tự đi tiếp. B để tạm dừng.')
        elif status == GoalStatus.STATUS_SUCCEEDED and self.waiting_path:
            self.waiting_path = False
            self.get_logger().info('Đã có đường mới tới điểm đang chọn.')

    def button(self, msg):
        self.get_logger().info(f'Mã nút tay cầm: {msg.data}')
        if msg.data == ecodes.BTN_Y:
            self.begin_mapping()
        elif msg.data == ecodes.BTN_B and self.phase == 'round':
            self.retry_at = None
            if self.goal is None:            # đang chờ tự thử lại, chưa có goal nào chạy
                self.phase = 'paused'
                self.show_points()
                self.get_logger().info('Đã tạm dừng. X tiếp tục, B bỏ danh sách.')
                return
            self.phase = 'canceling'
            self.goal.cancel_goal_async()
            self.get_logger().info('Đang yêu cầu Nav2 dừng chặng.')
        elif msg.data == ecodes.BTN_B and self.phase in ('paused', 'navigation'):
            self.points.clear()
            self.round.clear()
            self.phase = 'navigation'
            self.show_points()
            self.get_logger().info('Đã bỏ danh sách điểm.')
        elif msg.data == ecodes.BTN_X:
            if self.phase == 'paused':
                if self.action.server_is_ready() and self.pose() is not None:
                    self.phase = 'round'
                    self.retries = 0
                    self.retry_at = None
                    self.send_next(self.generation)
                return
            if self.phase == 'mapping' and self.home is not None:
                self.manual.publish(Twist())
                self.phase = 'settling'
                self.save_at = time.monotonic() + .65
            elif self.phase == 'navigation':
                self.confirm()
            elif self.phase == 'localizing':
                self.get_logger().warning('Điểm đã lưu; chờ báo Nav2 sẵn sàng rồi bấm X.')

    def begin_mapping(self):
        self.joy_active = self.joy_centered = False
        self.generation += 1
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.goal = None
        self.manual.publish(Twist())
        self.stop(self.saver)
        self.saver = None
        if self.pending_map is not None:
            shutil.rmtree(self.pending_map, ignore_errors=True)
            self.pending_map = None
        self.stop(self.stack)
        self.stack = None
        self.tf.clear()
        self.home = None
        self.handoff = None
        self.points.clear()
        self.round.clear()
        self.show_points()
        self.phase = 'mapping'
        self.launch('mapping')
        self.get_logger().info('SLAM mới. Chờ scan và TF, sau đó lái bằng D-pad (L1/R1 đổi tốc độ).')

    def save_map(self):
        self.handoff = self.pose()
        if self.handoff is None:
            self.phase = 'mapping'
            self.get_logger().warning('Chưa có TF mới. Bấm X lại sau khi bản đồ hiện.')
            return
        self.pending_map = Path(tempfile.mkdtemp(prefix='map-', dir=self.directory))
        self.saver = subprocess.Popen(
            ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(self.pending_map / 'room')],
            start_new_session=True,
        )
        self.phase = 'saving'
        self.saved_by = time.monotonic() + 12

    def finish_save(self, status):
        if status != 0 or not (self.pending_map / 'room.yaml').is_file():
            shutil.rmtree(self.pending_map, ignore_errors=True)
            self.pending_map = None
            self.phase = 'mapping'
            self.get_logger().warning('Lưu bản đồ thất bại. Có thể bấm X để thử lại.')
            return
        try:
            removed = filter_saved_map(self.pending_map / 'room.yaml')
        except (OSError, ValueError, KeyError) as error:
            self.phase = 'mapping'
            self.get_logger().error(f'Lọc bản đồ thất bại, giữ phiên SLAM: {error}')
            shutil.rmtree(self.pending_map, ignore_errors=True)
            self.pending_map = None
            return
        self.get_logger().info(f'Đã lọc {removed} ô nhiễu rời rạc; bản gốc trong raw/.')
        # Keep the last usable map until the new scan has been saved and filtered.
        previous = self.pending_map.with_name(self.pending_map.name + '-previous')
        try:
            if self.map_dir.exists():
                self.map_dir.rename(previous)
            self.pending_map.rename(self.map_dir)
        except OSError as error:
            if previous.exists() and not self.map_dir.exists():
                previous.rename(self.map_dir)
            self.get_logger().error(f'Không thể thay bản đồ: {error}. Bấm X để thử lại.')
            self.phase = 'mapping'
            shutil.rmtree(self.pending_map, ignore_errors=True)
            self.pending_map = None
            return
        if previous.exists():
            shutil.rmtree(previous, ignore_errors=True)
        self.pending_map = None
        self.stop(self.stack)
        self.tf.clear()
        self.phase = 'localizing'
        self.seen_amcl = False
        self.nav_active = False
        self.navigation_starting = False
        self.navigation_started = False
        self.navigation_retry_at = 0.
        self.next_nav_check = 0.
        self.next_seed = 0.
        self.launch('navigation')
        self.get_logger().info(f'Đã lưu bản đồ: {self.map_dir / "room.yaml"}')

    def amcl(self, _msg):
        if self.phase == 'localizing':
            self.seen_amcl = True

    def start_navigation(self, now):
        if (self.navigation_starting or self.navigation_started
                or now < self.navigation_retry_at
                or not self.navigator_state.service_is_ready()
                or not self.navigation_manager.service_is_ready()):
            return
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        self.navigation_starting = True
        future = self.navigation_manager.call_async(request)
        generation = self.generation
        future.add_done_callback(lambda f: self.navigation_started_callback(f, generation))

    def navigation_started_callback(self, future, generation):
        if generation != self.generation:
            return
        self.navigation_starting = False
        response = None if future.exception() else future.result()
        self.navigation_started = response is not None and response.success
        if not self.navigation_started:
            self.navigation_retry_at = time.monotonic() + 5.
            self.get_logger().warning('Nav2 chưa khởi động được. Đang chờ kết nối và thử lại.')

    def navigator_status(self, future, generation):
        if generation != self.generation or self.phase != 'localizing' or future.exception():
            return
        response = future.result()
        self.nav_active = response is not None and response.current_state.id == State.PRIMARY_STATE_ACTIVE

    def tick(self):
        now = time.monotonic()
        if self.phase == 'round' and self.retry_at is not None and now >= self.retry_at:
            self.retry_at = None
            self.send_next(self.generation)
        if self.stack is not None and self.stack.poll() is not None:
            self.phase = 'idle'
            self.stack = None
            self.get_logger().error('Stack đã dừng. Bấm Y để chạy phiên mới.')
        if self.phase == 'mapping' and self.home is None:
            self.home = self.pose()
            if self.home is not None:
                self.get_logger().info('Đã ghi vị trí xuất phát. Có thể lái bằng D-pad.')
        elif self.phase == 'settling' and now >= self.save_at:
            self.save_map()
        elif self.phase == 'saving':
            status = self.saver.poll()
            if status is not None or now >= self.saved_by:
                self.stop(self.saver)
                self.saver = None
                self.finish_save(status)
        elif self.phase == 'localizing':
            if self.seen_amcl and self.pose() is not None:
                self.start_navigation(now)
            if now >= self.next_nav_check and self.navigator_state.service_is_ready():
                future = self.navigator_state.call_async(GetState.Request())
                generation = self.generation
                future.add_done_callback(lambda f: self.navigator_status(f, generation))
                self.next_nav_check = now + 1.
            current = self.pose()
            if self.nav_active and self.seen_amcl and self.action.server_is_ready() and current is not None:
                if self.home is None:
                    self.home = current
                    self.get_logger().info('Đã ghi vị trí định vị ban đầu làm điểm về.')
                self.phase = 'navigation'
                self.get_logger().info('RViz: Publish Point để chọn điểm theo thứ tự. X xác nhận cả lượt.')
            elif (not self.seen_amcl and self.handoff is not None
                  and now >= self.next_seed and self.initialpose.get_subscription_count()):
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = 'map'
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.pose.pose = self.handoff.pose
                msg.pose.covariance[0] = msg.pose.covariance[7] = .04
                msg.pose.covariance[35] = .07
                self.initialpose.publish(msg)
                self.next_seed = now + 2.

    def show_points(self):
        path = RosPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(self.round if self.phase in ('round', 'paused') else self.points)
        self.route.publish(path)
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers = [clear]
        for index, pose in enumerate(path.poses):
            dot = Marker()
            dot.header = path.header
            dot.ns = 'selected_goals'
            dot.id = index * 2
            dot.type = Marker.SPHERE
            dot.action = Marker.ADD
            dot.pose = deepcopy(pose.pose)
            dot.pose.position.z = 0.05
            dot.scale.x = dot.scale.y = dot.scale.z = 0.09
            dot.color.r, dot.color.g, dot.color.a = 1., 0.55, 1.
            label = deepcopy(dot)
            label.id += 1
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.z = 0.18
            label.scale.z = 0.14
            label.text = str(index + 1 + (self.completed if self.phase in ('round', 'paused') else 0))
            markers.extend([dot, label])
        self.goal_markers.publish(MarkerArray(markers=markers))

    def add_point(self, msg):
        if self.phase not in ('navigation', 'localizing'):
            self.get_logger().warning('Chỉ chọn điểm khi đang chuyển sang hoặc ở Navigation.')
            return
        if msg.header.frame_id != 'map':
            self.get_logger().warning('RViz cần Fixed Frame = map để chọn điểm.')
            return
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        if not all(map(math.isfinite, (msg.point.x, msg.point.y))):
            return
        pose.pose.position.x, pose.pose.position.y = msg.point.x, msg.point.y
        pose.pose.orientation.w = 1.
        self.points.append(pose)
        self.show_points()
        detail = ('Đang chờ định vị/Nav2, điểm đã được lưu.'
                  if self.phase == 'localizing' else 'Bấm X để xác nhận lượt.')
        self.get_logger().info(f'Đã chọn {len(self.points)} điểm. {detail}')

    def confirm(self):
        if self.joy_active:
            self.get_logger().warning('Nhả D-pad trước khi bấm X.')
            return
        if not self.points or not self.action.server_is_ready() or self.pose() is None:
            self.get_logger().warning('Cần chọn ít nhất một điểm và chờ AMCL/Nav2 sẵn sàng.')
            return
        # Chỉ đi qua các điểm đã chọn bằng Publish Point, theo thứ tự; dừng ở điểm cuối (không về HOME).
        self.round = deque(self.points)
        self.points.clear()
        self.completed = 0
        self.retries = 0
        self.retry_at = None
        self.joy_centered = False
        self.phase = 'round'
        self.show_points()
        self.get_logger().info(f'Đã xác nhận {len(self.round)} điểm, chạy theo thứ tự đã chọn.')
        self.send_next(self.generation)

    def send_next(self, generation):
        if not self.round:
            self.phase = 'navigation'
            self.get_logger().info('Đã hoàn tất lượt, xe dừng tại điểm cuối. Chọn điểm mới rồi bấm X.')
            return
        self.waiting_path = False
        target = deepcopy(self.round[0])
        current = self.pose()
        if current is None:
            self.leg_failed()
            return
        yaw = math.atan2(target.pose.position.y - current.pose.position.y,
                         target.pose.position.x - current.pose.position.x)
        q = current.pose.orientation
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        distance = math.hypot(target.pose.position.x - current.pose.position.x,
                              target.pose.position.y - current.pose.position.y)
        name = 'reverse' if distance <= .7 and math.cos(yaw-heading) < -.85 else 'waypoint'
        target.pose.orientation.z = math.sin(yaw / 2)
        target.pose.orientation.w = math.cos(yaw / 2)
        target.header.stamp = self.get_clock().now().to_msg()
        tree = Path(get_package_share_directory('yahboom_4wd')) / 'config' / (name + '.xml')
        self.get_logger().info(f'Chặng {self.completed+1} ({name}) tới ({target.pose.position.x:.2f}, {target.pose.position.y:.2f})')
        future = self.action.send_goal_async(NavigateToPose.Goal(pose=target, behavior_tree=str(tree)))
        future.add_done_callback(lambda result: self.goal_accepted(result, generation))

    def goal_accepted(self, future, generation):
        goal = None if future.exception() else future.result()
        if generation != self.generation:
            if goal is not None and goal.accepted:
                goal.cancel_goal_async()
            return
        if goal is None or not goal.accepted:
            self.leg_failed()
            return
        self.goal = goal
        if self.phase == 'canceling':
            goal.cancel_goal_async()
        goal.get_result_async().add_done_callback(lambda f: self.goal_done(f, generation))

    def goal_done(self, future, generation):
        if generation != self.generation:
            return
        self.goal = None
        if self.phase == 'canceling':
            self.phase = 'paused'
            self.show_points()
            self.get_logger().info('Đã tạm dừng. X tiếp tục, B bỏ danh sách.')
            return
        result = None if future.exception() else future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            self.leg_failed()
            return
        self.round.popleft()
        self.completed += 1
        self.retries = 0
        self.show_points()
        self.send_next(generation)

    def leg_failed(self):
        """Nav2 đã hết cách cho chặng này: chờ vật cản đi khỏi rồi gửi lại đúng đích cũ vài lần."""
        if self.phase == 'round' and self.retries < self.max_retries:
            self.retries += 1
            self.retry_at = time.monotonic() + self.retry_delay
            self.get_logger().warning(
                f'Chặng {self.completed + 1} bị chặn. Tự thử lại lần {self.retries}/{self.max_retries} '
                f'sau {self.retry_delay:g} s, đích giữ nguyên. B để tạm dừng.')
            return
        self.fail_round()

    def fail_round(self):
        self.retry_at = None
        self.phase = 'paused'
        self.show_points()
        self.get_logger().error('Chặng chưa hoàn thành. X thử lại từ điểm bị kẹt. B bỏ lượt.')

    def shutdown(self):
        self.stop(self.saver)
        self.stop(self.stack)
        if self.pending_map is not None:
            shutil.rmtree(self.pending_map, ignore_errors=True)


def main():
    rclpy.init()
    node = Workflow()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
