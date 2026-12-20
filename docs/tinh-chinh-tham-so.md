# Tinh chỉnh tham số

Tài liệu liệt kê các tham số ảnh hưởng nhiều nhất tới hành vi robot, giá trị đang dùng, và cách chỉnh theo hiện tượng quan sát được.

**Nguyên tắc chung**

- Chỉnh **một tham số mỗi lần**, thử lại cùng một tình huống, ghi lại kết quả.
- Tham số trong `src/yahboom_4wd/config/*.yaml` / `*.xml` cần build lại gói sau khi sửa:
  `colcon build --packages-select yahboom_4wd`.
- Tham số Nav2 có thể thử nhanh khi đang chạy bằng `rqt_reconfigure` hoặc `ros2 param set`, nhưng sẽ mất khi khởi động lại.
  Khi đã ưng ý, chép giá trị vào file YAML.
- Tham số riêng của từng robot (cổng, hiệu chuẩn, giới hạn vận tốc) nằm trong `~/robot_4wd_ws/yahboom_state/hardware.yaml`, không cần build lại.

---

## 1. Phần cứng và động cơ: `hardware.yaml`

| Khoá | Mặc định | Ảnh hưởng | Khi nào chỉnh |
|---|---|---|---|
| `max_linear` | 0.14 m/s | Vận tốc tịnh tiến tối đa (cả lái tay lẫn tự hành) | Tăng nếu động cơ còn dư lực; phải ≥ `desired_linear_vel` của RPP |
| `max_angular` | 0.4 rad/s | Vận tốc góc tối đa | Giảm nếu xoay bị trượt nhiều |
| `max_pwm` | 120 | PWM lớn nhất gửi xuống bo | Tăng nếu không đạt `max_linear`; không vượt 255 |
| `start_pwm` | 35 | Mức khởi động ban đầu khi đi thẳng | Tăng nếu xe khựng khi bắt đầu chạy; 0 để tắt bù |
| `turn_start_pwm` | 60 | Mức khởi động ban đầu khi xoay tại chỗ | Tăng nếu xe không xoay được khi lệnh nhỏ |
| `lidar_pose` | đo theo xe | Vị trí lidar so với tâm xe | Khi vật cản trên RViz lệch hoặc xoay theo xe |
| `footprint` | 240 × 200 mm | Vùng an toàn dùng cho costmap và collision monitor | Đo lại kích thước ngoài cùng của xe, cộng thêm khoảng 1 cm |
| `model_shrink` | 0.035 m | Chỉ thu nhỏ mô hình vẽ trên RViz | Theo cảm quan |

Tham số node `motion_bridge` (giá trị mặc định trong `motion_bridge.py`): `speed_kp` = 300, `speed_ki` = 2000.
Tăng $K_p$ cho đáp ứng nhanh hơn; giảm nếu tốc độ bánh dao động (xem `/wheel_control`).

---

## 2. Bộ bám đường: `nav2.yaml` → `controller_server`

### 2.1. Regulated Pure Pursuit (`FollowPath`, mặc định)

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `desired_linear_vel` | 0.12 | Vận tốc mong muốn (m/s) |
| `lookahead_dist` | 0.2 | Khoảng nhìn trước (m). Lớn: êm hơn nhưng cắt góc; nhỏ: bám sát nhưng dễ lắc |
| `rotate_to_heading_min_angle` | 0.6 | Lệch hướng quá giá trị này (rad) thì xoay tại chỗ trước |
| `rotate_to_heading_angular_vel` | 0.32 | Tốc độ xoay tại chỗ (rad/s) |
| `max_angular_accel` | 1.8 | Gia tốc góc tối đa (rad/s²) |
| `regulated_linear_scaling_min_radius` | 0.48 | Bán kính cua dưới mức này thì giảm tốc |
| `regulated_linear_scaling_min_speed` | 0.045 | Vận tốc thấp nhất khi điều tiết |
| `use_cost_regulated_linear_velocity_scaling` | true | Giảm tốc khi gần vật cản |
| `cost_scaling_dist` | 0.22 | Khoảng cách (m) bắt đầu giảm tốc vì vật cản |
| `inflation_cost_scaling_factor` | 5.0 | **Phải bằng** `cost_scaling_factor` của inflation layer local |
| `approach_velocity_scaling_dist` | 0.3 | Bắt đầu giảm tốc khi còn cách đích bao nhiêu mét |
| `min_approach_linear_velocity` | 0.04 | Vận tốc tối thiểu khi tới gần đích |
| `use_collision_detection` | false | Tắt để RPP không tự huỷ chặng khi thấy người; an toàn do collision monitor |

### 2.2. MPPI (`FollowPathMPPI`, tuỳ chọn)

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `batch_size` | 700 | Số quỹ đạo mẫu mỗi chu kỳ. Giảm nếu CPU không đủ (log báo trễ chu kỳ) |
| `time_steps` × `model_dt` | 50 × 0.05 | Tầm nhìn trước 2,5 s; `model_dt` phải bằng 1 / `controller_frequency` |
| `vx_max`, `vx_min`, `wz_max` | 0.12, −0.05, 0.4 | Giới hạn vận tốc |
| `vx_std`, `wz_std` | 0.05, 0.2 | Độ rộng nhiễu lấy mẫu. Nhỏ: êm hơn, khám phá ít hơn |
| `temperature` | 0.3 | Độ "chọn lọc" khi lấy trung bình quỹ đạo |
| `CostCritic.cost_weight` | 3.8 | Lớn: né vật cản xa hơn |
| `PathAlignCritic.cost_weight` | 14.0 | Lớn: bám đường toàn cục sát hơn |
| `GoalCritic.cost_weight` | 5.0 | Lớn: kéo về đích mạnh hơn khi đã gần |

### 2.3. Đổi bộ bám đường khi đang chạy

```bash
Q="--qos-durability transient_local --qos-reliability reliable"
ros2 topic pub -1 $Q /controller_selector std_msgs/msg/String "{data: FollowPathMPPI}"
ros2 topic pub -1 $Q /controller_selector std_msgs/msg/String "{data: FollowPath}"
```

### 2.4. Kiểm tra tới đích và tiến triển

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `waypoint_checker.xy_goal_tolerance` | 0.10 m | Sai số vị trí chấp nhận tại mỗi điểm |
| `goal_checker.yaw_goal_tolerance` | 0.35 rad | Sai số hướng (chỉ dùng khi cây hành vi có kiểm tra hướng) |
| `progress_checker.required_movement_radius` | 0.05 m | Phải dịch chuyển ít nhất chừng này… |
| `progress_checker.movement_time_allowance` | 8 s | …trong khoảng thời gian này, nếu không coi như kẹt |

---

## 3. Costmap: `nav2.yaml` → `local_costmap`, `global_costmap`

| Tham số | Global | Local | Ý nghĩa |
|---|---|---|---|
| `resolution` | 0.025 | 0.05 | Kích thước ô (m) |
| `update_frequency` | 5 | 10 | Tần số cập nhật (Hz) |
| `width` × `height` | theo bản đồ | 3 × 3 m | Cửa sổ local quanh robot |
| `footprint_padding` | 0.055 | 0.02 | Nới rộng footprint (m) |
| `inflation_radius` | 0.42 | 0.35 | Bán kính phình quanh vật cản (m). Giảm để đi qua lối hẹp |
| `cost_scaling_factor` | 5.0 | 5.0 | Độ dốc giảm chi phí theo khoảng cách. Lớn: chi phí giảm nhanh, robot dám đi sát hơn |
| `obstacle_max_range` | 3.5 | 3.5 | Tầm đánh dấu vật cản (m) |
| `raytrace_max_range` | 4.0 | 4.0 | Tầm xoá ô trống theo tia (m) |
| `observation_persistence` | 0 | 0 | Chỉ dùng scan mới nhất, phản ánh vật cản động ngay |

**Ước lượng lối đi tối thiểu:** robot cần lối rộng hơn khoảng `2 × (nửa chiều rộng footprint + padding)`.
Với footprint rộng 0,2 m và padding global 0,055 m, lối cần khoảng 0,31 m để planner coi là đi được,
và rộng hơn nữa để đường đi không bị chi phí phình đẩy sát tường.

---

## 4. Lập đường: `nav2.yaml` → `planner_server.GridBased`

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `cost_travel_multiplier` | 8.0 | Lớn: đường tránh xa vật cản hơn, có thể dài hơn |
| `max_planning_time` | 0.4 s | Thời gian tối đa mỗi lần tính |
| `tolerance` | 0.0 | Đường phải tới đúng điểm đích |
| `allow_unknown` | false | Không đi qua vùng chưa quét |

---

## 5. Behavior tree: `config/waypoint.xml`, `config/reverse.xml`

| Phần tử | Giá trị | Ý nghĩa |
|---|---|---|
| `RateController hz` | 2.0 | Tần số kiểm tra đường |
| `PathExpiringTimer seconds` | 2.0 | Đường cũ được giữ tối đa bao lâu khi vẫn thông. Giảm để phản ứng nhanh hơn với người đứng chắn, tăng để ít đổi đường hơn |
| `RecoveryNode number_of_retries` (ngoài cùng) | 30 | Số vòng hồi phục trước khi báo thất bại |
| `Wait wait_duration` | 2.0 và 3.0 | Thời gian chờ vật cản đi khỏi |

---

## 6. Chống va chạm: `nav2.yaml` → `collision_monitor`

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `FootprintApproach.time_before_collision` | 0.6 s | Lớn: hãm sớm, an toàn hơn nhưng chậm hơn khi gần người |
| `FootprintApproach.simulation_time_step` | 0.05 s | Bước mô phỏng footprint |
| `FootprintApproach.min_points` | 2 | Số điểm lidar tối thiểu để coi là vật cản |
| `source_timeout` | 0.5 s | Không có scan mới trong khoảng này thì dừng robot |

---

## 7. Định vị: `nav2.yaml` → `amcl`

| Tham số | Giá trị | Khi nào chỉnh |
|---|---|---|
| `min_particles` / `max_particles` | 700 / 2500 | Giảm nếu CPU cao; tăng nếu hay mất định vị |
| `alpha1`..`alpha4` | 0.18, 0.18, 0.2, 0.2 | Tăng nếu bánh trượt nhiều (sàn trơn) |
| `update_min_d` / `update_min_a` | 0.03 m / 0.04 rad | Giảm để cập nhật dày hơn |
| `laser_max_range` | 8.0 m | Giảm trong phòng nhỏ để bỏ tia xa kém tin cậy |
| `sigma_hit` | 0.15 m | Tăng nếu bản đồ kém chính xác |

---

## 8. Lập bản đồ: `config/slam.yaml`

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `resolution` | 0.05 m | Độ phân giải bản đồ |
| `max_laser_range` | 8.0 m | Tầm lidar dùng cho bản đồ |
| `minimum_travel_distance` / `minimum_travel_heading` | 0.05 m / 0.04 rad | Chỉ thêm scan mới sau chừng này chuyển động |
| `correlation_search_space_dimension` | 0.5 m | Cửa sổ tìm khi khớp scan |
| `loop_search_maximum_distance` | 3.0 m | Bán kính tìm đóng vòng lặp |

---

## 9. Điều phối và tay cầm

**Node `workflow`** (giá trị mặc định trong `workflow.py`, có thể truyền thêm trong `launch/workflow.launch.py`):

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `auto_retries` | 3 | Số lần tự gửi lại đúng đích khi Nav2 báo thất bại |
| `retry_delay` | 4.0 s | Thời gian chờ giữa hai lần thử |

**Node `gamepad`** (tham số dòng lệnh):

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `--input` | `dpad` | `dpad` hoặc `stick` (cần analog trái) |
| `--linear`, `--angular` | 0.14, 0.4 (đặt trong `launch/workflow.launch.py`) | Vận tốc tối đa khi lái tay |
| `--reverse-ratio` | 0.5 | Tốc độ lùi so với tiến |
| `--arc-ratio` | 0.6 | Tỉ lệ tốc độ xoay khi đi cong |
| `--linear-accel`, `--angular-accel` | 0.35, 1.5 | Gia tốc khi tăng tốc |

---

## 10. Bảng tra theo hiện tượng

| Hiện tượng | Thử chỉnh |
|---|---|
| Xe khựng, nhích từng chút khi bắt đầu chạy | Tăng `start_pwm` / `turn_start_pwm`; kiểm tra nguồn pin |
| Xe chạy chậm cả khi đường trống | Tăng `desired_linear_vel`; giảm `cost_scaling_dist` |
| Hay dừng lại xoay tại chỗ | Tăng `rotate_to_heading_min_angle` |
| Lắc trái phải khi bám đường | Tăng `lookahead_dist` |
| Cắt góc, quệt cạnh vật cản | Giảm `lookahead_dist`; tăng `inflation_radius` |
| Đứng lâu trước người dù có lối vòng | Giảm `PathExpiringTimer seconds`; giảm `time_before_collision` |
| Đổi đường liên tục khi có người qua lại | Tăng `PathExpiringTimer seconds` |
| Không vào được lối hẹp | Giảm `inflation_radius`, `footprint_padding`; kiểm tra `footprint` |
| Hay báo mất tiến triển khi đang chờ người | Tăng `movement_time_allowance` |
| Định vị nhảy lung tung | Kiểm tra `lidar_pose`; tăng `max_particles`; quét lại bản đồ |
