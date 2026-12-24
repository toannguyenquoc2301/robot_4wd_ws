# Robot tự hành 4 bánh Mecanum: SLAM và điều hướng Nav2 trên Raspberry Pi 5

Robot di động trong nhà dùng **Raspberry Pi 5**, **lidar C1M1** và **ROS 2 Jazzy**. Robot tự quét bản đồ
mặt bằng (SLAM), tự định vị trên bản đồ (AMCL), rồi chạy lần lượt qua các điểm người dùng chọn trên RViz.
Trên đường đi, robot tự tránh vật cản tĩnh và động (người đi qua, đồ vật mới xuất hiện).
Toàn bộ thao tác ngoài hiện trường được điều khiển bằng **tay cầm không dây kiểu PS2**: lái bằng D-pad,
bắt đầu quét bản đồ, lưu bản đồ, xác nhận lộ trình, tạm dừng.

![Robot điều hướng thực tế trên RViz](docs/images/rviz-dieu-huong-thuc-te.jpg)

*Ảnh chụp RViz khi robot chạy thật: bản đồ do robot tự quét, vùng hồng/xanh là costmap phình quanh vật cản,
đường xanh lơ là đường toàn cục do planner tính, mũi tên tím là điểm đích đã chọn.*

---

## Mục lục

1. [Tính năng chính](#1-tính-năng-chính)
2. [Ứng dụng thực tiễn](#2-ứng-dụng-thực-tiễn)
3. [Phần cứng](#3-phần-cứng)
4. [Phần mềm](#4-phần-mềm)
5. [Kiến trúc hệ thống](#5-kiến-trúc-hệ-thống)
6. [Cấu trúc thư mục](#6-cấu-trúc-thư-mục)
7. [Cài đặt từ đầu](#7-cài-đặt-từ-đầu)
8. [Cấu hình phần cứng lần đầu](#8-cấu-hình-phần-cứng-lần-đầu)
9. [Hiệu chuẩn encoder](#9-hiệu-chuẩn-encoder)
10. [Vận hành](#10-vận-hành)
11. [Thuật toán (tóm tắt)](#11-thuật-toán-tóm-tắt)
12. [Tinh chỉnh nhanh](#12-tinh-chỉnh-nhanh)
13. [Mô phỏng 2D trên máy tính](#13-mô-phỏng-2d-trên-máy-tính)
14. [Kiểm thử](#14-kiểm-thử)
15. [Xử lý sự cố](#15-xử-lý-sự-cố)
16. [Giới hạn hiện tại và hướng phát triển](#16-giới-hạn-hiện-tại-và-hướng-phát-triển)
17. [Giấy phép](#17-giấy-phép)

Tài liệu chuyên sâu:

| Tài liệu | Nội dung |
|---|---|
| [docs/thuat-toan.md](docs/thuat-toan.md) | Công thức và cơ chế của từng thuật toán: động học, PI bánh, odometry, SLAM, AMCL, costmap, A*, RPP, MPPI, behavior tree, collision monitor |
| [docs/giao-thuc-bo-dieu-khien.md](docs/giao-thuc-bo-dieu-khien.md) | Đặc tả giao thức nối tiếp giữa Raspberry Pi 5 và bo điều khiển ESP32 |
| [docs/tinh-chinh-tham-so.md](docs/tinh-chinh-tham-so.md) | Toàn bộ tham số quan trọng, ý nghĩa và cách chỉnh theo hiện tượng |
| [docs/mo-phong.md](docs/mo-phong.md) | Trình mô phỏng 2D chạy trên Windows/Linux, thêm bớt vật cản bằng chuột |

---

## 1. Tính năng chính

| Nhóm | Tính năng |
|---|---|
| **Lập bản đồ** | SLAM Toolbox chế độ trực tuyến; lái bằng D-pad trong lúc quét; lưu bằng một nút bấm; tự lọc điểm nhiễu đơn lẻ; giữ bản đồ cũ cho tới khi bản mới lưu thành công |
| **Định vị** | AMCL (bộ lọc hạt thích nghi); tự gửi vị trí ban đầu ngay sau khi quét xong, không cần đặt tay |
| **Lập đường** | Smac Planner 2D (A* trên costmap), bản đồ lập đường độ phân giải 2,5 cm để đi qua lối hẹp chính xác hơn |
| **Bám đường** | Regulated Pure Pursuit mặc định (êm, ổn định); MPPI có sẵn, đổi được ngay khi đang chạy |
| **Vật cản động** | Costmap cập nhật liên tục từ lidar; collision monitor hãm tốc theo thời gian tới va chạm; tự tính lại đường khi đường cũ bị chặn; không bỏ cuộc, tự thử lại đúng đích |
| **Lộ trình nhiều điểm** | Chọn nhiều điểm bằng *Publish Point*, robot đi qua theo đúng thứ tự rồi dừng ở điểm cuối; điểm ngắn ngay sau lưng thì tự lùi thay vì quay đầu |
| **Điều khiển động cơ** | PI tốc độ từng bánh trên Raspberry Pi theo encoder; bù ma sát tĩnh tự học để khởi động nhanh khi lệnh nhỏ |
| **Tay cầm** | D-pad lái (tăng tốc mềm, nhả là dừng), L1/R1 đổi mức tốc độ, khoá an toàn khi vừa kết nối |
| **Hiển thị** | Mô hình 3D robot trên RViz theo kích thước thật; nhật ký vận tốc từng tầng để chẩn đoán |
| **Mô phỏng** | Trình mô phỏng 2D độc lập (Python) tái hiện toàn bộ chuỗi điều hướng, chạy trong VS Code |

---

## 2. Ứng dụng thực tiễn

Robot được thiết kế cho **môi trường trong nhà, sàn phẳng, tốc độ thấp** (tối đa khoảng 0,14 m/s),
nơi người và robot dùng chung không gian. Các bài toán dưới đây áp dụng trực tiếp những gì hệ thống đã làm được.

### 2.1. Giao nhận vật tư, tài liệu nội bộ (phòng thí nghiệm, xưởng nhỏ, văn phòng)

- **Vấn đề:** nhân viên mất thời gian đi lại chuyển linh kiện, mẫu thử, giấy tờ giữa các bàn làm việc.
- **Cách triển khai:** quét bản đồ khu vực một lần. Mỗi chuyến, chọn chuỗi điểm *kho → bàn A → bàn B*,
  bấm X. Robot đi qua đúng thứ tự, tránh người đi lại, và dừng ở điểm cuối để người nhận lấy đồ.
- **Tính năng then chốt:** lộ trình nhiều điểm, xử lý vật cản động, tự thử lại khi bị chặn lối.

### 2.2. Tuần tra, ghi số liệu môi trường định kỳ

- **Vấn đề:** kho hàng, phòng máy chủ, nhà kính cần đo nhiệt độ, độ ẩm, nồng độ khí ở nhiều vị trí, nhiều lần mỗi ngày.
- **Cách triển khai:** gắn cảm biến lên robot (ví dụ qua cổng mở rộng của bo ESP32 hoặc GPIO của Pi 5).
  Lưu một chuỗi điểm đo cố định; mỗi khi robot tới điểm, ghi số liệu kèm toạ độ bản đồ.
- **Tính năng then chốt:** định vị lặp lại trên cùng bản đồ, sai số tới đích khoảng 10 cm.

### 2.3. Phục vụ tại quán ăn, quán cà phê nhỏ

- **Vấn đề:** chuyển đồ từ quầy tới bàn trong lúc đông khách, lối đi hẹp và có người qua lại.
- **Cách triển khai:** bản đồ quán với các bàn; nhân viên chọn điểm bàn, robot chạy tới rồi dừng.
  Collision monitor đảm bảo robot hãm lại trước khách, sau đó tự vòng qua.
- **Lưu ý:** cần khay cố định chắc chắn; tải trọng giới hạn bởi động cơ GA25-370.

### 2.4. Khảo sát, số hoá mặt bằng

- **Vấn đề:** cần sơ đồ 2D của căn phòng, nhà xưởng để bố trí thiết bị, lối thoát hiểm, lối đi.
- **Cách triển khai:** lái robot đi một vòng bằng D-pad trong chế độ quét. File bản đồ `room.pgm`/`room.yaml`
  (5 cm mỗi ô) dùng được ngay cho phần mềm vẽ hoặc tính toán diện tích, khoảng cách.

### 2.5. Đào tạo và nghiên cứu robot di động

- **Vấn đề:** cần nền tảng chi phí thấp để dạy và thử nghiệm SLAM, định vị, lập đường, điều khiển.
- **Cách triển khai:** mã nguồn mở, tham số tách riêng trong YAML, đổi controller RPP/MPPI khi đang chạy,
  trình mô phỏng 2D để thử thuật toán trước khi chạy xe thật. Bộ test tự động kiểm tra logic chính.

### 2.6. Hỗ trợ kiểm kê

- **Cách triển khai:** gắn camera hoặc đầu đọc mã vạch/RFID; robot đi chuỗi điểm dọc các kệ,
  dừng tại từng điểm để quét. Toạ độ bản đồ cho biết vị trí kệ của từng mặt hàng.

> **Phạm vi phù hợp:** sàn phẳng trong nhà, lối đi rộng từ khoảng 45 cm trở lên, vật cản nằm trong mặt
> phẳng quét của lidar. Xem [mục 16](#16-giới-hạn-hiện-tại-và-hướng-phát-triển) để biết các giới hạn.

---

## 3. Phần cứng

### 3.1. Danh sách linh kiện

| Linh kiện | Số lượng | Vai trò trong hệ thống |
|---|:---:|---|
| **Raspberry Pi 5** | 1 | Máy tính chính: chạy Ubuntu Desktop, ROS 2, SLAM, Nav2, RViz, điều khiển PI tốc độ bánh |
| **MicroROS Robot Control Expansion Board** (vi điều khiển ESP32) | 1 | Cầu H điều khiển 4 động cơ, đọc 4 encoder, cấp nguồn cho Pi 5; giao tiếp với Pi qua USB nối tiếp |
| **Động cơ GA25-370 có encoder, 130 vòng/phút** | 4 | Truyền động 4 bánh; encoder Hall hai kênh cho phản hồi tốc độ và odometry |
| **Bánh Mecanum đường kính 60 mm** | 4 | Bánh xe (hiện điều khiển theo kiểu vi sai, xem mục 3.4) |
| **Lidar C1M1** kèm mạch chuyển USB | 1 | Quét khoảng cách 360° cho SLAM, định vị, costmap và chống va chạm |
| **Tay cầm không dây kiểu PS2**, đầu thu USB | 1 | Lái tay, ra lệnh quét bản đồ, xác nhận lộ trình, tạm dừng |
| Pin, khung xe, dây nối | — | Nguồn cấp vào cổng nguồn chính của bo điều khiển |

<table>
<tr>
<td align="center"><img src="docs/images/raspberry-pi-5.jpg" width="260"><br><b>Raspberry Pi 5</b></td>
<td align="center"><img src="docs/images/bo-dieu-khien-microros.jpg" width="260"><br><b>Bo điều khiển MicroROS (ESP32)</b></td>
<td align="center"><img src="docs/images/dong-co-ga25-370-encoder.jpg" width="220"><br><b>Động cơ GA25-370 có encoder</b></td>
</tr>
<tr>
<td align="center"><img src="docs/images/lidar-c1m1.jpg" width="260"><br><b>Lidar C1M1 và mạch USB</b></td>
<td align="center"><img src="docs/images/banh-mecanum-60mm.jpg" width="220"><br><b>Bánh Mecanum 60 mm</b></td>
<td align="center"><img src="docs/images/ban-ve-khung-xe.jpg" width="260"><br><b>Bản vẽ khung xe</b></td>
</tr>
</table>

### 3.2. Chi tiết từng khối

**Raspberry Pi 5**

- Chạy toàn bộ phần mềm: driver lidar, SLAM Toolbox, AMCL, Nav2, RViz, nút điều khiển động cơ và nút điều phối.
- Ba thiết bị cắm vào cổng USB của Pi: bo điều khiển, mạch USB của lidar, đầu thu tay cầm.
- Khuyến nghị: bản RAM từ 4 GB trở lên, tản nhiệt chủ động (quạt), thẻ nhớ tốc độ cao hoặc SSD.

**MicroROS Robot Control Expansion Board**

- Vi điều khiển ESP32; điều khiển 4 kênh động cơ, đọc 4 kênh encoder; có cảm biến IMU 6 trục,
  2 cổng servo PWM, cổng giao tiếp lidar, hỗ trợ giao thức cấp nguồn cho Raspberry Pi 5.
- Trong dự án này bo được dùng như **bộ chấp hành cấp thấp**: nhận lệnh PWM có dấu cho 4 kênh và gửi
  ngược số xung encoder tích luỹ qua USB nối tiếp (chip CP2102, 115200 baud).
  Firmware trên ESP32 phải tuân theo giao thức trong [docs/giao-thuc-bo-dieu-khien.md](docs/giao-thuc-bo-dieu-khien.md).
- Vòng điều khiển tốc độ bánh chạy trên Pi (20 Hz), không chạy trên ESP32. Nhờ vậy tham số PI chỉnh được
  mà không phải nạp lại firmware.

**Động cơ GA25-370 có encoder (130 vòng/phút)**

- Động cơ DC giảm tốc, encoder Hall hai kênh A/B; bo đọc theo kiểu đếm cầu phương nên phân biệt được chiều quay.
- Số xung mỗi vòng bánh **không cần khai báo tay**: phép hiệu chuẩn đo trực tiếp hệ số mét/xung cho từng bánh.
  Trên robot mẫu, kết quả đo vào khoảng 1 900 đến 2 200 xung mỗi vòng bánh.

**Bánh Mecanum 60 mm**

- Bốn bánh bố trí hình chữ nhật: khoảng cách trục trước–sau 170 mm, khoảng cách tâm bánh trái–phải 167 mm.

**Lidar C1M1**

- Quét 360°, kết nối Pi qua mạch chuyển USB (chip CP2102N), driver `sllidar_ros2` (đã kèm trong repository),
  xuất topic `/scan` với khung toạ độ `laser`.
- Gắn trên nóc xe, lệch về phía trước. Vị trí và góc xoay khai báo trong `lidar_pose` (mục 8.2).

**Tay cầm không dây kiểu PS2**

- Đầu thu USB nhận dạng là thiết bị nhập liệu Linux (mã USB `2563:0526`), đọc trực tiếp qua `evdev`, không cần driver riêng.
- Có công cụ `recover_gamepad.py` để khởi tạo lại đầu thu khi USB nhận dạng lỗi.

### 3.3. Kích thước cơ khí

| Thông số | Giá trị |
|---|---|
| Thân xe (dài × rộng) | 230 × 150 mm |
| Chiều cao tới mặt trên thân | 80 mm |
| Khoảng cách trục trước–sau (wheelbase) | 170 mm |
| Khoảng cách tâm bánh trái–phải | 167 mm |
| Bánh xe | Mecanum Ø60 × 25 mm |
| Vị trí lidar | trên nóc, tâm cách mép trước 50 mm |
| Footprint dùng cho Nav2 (vùng an toàn) | 240 × 200 mm |

### 3.4. Sơ đồ kết nối

```mermaid
flowchart LR
    BAT[Pin] --> BOARD
    subgraph XE[Robot]
        BOARD[Bo điều khiển ESP32<br/>cầu H 4 kênh, đọc encoder, IMU]
        M1[M1 trước trái] --- BOARD
        M2[M2 sau trái] --- BOARD
        M3[M3 trước phải] --- BOARD
        M4[M4 sau phải] --- BOARD
        PI[Raspberry Pi 5]
        LIDAR[Lidar C1M1]
        RX[Đầu thu tay cầm]
    end
    BOARD -- nguồn 5 V --> PI
    BOARD <-- USB nối tiếp CP2102, 115200 baud --> PI
    LIDAR -- USB CP2102N --> PI
    RX -- USB HID --> PI
    PAD[Tay cầm kiểu PS2] -. không dây .-> RX
```

Quy ước kênh động cơ (sửa được trong `hardware.yaml`):

| Kênh bo | Phía | Ghi chú |
|---|---|---|
| M1, M2 | Trái | `left_channels: [1, 2]` |
| M3, M4 | Phải | `right_channels: [3, 4]` |

Nếu một kênh quay ngược chiều mong muốn, ghi số âm (ví dụ `-2`): phần mềm tự đảo dấu cả lệnh PWM lẫn số xung encoder của kênh đó.

**Về bánh Mecanum:** hiện tại robot được điều khiển theo **động học vi sai** (hai bánh cùng phía quay cùng tốc độ,
xe chỉ tiến, lùi và xoay; không đi ngang). Do bánh Mecanum trượt khi xoay tại chỗ, "khoảng cách hiệu dụng" giữa
hai phía đo được khi hiệu chuẩn lớn hơn khoảng cách hình học (khoảng 0,35 m so với 0,167 m). Đây là hiện tượng
bình thường và đã được phép hiệu chuẩn bù. Điều khiển toàn hướng (đi ngang) là một hướng phát triển (mục 16).

---

## 4. Phần mềm

### 4.1. Nền tảng

| Thành phần | Lựa chọn |
|---|---|
| Hệ điều hành | Ubuntu 24.04 LTS Desktop (64-bit) cho Raspberry Pi |
| Middleware | ROS 2 Jazzy |
| Lập bản đồ | SLAM Toolbox (chế độ online async) |
| Định vị | Nav2 AMCL + Map Server |
| Điều hướng | Nav2: BT Navigator, Smac Planner 2D, Regulated Pure Pursuit, MPPI, Collision Monitor, Behavior Server |
| Driver lidar | `sllidar_ros2` (kèm sẵn trong `src/`) |
| Ngôn ngữ | Python (gói `yahboom_4wd`), C++ (driver lidar) |
| Thư viện Python | `pyserial`, `evdev`, `numpy`, `scipy`, `Pillow`, `PyYAML` |

### 4.2. Các node của gói `yahboom_4wd`

| Node / lệnh | Nhiệm vụ |
|---|---|
| `start` | Điểm vào chính: khoá phiên làm việc, kiểm tra đã hiệu chuẩn, khởi động tay cầm và `workflow` |
| `workflow` | Máy trạng thái điều phối: quét bản đồ → lưu → định vị → chạy lộ trình; quản lý goal Nav2, tự thử lại |
| `motion_bridge` | Cầu nối với bo ESP32: gửi PWM, nhận encoder, PI tốc độ bánh, odometry `/odom` + TF `odom→base_link`, watchdog an toàn |
| `gamepad` | Đọc tay cầm qua `evdev`, xuất lệnh vận tốc từ D-pad và mã nút bấm |
| `calibrate` | Hiệu chuẩn encoder bằng tay cầm trên quãng đường đo sẵn |
| `map_display` | Từ `/map` tạo `/map_planning` (lưới 2,5 cm cho planner, không làm méo tường) và `/map_display` (bản làm mượt để xem) |
| `filter_map` | Lọc điểm nhiễu đơn lẻ trên bản đồ đã lưu, giữ bản gốc trong `raw/` |
| `robot_state_publisher` | Mô hình URDF sinh từ `hardware.yaml` (`robot_model.py`), hiển thị robot trên RViz |
| `static_transform_publisher` | Khung `base_link → laser` lấy từ `lidar_pose` |

### 4.3. Topic chính

| Topic | Kiểu | Nguồn → Đích | Ý nghĩa |
|---|---|---|---|
| `/scan` | `LaserScan` | lidar → SLAM, AMCL, costmap, collision monitor | Dữ liệu quét 360° |
| `/odom` | `Odometry` | `motion_bridge` → Nav2, SLAM | Vị trí và vận tốc theo encoder |
| `/cmd_vel_joy` | `Twist` | `gamepad` → `workflow` | Lệnh lái từ D-pad |
| `/mapping_cmd_vel` | `Twist` | `workflow` → `motion_bridge` | Lái tay khi quét bản đồ |
| `/cmd_vel_nav` | `Twist` | controller Nav2 → collision monitor | Lệnh thô của bộ bám đường |
| `/cmd_vel` | `Twist` | collision monitor → `motion_bridge` | Lệnh đã qua lớp chống va chạm |
| `/map`, `/map_planning` | `OccupancyGrid` | map server / SLAM → planner | Bản đồ gốc và bản đồ lập đường |
| `/clicked_point` | `PointStamped` | RViz *Publish Point* → `workflow` | Điểm đích người dùng chọn |
| `/gamepad/button_code` | `UInt16` | `gamepad` → `workflow`, `calibrate` | Mã nút bấm |
| `/wheel_counts` | `Int64MultiArray` | `motion_bridge` | Số xung encoder 4 bánh |
| `/wheel_control` | `Float64MultiArray` | `motion_bridge` | Tốc độ đích, tốc độ đo, PWM từng bánh (chẩn đoán) |
| `/controller_selector` | `String` | người dùng → BT | Đổi bộ bám đường khi đang chạy |

---

## 5. Kiến trúc hệ thống

```mermaid
flowchart TB
    subgraph IN[Đầu vào]
        PAD[Tay cầm<br/>node gamepad]
        RVIZ[RViz<br/>Publish Point / 2D Pose Estimate]
        LID[Lidar C1M1<br/>sllidar_ros2 → /scan]
    end

    WF[workflow<br/>máy trạng thái điều phối]
    PAD -->|/cmd_vel_joy, mã nút| WF
    RVIZ -->|/clicked_point| WF

    subgraph LOC[Bản đồ và định vị]
        SLAM[SLAM Toolbox<br/>khi quét bản đồ]
        MAP[Map Server + map_display<br/>/map, /map_planning]
        AMCL[AMCL<br/>bộ lọc hạt]
    end
    LID --> SLAM
    LID --> AMCL

    subgraph NAV[Nav2]
        BT[BT Navigator<br/>behavior tree]
        PLAN[Smac Planner 2D<br/>A* trên global costmap]
        CTRL[Controller<br/>RPP hoặc MPPI, 20 Hz]
        CM[Collision Monitor<br/>approach]
    end
    WF -->|NavigateToPose| BT
    BT --> PLAN
    BT --> CTRL
    MAP --> PLAN
    LID --> PLAN
    LID --> CTRL
    LID --> CM
    CTRL -->|/cmd_vel_nav| CM

    MB[motion_bridge<br/>PI tốc độ bánh, odometry]
    CM -->|/cmd_vel| MB
    WF -->|/mapping_cmd_vel| MB
    MB <-->|USB nối tiếp| ESP[Bo ESP32<br/>PWM + encoder]
    ESP --> MOT[4 động cơ GA25-370]
    MB -->|/odom, TF| AMCL
    MB -->|/odom, TF| SLAM
    MB -->|/odom| CTRL
```

**Cây khung toạ độ (TF):** `map → odom → base_link → laser`.
`map → odom` do SLAM Toolbox (khi quét) hoặc AMCL (khi điều hướng) cung cấp;
`odom → base_link` do `motion_bridge`; `base_link → laser` do `static_transform_publisher` tạo từ `lidar_pose`;
`robot_state_publisher` vẽ mô hình robot gắn vào `base_link`.

**Máy trạng thái của `workflow`:**

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> mapping: Y / ./run_robot.sh mapping
    idle --> localizing: đã có bản đồ
    mapping --> settling: X (lưu)
    settling --> saving: dừng xe 0,65 s
    saving --> localizing: lưu + lọc thành công
    saving --> mapping: lỗi lưu
    localizing --> navigation: AMCL + Nav2 sẵn sàng
    navigation --> round: X (xác nhận các điểm)
    round --> round: tới một điểm hoặc bị chặn (tự thử lại tối đa 3 lần)
    round --> navigation: tới điểm cuối
    round --> paused: hết lượt thử / B
    paused --> round: X (thử lại đúng điểm đang dở)
    paused --> navigation: B (bỏ danh sách)
    navigation --> mapping: Y (quét lại)
```

---

## 6. Cấu trúc thư mục

```text
robot_4wd_ws/                     ← clone vào đúng ~/robot_4wd_ws
├── README.md
├── LICENSE
├── run_robot.sh                  ← lệnh chạy chính
├── recover_gamepad.py            ← khởi tạo lại đầu thu tay cầm (chạy với sudo)
├── docs/                         ← tài liệu chuyên sâu và hình ảnh
├── simulator/                    ← trình mô phỏng 2D (Python, VS Code)
└── src/
    ├── sllidar_ros2/             ← driver lidar
    └── yahboom_4wd/              ← gói chính
        ├── config/
        │   ├── hardware.yaml     ← mẫu cấu hình phần cứng
        │   ├── nav2.yaml         ← AMCL, costmap, planner, controller, collision monitor
        │   ├── slam.yaml         ← SLAM Toolbox
        │   ├── waypoint.xml      ← behavior tree cho chặng thường
        │   ├── reverse.xml       ← behavior tree cho chặng lùi ngắn
        │   ├── home.xml          ← behavior tree có kiểm tra hướng (dự phòng)
        │   ├── mapping.rviz, navigation.rviz
        ├── launch/
        │   ├── robot.launch.py   ← chế độ check / calibration / mapping / navigation
        │   └── workflow.launch.py
        ├── yahboom_4wd/          ← mã nguồn các node
        └── test/                 ← kiểm thử tự động
```

Khi chạy, phần mềm tạo thêm thư mục dữ liệu riêng của từng robot (không đưa lên Git):

```text
~/robot_4wd_ws/yahboom_state/
├── hardware.yaml                 ← cấu hình đã hiệu chuẩn của robot này
└── current_map/
    ├── room.yaml, room.pgm       ← bản đồ đang dùng (đã lọc nhiễu)
    └── raw/                      ← bản đồ gốc trước khi lọc
```

---

## 7. Cài đặt từ đầu

Các lệnh dưới đây chạy trên Raspberry Pi 5.

### 7.1. Cài hệ điều hành

1. Dùng **Raspberry Pi Imager** để ghi **Ubuntu 24.04 LTS Desktop (64-bit)** vào thẻ nhớ hoặc SSD.
2. Khởi động, tạo tài khoản, kết nối mạng.
3. Cập nhật hệ thống:

```bash
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y git curl build-essential software-properties-common python3-pip
sudo reboot
```

### 7.2. Cài ROS 2 Jazzy

```bash
# Ngôn ngữ UTF-8
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Kho phần mềm ROS 2
sudo add-apt-repository -y universe
sudo apt update
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# ROS 2 Jazzy Desktop và công cụ phát triển
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

### 7.3. Cài Nav2, SLAM Toolbox và thư viện

```bash
sudo apt install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-slam-toolbox ros-jazzy-robot-state-publisher ros-jazzy-rqt-reconfigure \
  python3-serial python3-evdev python3-yaml python3-numpy python3-scipy python3-pil python3-pytest
```

### 7.4. Quyền truy cập cổng nối tiếp và tay cầm

```bash
sudo usermod -aG dialout,input $USER
```

Đăng xuất rồi đăng nhập lại (hoặc khởi động lại) để quyền có hiệu lực.

### 7.5. Tải mã nguồn và build

> Mã nguồn dùng đường dẫn cố định `~/robot_4wd_ws`, vì vậy hãy clone vào đúng thư mục này.

```bash
git clone https://github.com/toannguyenquoc2301/robot_4wd_ws ~/robot_4wd_ws
cd ~/robot_4wd_ws
source /opt/ros/jazzy/setup.bash

# Cài các phụ thuộc còn thiếu theo package.xml
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build
chmod +x run_robot.sh

# Tự nạp môi trường mỗi khi mở terminal
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/robot_4wd_ws/install/local_setup.bash" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=20" >> ~/.bashrc
source ~/.bashrc
```

`ROS_DOMAIN_ID=20` trùng với giá trị trong `run_robot.sh`. Mọi máy cần thấy topic của robot (ví dụ máy tính chạy RViz từ xa)
phải dùng cùng giá trị này và cùng mạng LAN.

---

## 8. Cấu hình phần cứng lần đầu

### 8.1. Khai báo cổng USB

Cắm bo điều khiển và lidar vào Pi, rồi xem tên cố định của từng cổng:

```bash
ls -l /dev/serial/by-id/
```

- Dòng chứa `CP2102_USB_to_UART` (không có chữ N) là **bo điều khiển** → `motor_port`.
- Dòng chứa `CP2102N` là **lidar** → `lidar_port`.

Sửa hai dòng tương ứng trong `src/yahboom_4wd/config/hardware.yaml`, rồi build lại gói:

```bash
nano ~/robot_4wd_ws/src/yahboom_4wd/config/hardware.yaml
cd ~/robot_4wd_ws && colcon build --packages-select yahboom_4wd
```

Dùng đường dẫn `/dev/serial/by-id/...` thay vì `/dev/ttyUSB0` để không bị lẫn cổng khi cắm lại USB.

### 8.2. Các khoá trong `hardware.yaml`

| Khoá | Ý nghĩa | Giá trị mẫu |
|---|---|---|
| `motor_port`, `lidar_port` | Đường dẫn cổng nối tiếp cố định | `/dev/serial/by-id/...` |
| `left_channels`, `right_channels` | Kênh động cơ mỗi bên; số âm để đảo chiều | `[1, 2]`, `[3, 4]` |
| `meters_per_count` | Mét mỗi xung encoder, M1..M4 (do hiệu chuẩn ghi) | tự động |
| `track_width` | Khoảng cách hiệu dụng giữa hai phía, mét (do hiệu chuẩn ghi) | tự động |
| `wheel_diameter_mm` | Đường kính bánh | `60.0` |
| `lidar_pose` | Vị trí tâm quét so với `base_link`: `[x, y, z, roll, pitch, yaw]` (m, rad) | xem bên dưới |
| `footprint` | Biên dạng an toàn của robot nhìn từ trên xuống, mét | 240 × 200 mm |
| `max_pwm` | PWM lớn nhất gửi xuống bo | `120` |
| `max_linear`, `max_angular` | Giới hạn vận tốc (m/s, rad/s) | `0.14`, `0.4` |
| `start_pwm`, `turn_start_pwm` | Mức PWM khởi động ban đầu khi đi thẳng / xoay tại chỗ (tự học lại khi chạy) | `35`, `60` |
| `model_shrink` | Mô hình RViz nhỏ hơn footprint bao nhiêu mét mỗi chiều (chỉ hình vẽ) | `0.035` |

**Đo `lidar_pose`:** `base_link` nằm ở tâm xe, trên mặt sàn; trục x hướng về phía trước, y sang trái, z lên trên.
Theo bản vẽ, tâm lidar cách mép trước 50 mm nên `x ≈ 0.115 − 0.050 = 0.065 m`. `yaw = π` nếu đầu đọc của lidar
quay về phía sau xe. Cách kiểm tra: đặt một hộp trước mũi xe, chạy chế độ quét bản đồ (mục 10.3), chấm scan của hộp
trên RViz phải nằm trước mô hình robot. Lái xoay tại chỗ: tường trên RViz phải đứng yên, không xoay theo xe.

### 8.3. Kiểm tra từng thiết bị

```bash
# Chỉ chạy lidar và bo điều khiển, động cơ bị khoá (không quay)
ros2 launch yahboom_4wd robot.launch.py mode:=check \
  hardware:=$HOME/robot_4wd_ws/src/yahboom_4wd/config/hardware.yaml

# Ở terminal khác
ros2 topic hz /scan              # khoảng 10 Hz
ros2 topic echo /wheel_counts    # quay tay từng bánh, số xung phải thay đổi

# Kiểm tra riêng tay cầm: in mã nút và D-pad (dừng lệnh trên trước)
ros2 run yahboom_4wd gamepad --diagnose
```

---

## 9. Hiệu chuẩn encoder

Chỉ cần làm một lần cho mỗi robot, hoặc khi thay bánh, thay động cơ.

1. Đánh dấu vạch xuất phát và vạch đích cách nhau đúng **1 m** trên sàn.
2. Chạy:

   ```bash
   ros2 run yahboom_4wd calibrate --distance 1.0
   ```

3. Đặt xe ở vạch xuất phát, nhấn **Enter** khi xe đứng yên.
4. **Chặng thẳng:** giữ D-pad **Lên** để lái thẳng tới vạch đích, nhả nút, bấm **A**.
5. **Chặng xoay:** giữ D-pad **Trái** để xoay xe tại chỗ **ngược chiều kim đồng hồ đúng một vòng**, nhả nút, bấm **A**.
6. Kết quả được ghi vào `~/robot_4wd_ws/yahboom_state/hardware.yaml`.

Phần mềm chỉ ghi file khi cả hai chặng hợp lệ (mỗi bánh thay đổi ít nhất 10 xung, bên trái lùi và bên phải tiến
khi xoay, khoảng cách hiệu dụng trong khoảng 0,05–0,8 m).

---

## 10. Vận hành

### 10.1. Lệnh chạy

```bash
cd ~/robot_4wd_ws
./run_robot.sh            # đã có bản đồ: mở bản đồ cũ và vào chế độ điều hướng
./run_robot.sh mapping    # bắt đầu quét bản đồ mới
```

### 10.2. Tay cầm

| Nút | Chức năng |
|---|---|
| **D-pad Lên / Xuống** | Tiến / lùi (lùi bằng 50 % tốc độ tiến) |
| **D-pad Trái / Phải** | Xoay tại chỗ |
| **Lên/Xuống + Trái/Phải** | Đi cong |
| **L1 / R1** | Giảm / tăng mức tốc độ lái tay: 40 %, 70 %, 100 % |
| **Y** | Bắt đầu quét bản đồ mới (ở mọi trạng thái) |
| **X** | Khi quét: lưu bản đồ. Khi điều hướng: xác nhận các điểm đã chọn. Khi tạm dừng: chạy tiếp |
| **B** | Khi đang chạy lộ trình: tạm dừng chặng hiện tại. Khi tạm dừng hoặc đang chọn điểm: xoá danh sách điểm |
| **A** | Chốt từng chặng khi hiệu chuẩn |

Nhả hết D-pad là robot dừng ngay. Vừa kết nối tay cầm phải nhả hết nút một lần thì mới lái được.
Tên nút theo mã Linux (`BTN_X`, `BTN_Y`…); xem nút vật lý tương ứng bằng `ros2 run yahboom_4wd gamepad --diagnose`.

### 10.3. Quy trình quét bản đồ

1. `./run_robot.sh mapping` (hoặc bấm **Y**). RViz mở bản đồ đang được tạo.
2. Lái robot chậm bằng D-pad đi hết khu vực, để lidar quét kín tường và đồ vật. Nên đi một vòng khép kín để SLAM đóng vòng lặp (loop closure).
3. Bấm **X**. Robot dừng 0,65 s, lưu bản đồ, lọc nhiễu, rồi tự chuyển sang điều hướng với vị trí ban đầu là chỗ đang đứng.

### 10.4. Quy trình chạy lộ trình

1. Nếu mở bản đồ cũ: dùng **2D Pose Estimate** trên RViz để đặt vị trí và hướng hiện tại của robot.
2. Dùng **Publish Point** trên RViz, click lần lượt các điểm cần đi. Các điểm hiện số thứ tự 1, 2, 3…
3. Bấm **X** trên tay cầm. Robot đi qua từng điểm theo thứ tự và **dừng tại điểm cuối**.
4. Khi bị chặn lâu, robot tự xử lý (mục 11.5). Muốn dừng giữa chừng: **B**; chạy tiếp: **X**.

### 10.5. Theo dõi khi chạy

Mỗi giây, `workflow` in một dòng nhật ký:

```text
Chặng 2 | Nav2 0.120,0.035 | sau chống va chạm 0.120,0.035 | tốc độ bánh 0.118,0.117,0.125,0.124 | PWM [104, 103, 109, 108]
```

| Hiện tượng | Ý nghĩa |
|---|---|
| Cột `Nav2` bằng 0 | Planner/controller không ra lệnh (không có đường, đang hồi phục) |
| `Nav2` khác 0 nhưng `sau chống va chạm` bằng 0 | Collision monitor đang hãm vì vật cản phía trước |
| Hai cột đầu khác 0 nhưng `tốc độ bánh` bằng 0 | Vấn đề ở tầng động cơ: nguồn, dây, firmware, ma sát |

---

## 11. Thuật toán (tóm tắt)

Phần này trình bày ngắn gọn. Công thức đầy đủ ở [docs/thuat-toan.md](docs/thuat-toan.md).

### 11.1. Điều khiển động cơ và odometry

- **Động học vi sai:** $v_{L,R} = v \mp \omega \frac{W}{2}$, với $W$ là khoảng cách hiệu dụng đo khi hiệu chuẩn.
- **PI tốc độ từng bánh (20 Hz):** PWM = feedforward + $K_p e$ + $K_i \int e\ dt$ ($K_p = 300$, $K_i = 2000$),
  chống bão hoà tích phân, giới hạn tăng PWM 400/s.
- **Bù ma sát tĩnh tự học:** bánh có lệnh mà encoder chưa quay thì PWM được đẩy nhanh từ khoảng 90 % mức khởi động
  đã học; khi bánh bắt đầu quay, mức khởi động được cập nhật. Trên mô hình động cơ có ma sát, bánh quay sau khoảng
  0,2 s thay vì 2–3 s khi lệnh nhỏ.
- **Odometry:** $\Delta s = \frac{\Delta_L + \Delta_R}{2}$, $\Delta\theta = \frac{\Delta_R - \Delta_L}{W}$, tích phân theo góc giữa bước.
- **Watchdog:** dừng động cơ nếu mất lệnh quá 0,35 s, mất encoder quá 0,5 s, hoặc bo báo lỗi.

### 11.2. Lập bản đồ và định vị

- **SLAM Toolbox:** khớp scan tương quan (correlative scan matching), đồ thị tư thế, đóng vòng lặp trong bán kính 3 m,
  tối ưu bằng Ceres (Levenberg–Marquardt, hàm mất mát Huber). Bản đồ 5 cm mỗi ô.
- **Lọc bản đồ:** chỉ xoá ô chiếm đơn lẻ có vòng bán kính 2 ô xung quanh hoàn toàn trống; tường và vật nhiều ô giữ nguyên.
- **AMCL:** bộ lọc hạt 700–2 500 hạt, số hạt thích nghi theo KLD, mô hình cảm biến *likelihood field*,
  cập nhật mỗi khi đi 3 cm hoặc quay 0,04 rad.

### 11.3. Costmap

| Lớp | Global costmap (lập đường) | Local costmap (bám đường) |
|---|---|---|
| Độ phân giải | 2,5 cm (từ `/map_planning`) | 5 cm, cửa sổ 3 × 3 m quanh robot |
| Tần số cập nhật | 5 Hz | 10 Hz |
| Static layer | Bản đồ đã lưu | không |
| Obstacle layer | Lidar: đánh dấu tới 3,5 m, xoá theo tia tới 4 m | như global |
| Denoise layer | không | Bỏ chấm lidar lẻ |
| Inflation | Bán kính 0,42 m | Bán kính 0,35 m |

### 11.4. Lập đường và bám đường

- **Smac Planner 2D:** A* 8 hướng trên global costmap; chi phí bước tăng theo chi phí ô (hệ số 8) nên đường ưu tiên đi
  giữa lối, tránh xa tường; không đi vào vùng chưa biết; mỗi lần tính tối đa 0,4 s.
- **Regulated Pure Pursuit (mặc định):** bám điểm nhìn trước 0,2 m, độ cong $\kappa = 2y/L^2$; tự giảm tốc khi cua gắt,
  khi gần vật cản và khi sắp tới đích; xoay tại chỗ khi lệch hướng quá 0,6 rad.
- **MPPI (tuỳ chọn):** mỗi chu kỳ lấy mẫu 700 chuỗi lệnh trong 2,5 s tới, chấm điểm bằng các critic
  (vật cản, bám đường, tới đích, ưu tiên đi tiến) và lấy trung bình có trọng số softmax.

### 11.5. Xử lý vật cản động: bốn tầng

| Tầng | Cơ chế | Thời gian phản ứng |
|---|---|---|
| 1. Cảm nhận | Obstacle layer đánh dấu vật mới, xoá ô trống theo tia lidar | ~0,1 s |
| 2. Phản xạ an toàn | **Collision monitor** mô phỏng footprint theo lệnh hiện tại; nếu sẽ va trong 0,6 s thì hạ tốc tỉ lệ, sát quá thì dừng | ~50 ms |
| 3. Lập lại đường | **Behavior tree** kiểm tra 2 lần/giây: đường cũ bị chặn hẳn (`IsPathValid`) hoặc đã dùng quá 2 s thì gọi planner vẽ đường vòng | 0,5–2 s |
| 4. Hồi phục và thử lại | Xoá costmap, chờ 2 s, chờ thêm 3 s, tối đa 30 vòng; sau đó `workflow` tự gửi lại đúng đích 3 lần (cách 4 s) rồi mới tạm dừng | vài giây đến vài phút |

Đường toàn cục **không** được tính lại liên tục theo người đi qua lại, nhờ vậy robot không bị lắc trái phải.
Đích luôn được giữ nguyên trong mọi lần thử lại.

### 11.6. Điều phối lộ trình

- Hướng của mỗi điểm đích được đặt theo hướng di chuyển tới nó, để robot không phải xoay vô ích khi đến nơi.
- Điểm nằm **sau lưng** robot (lệch hơn khoảng 148°) và gần (≤ 0,7 m) thì robot **lùi thẳng** tới, thay vì quay đầu.
- Chặng thường chỉ kiểm tra vị trí (sai số 10 cm).

---

## 12. Tinh chỉnh nhanh

Các tham số Nav2 chỉnh được khi đang chạy:

```bash
ros2 run rqt_reconfigure rqt_reconfigure                       # giao diện
ros2 param set /controller_server FollowPath.desired_linear_vel 0.13
```

Đổi bộ bám đường khi đang chạy (áp dụng ngay):

```bash
Q="--qos-durability transient_local --qos-reliability reliable"
ros2 topic pub -1 $Q /controller_selector std_msgs/msg/String "{data: FollowPathMPPI}"   # MPPI
ros2 topic pub -1 $Q /controller_selector std_msgs/msg/String "{data: FollowPath}"       # RPP
```

| Muốn | Chỉnh |
|---|---|
| Robot chạy nhanh hơn | `FollowPath.desired_linear_vel` (≤ `max_linear`) |
| Phản ứng nhanh hơn khi người đứng chắn | `PathExpiringTimer seconds` trong `config/waypoint.xml` |
| Ít dừng lại xoay tại chỗ | `FollowPath.rotate_to_heading_min_angle` tăng |
| Đi sát vật cản mà không bị chậm | `FollowPath.cost_scaling_dist` giảm |
| Dừng sớm hoặc muộn hơn trước người | `collision_monitor.FootprintApproach.time_before_collision` |
| Đi qua cửa hẹp | Giảm `inflation_radius` của local costmap |

Bảng đầy đủ: [docs/tinh-chinh-tham-so.md](docs/tinh-chinh-tham-so.md).

---

## 13. Mô phỏng 2D trên máy tính

Thư mục `simulator/` là một trình mô phỏng độc lập viết bằng Python (không cần ROS), chạy trên Windows, Linux, macOS.
Nó tái hiện cùng chuỗi xử lý: lidar giả lập, costmap, A*, RPP/MPPI, collision monitor, hồi phục và lộ trình nhiều điểm.
Người dùng vẽ thêm hộp, trụ, tường, người đi lại bằng chuột để thử thuật toán trước khi chạy xe thật.

![Trình mô phỏng 2D](docs/images/mo-phong-2d.png)

```bash
cd simulator
python -m venv .venv
# Windows: .venv\Scripts\activate      Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python -m sim
```

Hướng dẫn chi tiết: [docs/mo-phong.md](docs/mo-phong.md).

---

## 14. Kiểm thử

```bash
# Gói ROS 2
cd ~/robot_4wd_ws
colcon test --packages-select yahboom_4wd
colcon test-result --verbose

# Hoặc chạy trực tiếp
source install/local_setup.bash
python3 -m pytest -q src/yahboom_4wd/test

# Trình mô phỏng
cd simulator && python -m pytest -q
```

Các test bao phủ: PI tốc độ bánh và bù ma sát, dừng an toàn, lộ trình nhiều điểm, tạm dừng và tự thử lại, tay cầm D-pad
(tăng tốc mềm, nhả là dừng, khoá an toàn), cấu hình Nav2 chống kẹt, bản đồ lập đường không làm méo tường,
mô hình URDF và cấu hình RViz.

---

## 15. Xử lý sự cố

| Hiện tượng | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| `Chưa có hiệu chuẩn hợp lệ` khi chạy | Chưa hiệu chuẩn | Chạy `ros2 run yahboom_4wd calibrate` (mục 9) |
| `Yahboom đang chạy` | Phiên cũ chưa thoát | Đóng terminal cũ hoặc `pkill -f yahboom_4wd` |
| Không có `/scan` | Sai `lidar_port`, thiếu quyền `dialout` | Kiểm tra `ls -l /dev/serial/by-id/`, mục 7.4 |
| Động cơ không chạy, log báo chưa `ready` | Bo chưa gửi `# STATUS ... ready=1`, sai `motor_port`, firmware khác giao thức | Xem [docs/giao-thuc-bo-dieu-khien.md](docs/giao-thuc-bo-dieu-khien.md) |
| Tay cầm không phản hồi | Thiếu quyền `input`, đầu thu lỗi nhận dạng | `sudo python3 ~/robot_4wd_ws/recover_gamepad.py`; xem mã nút bằng `--diagnose` |
| Một bánh quay ngược | Đấu dây ngược | Ghi số âm cho kênh đó trong `left_channels`/`right_channels` |
| Robot đi lệch, quay không đủ góc | Hiệu chuẩn cũ hoặc sai | Hiệu chuẩn lại trên sàn thật |
| Vật cản trên RViz lệch khi xe quay | `lidar_pose` chưa đúng | Đo lại vị trí và hướng lidar (mục 8.2) |
| Robot định vị sai sau khi mở bản đồ cũ | Chưa đặt vị trí ban đầu | Dùng **2D Pose Estimate** đúng chỗ và hướng |
| Không thấy topic từ máy khác | Khác `ROS_DOMAIN_ID` hoặc khác mạng | Đặt `export ROS_DOMAIN_ID=20` trên cả hai máy |
| Không lập được đường qua cửa hẹp | Inflation quá lớn so với lối đi | Giảm `inflation_radius` (mục 12) |

---

## 16. Giới hạn hiện tại và hướng phát triển

**Giới hạn**

- Lidar 2D chỉ thấy vật nằm trong mặt phẳng quét: vật thấp hơn lidar (dây điện, chân ghế mảnh), vật trong suốt
  (kính) hoặc phản xạ mạnh có thể không được phát hiện.
- Tốc độ tối đa khoảng 0,14 m/s, phù hợp môi trường chung với người nhưng chưa tối ưu cho quãng đường dài.
- Chưa dùng IMU trên bo điều khiển; hướng xe dựa vào encoder và lidar nên có thể trôi ở nơi ít đặc điểm (hành lang dài, phòng trống).
- Bánh Mecanum đang điều khiển kiểu vi sai, chưa tận dụng khả năng đi ngang.

**Hướng phát triển**

1. **Kết hợp IMU 6 trục** của bo ESP32: gửi thêm vận tốc góc qua giao thức nối tiếp, dùng EKF (`robot_localization`)
   trộn với odometry encoder để hướng xe ổn định hơn.
2. **Điều khiển toàn hướng:** động học Mecanum đầy đủ ($v_x, v_y, \omega$) và mô hình `Omni` của MPPI, cho phép
   trượt ngang để né người thay vì quay đầu.
3. **Bộ làm mượt vận tốc** (`velocity_smoother`) giữa controller và động cơ để dùng MPPI êm hơn.
4. **Lưu và gọi lại lộ trình** có tên (ví dụ "tuần tra sáng") thay vì chọn điểm mỗi lần.
5. **Camera** để nhận diện người, vật cản thấp, mã QR tại điểm dừng.

---

## 17. Giấy phép

Mã nguồn gói `yahboom_4wd`, trình mô phỏng và tài liệu phát hành theo giấy phép **MIT** (xem [LICENSE](LICENSE)).
Driver `src/sllidar_ros2` giữ nguyên giấy phép gốc của nhà sản xuất, xem `src/sllidar_ros2/LICENSE`.

Tác giả: **Nguyen Quoc Toan**.
