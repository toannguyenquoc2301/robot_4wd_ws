# Thuật toán chi tiết

Tài liệu mô tả từng thuật toán trong hệ thống, đi từ tầng thấp nhất (động cơ) lên tầng cao nhất (điều phối lộ trình).
Mỗi mục nêu: bài toán, cơ chế, công thức, tham số đang dùng và file cấu hình tương ứng.

Ký hiệu chung: $v$ là vận tốc tịnh tiến (m/s), $\omega$ là vận tốc góc (rad/s), $W$ là khoảng cách hiệu dụng giữa
hai phía bánh (m), $\Delta t$ là chu kỳ điều khiển (s).

---

## Mục lục

1. [Động học vi sai](#1-động-học-vi-sai)
2. [Điều khiển tốc độ từng bánh](#2-điều-khiển-tốc-độ-từng-bánh)
3. [Odometry](#3-odometry)
4. [Hiệu chuẩn encoder](#4-hiệu-chuẩn-encoder)
5. [Lập bản đồ: SLAM Toolbox](#5-lập-bản-đồ-slam-toolbox)
6. [Hậu xử lý bản đồ](#6-hậu-xử-lý-bản-đồ)
7. [Định vị: AMCL](#7-định-vị-amcl)
8. [Costmap](#8-costmap)
9. [Lập đường: Smac Planner 2D](#9-lập-đường-smac-planner-2d)
10. [Bám đường: Regulated Pure Pursuit](#10-bám-đường-regulated-pure-pursuit)
11. [Bám đường tuỳ chọn: MPPI](#11-bám-đường-tuỳ-chọn-mppi)
12. [Chống va chạm: Collision Monitor](#12-chống-va-chạm-collision-monitor)
13. [Behavior tree điều hướng](#13-behavior-tree-điều-hướng)
14. [Điều phối lộ trình và tự thử lại](#14-điều-phối-lộ-trình-và-tự-thử-lại)
15. [Tay cầm D-pad](#15-tay-cầm-d-pad)
16. [Chuỗi phản ứng khi gặp vật cản động](#16-chuỗi-phản-ứng-khi-gặp-vật-cản-động)

---

## 1. Động học vi sai

Robot có 4 bánh, hai bánh cùng phía nhận cùng một vận tốc đích. Với lệnh $(v, \omega)$:

```math
v_L = v - \omega \frac{W}{2}, \qquad v_R = v + \omega \frac{W}{2}
```

Nếu một phía vượt giới hạn $v_{max}$ (`max_linear`), cả hai được chia cùng một hệ số để **giữ nguyên độ cong** quỹ đạo:

```math
s = \max\left(1, \frac{|v_L|}{v_{max}}, \frac{|v_R|}{v_{max}}\right), \qquad v_L \leftarrow \frac{v_L}{s}, \quad v_R \leftarrow \frac{v_R}{s}
```

**Vì sao $W$ lớn hơn khoảng cách bánh thật?** Bánh Mecanum (và mọi xe 4 bánh lái kiểu vi sai) bị trượt ngang khi xoay.
Bánh phải quay nhiều hơn lý thuyết mới xoay được một vòng, tương đương một khoảng cách "hiệu dụng" lớn hơn.
Trên robot mẫu, $W \approx 0{,}354$ m trong khi tâm hai bánh cách nhau 0,167 m. Giá trị này do phép hiệu chuẩn đo trực tiếp (mục 4).

File: `src/yahboom_4wd/yahboom_4wd/motion_bridge.py` (`speed_pwm`).

---

## 2. Điều khiển tốc độ từng bánh

Vòng điều khiển chạy trên Raspberry Pi ở 20 Hz (`motion_bridge` → `wheel_speed.py`). Bo ESP32 chỉ nhận PWM và trả về số xung.

### 2.1. Đo tốc độ

Mỗi gói encoder mang mốc thời gian $t$ (ms) và số xung tích luỹ $c_i$ của 4 bánh. Hiệu số xung được tính có xử lý tràn số 32-bit:

```math
\Delta c_i = \big((c_i - c_i^{prev} + 2^{31}) \bmod 2^{32}\big) - 2^{31}
```

```math
d_i = \Delta c_i \cdot k_i, \qquad \hat v_i = \frac{d_i}{\Delta t}
```

với $k_i$ là hệ số mét/xung của bánh $i$ (`meters_per_count`, có dấu).

### 2.2. PI với feedforward

Với vận tốc đích $v_i^{\ast}$, dấu $\sigma = \mathrm{sign}(v_i^{\ast})$, sai số được quy về chiều chuyển động:

```math
e = (v_i^{\ast} - \hat v_i)\,\sigma
```

```math
u_{ff} = P_k + (P_{max} - P_k)\,\min\!\left(1, \frac{|v_i^{\ast}|}{v_{max}}\right)
```

```math
u = u_{ff} + K_p\, e + I, \qquad I \leftarrow I + K_i\, e\, \Delta t
```

- $P_{max}$ = `max_pwm` (120), $K_p = 300$, $K_i = 2000$.
- $P_k$ là mức bù **ma sát động** (bằng 50 % mức khởi động đã học, mục 2.3).
- **Chống bão hoà tích phân (conditional integration):** chỉ cập nhật $I$ khi $u$ còn trong $[0, P_{max}]$,
  hoặc khi sai số đang kéo $u$ quay lại khoảng đó.
- Tích phân được đặt lại khi vận tốc đích về 0 hoặc đổi chiều.
- **Giới hạn gia tốc PWM:** $u_k \le u_{k-1} + 400\ \Delta t$. Chỉ giới hạn khi tăng; giảm và dừng áp dụng ngay để an toàn.

### 2.3. Bù ma sát tĩnh tự học

**Bài toán:** khi xe đứng yên trước vật cản rồi chạy lại, lệnh thường rất nhỏ (bộ bám đường tăng tốc dần, collision monitor hãm).
Với lệnh nhỏ, $u_{ff}$ chỉ khoảng 10–20, không thắng được ma sát tĩnh. Bánh đứng im cho tới khi tích phân cộng dồn đủ,
mất 2–3 s, nên xe trông như "đứng chết".

**Cơ chế:** gọi $B_m$ là mức khởi động đã học, với $m \in \lbrace \text{thẳng}, \text{xoay} \rbrace$
(xoay khi $v_L v_R < 0$). Khởi tạo bằng `start_pwm` (35) và `turn_start_pwm` (60).

Khi bánh có lệnh nhưng chưa quay ($\hat v_i \sigma < 0{,}004$ m/s):

```math
b_i \leftarrow \min\big(P_{max},\ \max(b_i,\ 0{,}9\,B_m) + 300\,\Delta t\big), \qquad u \leftarrow \max(u, b_i)
```

Ngay khi encoder báo bánh đã quay, mức PWM vừa dùng được học lại và xoá tăng cường:

```math
B_m \leftarrow 0{,}7\,B_m + 0{,}3\,u_{k-1}, \qquad b_i \leftarrow 0
```

Kết quả trên mô hình động cơ có ma sát tĩnh (cần PWM 65 khi đi thẳng, 95 khi xoay):

| Lệnh | Không bù | Có bù tự học |
|---|---|---|
| Đi thẳng 0,01 m/s | bánh quay sau 2,65 s | 0,20 s |
| Xoay 0,1 rad/s | 2,10 s | 0,25 s |
| Xoay 0,05 rad/s | không quay trong 4 s | 0,25 s |

Đặt `start_pwm` và `turn_start_pwm` bằng 0 thì bộ điều khiển trở về PI thuần.

### 2.4. Chế độ vòng hở khi quét bản đồ

Khi quét bản đồ, PWM tỉ lệ trực tiếp với lệnh, không qua PI:

```math
u = P_{low} + (P_{max} - P_{low})\,|d|, \qquad d \in [-1, 1]
```

với $P_{low} = \max(P_{min},\ P_{start})$, trong đó $P_{min}$ là `min_pwm` và $P_{start}$ là `start_pwm` (đi thẳng) hoặc `turn_start_pwm` (xoay tại chỗ), để lệnh nhỏ từ D-pad vẫn làm bánh quay.

### 2.5. Watchdog an toàn

PWM bị ép về 0 khi có một trong các điều kiện:

| Điều kiện | Ngưỡng |
|---|---|
| Không có lệnh vận tốc mới | 0,35 s |
| Không có dữ liệu encoder | 0,5 s |
| Bo chưa báo sẵn sàng (`ready=1`) hoặc báo lỗi `# ERR` | ngay lập tức |
| Chế độ kiểm tra (`enable_motion: false`) | luôn luôn |

---

## 3. Odometry

Từ quãng đường từng bánh, lấy trung bình hai bánh mỗi phía:

```math
\Delta_L = \frac{d_{L1} + d_{L2}}{2}, \qquad \Delta_R = \frac{d_{R1} + d_{R2}}{2}
```

```math
\Delta s = \frac{\Delta_L + \Delta_R}{2}, \qquad \Delta\theta = \frac{\Delta_R - \Delta_L}{W}
```

Tích phân theo **góc giữa bước** (chính xác hơn Euler khi xe vừa đi vừa quay):

```math
x \leftarrow x + \Delta s \cos\!\left(\theta + \tfrac{\Delta\theta}{2}\right), \quad
y \leftarrow y + \Delta s \sin\!\left(\theta + \tfrac{\Delta\theta}{2}\right), \quad
\theta \leftarrow \theta + \Delta\theta
```

Kết quả được xuất lên `/odom` và TF `odom → base_link`. Phương sai hướng (0,10) đặt lớn hơn phương sai vị trí (0,02),
vì bánh trượt khi xoay làm góc kém tin cậy hơn quãng đường. AMCL và SLAM dùng lidar để sửa sai lệch này.

---

## 4. Hiệu chuẩn encoder

Lệnh: `ros2 run yahboom_4wd calibrate --distance D`.

**Chặng thẳng** (đi đúng $D$ mét): với $\Delta c_i$ là số xung từng bánh,

```math
k_i = \frac{D}{\Delta c_i}
```

Dấu của $k_i$ tự phản ánh chiều đếm của encoder, nên không cần biết encoder đếm lên hay xuống khi xe tiến.

**Chặng xoay** (xoay tại chỗ ngược chiều kim đồng hồ đúng $2\pi$):

```math
W = \frac{\Delta_R - \Delta_L}{2\pi}
```

**Điều kiện hợp lệ:** mọi bánh thay đổi ít nhất 10 xung; khi xoay, phía trái lùi ($\Delta_L < 0$) và phía phải tiến
($\Delta_R > 0$); $0{,}05 \le W \le 0{,}8$ m. File cấu hình chỉ được ghi khi cả hai chặng hợp lệ.

---

## 5. Lập bản đồ: SLAM Toolbox

Cấu hình: `config/slam.yaml`, chế độ `mapping`, chạy trực tuyến không đồng bộ (online async).

### 5.1. Khớp scan tương quan (correlative scan matching)

Với mỗi scan mới, SLAM tìm tư thế $\mathbf{x} = (x, y, \theta)$ cực đại hoá độ trùng khớp giữa các điểm scan và bản đồ cục bộ:

```math
\mathbf{x}^{\ast} = \arg\max_{\mathbf{x} \in \mathcal{S}} \sum_{j} M\big(T_{\mathbf{x}}\, \mathbf{p}_j\big)
```

- $\mathbf{p}_j$: điểm scan; $T_{\mathbf{x}}$: phép biến đổi theo tư thế thử; $M$: bản đồ xác suất chiếm chỗ đã làm mờ.
- $\mathcal{S}$: cửa sổ tìm quanh dự đoán từ odometry, kích thước 0,5 m (`correlation_search_space_dimension`).
- Tìm thô trên lưới thưa, rồi tinh chỉnh quanh nghiệm tốt nhất.

Chỉ xử lý scan mới khi robot đã đi ≥ 5 cm hoặc quay ≥ 0,04 rad, để giảm tải CPU và tránh nút thừa.

### 5.2. Đồ thị tư thế và đóng vòng lặp

Mỗi scan được khớp trở thành một nút; ràng buộc giữa các nút là phép biến đổi tương đối đo được.
Khi robot quay lại khu vực cũ (tìm trong bán kính 3 m), SLAM khớp scan hiện tại với scan cũ để tạo **ràng buộc đóng vòng**.
Toàn bộ đồ thị được tối ưu:

```math
\min_{\mathbf{x}_1..\mathbf{x}_n} \sum_{(i,j)} \rho\Big(\mathbf{e}_{ij}^\top \Omega_{ij}\, \mathbf{e}_{ij}\Big)
```

- $\mathbf{e}_{ij}$: sai lệch giữa phép biến đổi đo được và phép biến đổi suy ra từ hai tư thế.
- $\Omega_{ij}$: ma trận thông tin (độ tin cậy) của ràng buộc.
- $\rho$: hàm mất mát **Huber**, giảm ảnh hưởng của ràng buộc sai.
- Bộ giải: **Ceres**, Levenberg–Marquardt với `SPARSE_NORMAL_CHOLESKY`.

Bản đồ xuất ra có độ phân giải 5 cm, cập nhật mỗi 1 s, tầm lidar dùng cho bản đồ tối đa 8 m.

---

## 6. Hậu xử lý bản đồ

### 6.1. Lọc điểm nhiễu đơn lẻ (`map_filter.py`)

Sau khi lưu, ảnh bản đồ ba trạng thái (trống / chiếm / chưa biết) được lọc **thận trọng**:

1. Gán nhãn thành phần liên thông 8 hướng cho các ô chiếm.
2. Một ô chỉ bị xoá khi: thuộc thành phần có **đúng 1 ô**, **và** toàn bộ 24 ô trong vòng 5 × 5 quanh nó đều là ô trống.

Tường dày mỏng bất kỳ, vật nhiều ô, ranh giới với vùng chưa biết đều được giữ nguyên.
Ảnh gốc được lưu trong `raw/`, và mỗi lần lọc luôn bắt đầu từ ảnh gốc.

### 6.2. Bản đồ lập đường (`map_display.py`)

- `/map_planning`: mỗi ô 5 cm được nhân thành 4 ô 2,5 cm, **không làm mượt, không đổi giá trị**.
  Global costmap dùng lưới mịn hơn này, nên vùng phình (inflation) quanh tường bám sát hình dạng thật,
  giúp đi qua lối hẹp chính xác hơn.
- `/map_display`: bản làm mượt nhẹ, chỉ để hiển thị trên RViz.

---

## 7. Định vị: AMCL

Cấu hình: `config/nav2.yaml`, mục `amcl`.

AMCL ước lượng phân bố tư thế robot bằng tập hạt $\lbrace (\mathbf{x}^{[m]}, w^{[m]}) \rbrace$.

### 7.1. Bước dự đoán (mô hình chuyển động vi sai)

Chuyển động odometry giữa hai lần cập nhật được tách thành *quay – tịnh tiến – quay* $(\delta_{r1}, \delta_t, \delta_{r2})$.
Mỗi hạt nhận một mẫu nhiễu có phương sai tỉ lệ với chuyển động:

```math
\hat\delta_{r1} = \delta_{r1} - \mathcal{N}\big(0,\ \alpha_1 \delta_{r1}^2 + \alpha_2 \delta_t^2\big), \quad
\hat\delta_t = \delta_t - \mathcal{N}\big(0,\ \alpha_3 \delta_t^2 + \alpha_4(\delta_{r1}^2 + \delta_{r2}^2)\big)
```

Tham số: $\alpha_1 = \alpha_2 = 0{,}18$, $\alpha_3 = \alpha_4 = 0{,}2$ (đặt khá lớn vì bánh trượt khi xoay).

### 7.2. Bước cập nhật (likelihood field)

Với mỗi tia lidar (lấy 120 tia), điểm cuối tia được chiếu lên bản đồ; $d$ là khoảng cách tới ô chiếm gần nhất:

```math
p(z \mid \mathbf{x}, m) = z_{hit}\, \frac{1}{\sqrt{2\pi}\sigma} e^{-d^2/2\sigma^2} + \frac{z_{rand}}{z_{max}}
```

với $z_{hit} = 0{,}7$, $z_{rand} = 0{,}2$, $\sigma = 0{,}15$ m. Trọng số hạt là tích xác suất các tia.
*Beam skip* bỏ qua những tia không khớp với đa số hạt (thường do vật cản động), tránh làm sai định vị.

### 7.3. Lấy mẫu lại thích nghi (KLD)

Số hạt thay đổi trong khoảng 700–2 500. Số hạt cần thiết được chọn sao cho sai số giữa phân bố mẫu và phân bố thật
không vượt $\varepsilon = 0{,}05$ với xác suất $1 - \delta = 0{,}99$:

```math
n = \frac{k-1}{2\varepsilon}\left(1 - \frac{2}{9(k-1)} + \sqrt{\frac{2}{9(k-1)}}\, z_{1-\delta}\right)^3
```

với $k$ là số ô lưới trạng thái có ít nhất một hạt. Khi robot chắc chắn về vị trí, ít hạt; khi mơ hồ, nhiều hạt.

AMCL chỉ cập nhật khi robot đi ≥ 3 cm hoặc quay ≥ 0,04 rad. Kết quả là TF `map → odom`.

---

## 8. Costmap

Costmap là lưới chi phí 0–254 dùng cho lập đường và bám đường. Mỗi lớp góp một phần, lớp sau ghi đè hoặc lấy giá trị lớn hơn.

### 8.1. Static layer

Đọc bản đồ đã lưu (global costmap dùng `/map_planning` 2,5 cm). Ô chiếm có chi phí 254 (`LETHAL`).

### 8.2. Obstacle layer (lidar)

Với mỗi tia lidar từ gốc $\mathbf{o}$ tới điểm cuối $\mathbf{p}$:

- **Xoá (raytrace):** mọi ô trên đoạn $\mathbf{o}\mathbf{p}$ (trong 4 m) được đặt về trống. Nhờ vậy khi người đi khỏi, ô của họ tự xoá.
- **Đánh dấu:** ô chứa $\mathbf{p}$ (trong 3,5 m) được đặt `LETHAL`.
- `observation_persistence: 0`: chỉ dùng scan mới nhất, phản ánh vật cản động ngay lập tức.

### 8.3. Denoise layer (chỉ local costmap)

Xoá các nhóm ô chiếm có ít hơn 2 ô liên thông (8 hướng), loại bỏ chấm lidar lẻ do nhiễu, tránh robot né "vật cản ma".

### 8.4. Inflation layer

Mọi ô cách vật cản gần nhất một khoảng $d$ nhận chi phí giảm theo hàm mũ:

```math
C(d) =
\begin{cases}
254 & d = 0 \\
253 & 0 < d \le r_{ins} \\
252\, e^{-\alpha\,(d - r_{ins})} & r_{ins} < d \le r_{inf} \\
0 & d > r_{inf}
\end{cases}
```

- $r_{ins}$: bán kính nội tiếp của footprint (robot chắc chắn va nếu tâm vào vùng này).
- $r_{inf}$: bán kính phình (0,42 m global, 0,35 m local); $\alpha$: `cost_scaling_factor` = 5.

Chi phí giảm dần giúp planner ưu tiên đi giữa lối, và giúp RPP tự giảm tốc khi đi sát vật cản.

---

## 9. Lập đường: Smac Planner 2D

Cấu hình: `planner_server.GridBased` trong `nav2.yaml`.

Thuật toán **A\*** trên lưới global costmap, mở rộng 8 hướng. Với ô hiện tại $n$ và ô kế $n'$:

```math
g(n') = g(n) + \ell(n, n')\,\Big(1 + \lambda\,\frac{C(n')}{252}\Big), \qquad f(n') = g(n') + h(n')
```

- $\ell$: độ dài bước (1 hoặc $\sqrt 2$ ô); $C$: chi phí costmap; $\lambda$ = `cost_travel_multiplier` = 8.
- $h$: khoảng cách Euclid tới đích (heuristic chấp nhận được, nên A\* cho đường tối ưu theo hàm chi phí trên).
- Ô có chi phí từ vùng nội tiếp trở lên và ô chưa biết (`allow_unknown: false`) không được đi qua.
- `tolerance: 0`: đường phải tới **đúng** điểm đích; giới hạn 0,4 s mỗi lần tính.

Hệ số $\lambda$ lớn khiến đường đi xa tường hơn một chút để đổi lấy an toàn và ít va quệt.

---

## 10. Bám đường: Regulated Pure Pursuit

Bộ bám đường mặc định (`FollowPath`), chạy 20 Hz.

### 10.1. Pure Pursuit

1. Chọn điểm nhìn trước (lookahead) trên đường, cách robot $L = 0{,}2$ m.
2. Biểu diễn điểm đó trong khung robot: $(x_l, y_l)$.
3. Độ cong của cung tròn đi qua robot và điểm nhìn trước:

```math
\kappa = \frac{2\, y_l}{x_l^2 + y_l^2}, \qquad \omega = v\,\kappa
```

### 10.2. Điều tiết vận tốc (regulation)

Bắt đầu từ $v = v_{des}$ = 0,12 m/s, lần lượt giảm theo ba yếu tố:

| Yếu tố | Quy tắc | Tham số |
|---|---|---|
| Độ cong | nếu bán kính cua $r = 1/|\kappa| < r_{min}$ thì $v \leftarrow v \cdot r / r_{min}$ | $r_{min}$ = 0,48 m |
| Gần vật cản | nếu khoảng cách tới vật cản suy từ chi phí costmap nhỏ hơn 0,22 m thì giảm $v$ tỉ lệ với khoảng cách | `cost_scaling_dist` |
| Gần đích | trong 0,3 m cuối, $v$ giảm tỉ lệ với quãng đường còn lại, không dưới 0,04 m/s | `approach_velocity_scaling_dist` |

Vận tốc không xuống dưới 0,045 m/s (trừ khi tới đích). Gia tốc góc giới hạn 1,8 rad/s².

### 10.3. Xoay về hướng đường

Nếu góc giữa hướng robot và hướng đường lớn hơn 0,6 rad, robot **xoay tại chỗ** với 0,32 rad/s rồi mới chạy.
Ngưỡng này đặt vừa phải để robot ít phải dừng lại xoay, vì xoay tại chỗ với bánh Mecanum tốn nhiều lực.

### 10.4. Vì sao tắt `use_collision_detection`

Nếu bật, RPP tự báo lỗi mỗi khi thấy vật cản trên cung đường phía trước, làm chặng thất bại dù planner sắp có đường mới.
Hệ thống giao việc an toàn cho **collision monitor** (mục 12) và việc vòng tránh cho **planner + behavior tree** (mục 13).

---

## 11. Bám đường tuỳ chọn: MPPI

Bộ điều khiển `FollowPathMPPI` (Model Predictive Path Integral), đổi sang được khi đang chạy.

Mỗi chu kỳ:

1. **Lấy mẫu:** sinh $K = 700$ chuỗi lệnh $V_k = U + \epsilon_k$ dài $T = 50$ bước, mỗi bước $\Delta t = 0{,}05$ s (nhìn trước 2,5 s).
   Nhiễu $\epsilon \sim \mathcal{N}(0, \mathrm{diag}(\sigma_v^2, \sigma_\omega^2))$, $\sigma_v = 0{,}05$, $\sigma_\omega = 0{,}2$.
   Mỗi chuỗi bị cắt theo giới hạn vận tốc và gia tốc.
2. **Mô phỏng:** tích phân động học vi sai cho từng chuỗi, được $K$ quỹ đạo.
3. **Chấm điểm:** $J_k = \sum_c J_c(\text{quỹ đạo}_k)$ với các critic:

| Critic | Phạt |
|---|---|
| `CostCritic` | Đi qua ô có chi phí costmap cao; quỹ đạo va chạm bị phạt rất lớn |
| `PathAlignCritic`, `PathFollowCritic`, `PathAngleCritic` | Lệch khỏi đường toàn cục, không tiến dọc đường, sai hướng so với đường |
| `GoalCritic`, `GoalAngleCritic` | Xa đích, sai hướng đích (khi đã gần đích) |
| `PreferForwardCritic` | Đi lùi |
| `ConstraintCritic` | Vượt giới hạn động học |

4. **Kết hợp:** trung bình có trọng số softmax

```math
w_k = \frac{\exp\!\big(-\tfrac{1}{\lambda}(J_k - J_{min})\big)}{\sum_j \exp\!\big(-\tfrac{1}{\lambda}(J_j - J_{min})\big)}, \qquad U \leftarrow \sum_k w_k V_k
```

5. Gửi lệnh đầu tiên của $U$, dịch chuỗi sang trái để làm nghiệm khởi tạo cho chu kỳ sau.

**Ưu điểm:** tự lách vật cản cục bộ mà không cần chờ planner. **Nhược điểm trên robot này:** lệnh dao động nhẹ
giữa các chu kỳ; với động cơ tốc độ thấp có ma sát lớn, dao động làm xe chạy giật. Vì vậy RPP là mặc định.

---

## 12. Chống va chạm: Collision Monitor

Nằm giữa bộ bám đường (`/cmd_vel_nav`) và động cơ (`/cmd_vel`). Chế độ **approach**:

1. Lấy footprint robot và các điểm lidar mới nhất.
2. Giả sử robot giữ nguyên lệnh $(v, \omega)$, mô phỏng footprint tiến theo thời gian với bước 0,05 s.
3. Tìm thời điểm $t_c$ sớm nhất footprint chứa ít nhất 2 điểm lidar.
4. Nếu $t_c < T_b$ ($T_b$ = `time_before_collision` = 0,6 s), giảm vận tốc theo tỉ lệ để thời gian tới va chạm
   không nhỏ hơn $T_b$. Khi vật cản sát robot, hệ số về 0 và robot dừng.

Lớp này phản ứng trong một chu kỳ lệnh (khoảng 50 ms), độc lập với planner, nên là **lớp an toàn cuối cùng**.

---

## 13. Behavior tree điều hướng

Cấu hình: `config/waypoint.xml` (chặng thường), `config/reverse.xml` (chặng lùi), `config/home.xml` (có kiểm tra hướng).

```text
RecoveryNode (tối đa 30 vòng)                      ← không bỏ cuộc sớm
├── PipelineSequence
│   ├── ControllerSelector                         ← đổi RPP / MPPI qua topic /controller_selector
│   ├── RateController 2 Hz
│   │   └── Fallback
│   │       ├── ReactiveSequence                   ← GIỮ đường cũ nếu:
│   │       │   ├── Inverter(PathExpiringTimer 2 s)    đường chưa quá 2 s
│   │       │   └── IsPathValid                        và không bị vật cản chặn
│   │       └── RecoveryNode(1)                    ← ngược lại: tính đường mới
│   │           ├── ComputePathToPose (Smac 2D)
│   │           └── [nếu lỗi planner] ClearGlobalCostmap
│   └── RecoveryNode(2)
│       ├── FollowPath (RPP/MPPI)
│       └── ClearLocalCostmap                      ← controller lỗi: xoá local costmap, chạy tiếp ngay
└── ReactiveFallback (hồi phục)
    ├── GoalUpdated
    └── RoundRobin
        ├── ClearLocal + ClearGlobal + Wait 2 s    ← chờ người/vật đi khỏi
        └── Wait 3 s
```

**Thiết kế có chủ đích:**

- **Không tính lại đường liên tục:** nếu tính lại 2 lần/giây bất kể đường cũ còn tốt, người đi qua lại sẽ làm đường
  đổi bên liên tục và robot lắc trái phải. Đường chỉ đổi khi bị chặn thật hoặc đã cũ quá 2 s.
- **Không lùi mù (`BackUp`):** robot không tự lùi khi kẹt, tránh va vào vật phía sau.
- **Xoá costmap khi hồi phục:** loại bỏ "vết" của người vừa đi qua mà lidar chưa kịp xoá.

---

## 14. Điều phối lộ trình và tự thử lại

Node `workflow` (máy trạng thái, xem sơ đồ trong README).

### 14.1. Tạo goal cho từng chặng

Với robot ở $(x_r, y_r, \theta_r)$ và điểm đích $(x_g, y_g)$:

```math
\psi = \mathrm{atan2}(y_g - y_r,\ x_g - x_r), \qquad \text{goal} = (x_g, y_g, \psi)
```

Hướng đích bằng hướng di chuyển tới nó, để robot không phải xoay khi tới nơi. Chặng dùng behavior tree:

```math
\text{reverse.xml nếu } \|\mathbf{g} - \mathbf{r}\| \le 0{,}7 \text{ m và } \cos(\psi - \theta_r) < -0{,}85, \quad \text{ngược lại waypoint.xml}
```

tức điểm gần và nằm sau lưng (lệch hơn khoảng 148°) thì lùi thẳng tới thay vì quay đầu.
Chặng thường chỉ kiểm tra vị trí (sai số 0,1 m).

### 14.2. Tự thử lại

Khi Nav2 trả về thất bại cho một chặng (đã hết 30 vòng hồi phục của behavior tree):

```text
nếu số lần thử < 3:
    chờ 4 s, gửi lại ĐÚNG goal cũ
ngược lại:
    chuyển sang "paused", giữ nguyên các điểm còn lại
    X: thử lại từ điểm đang dở      B: bỏ danh sách
```

Tham số `auto_retries` và `retry_delay` của node `workflow` điều chỉnh hành vi này.

### 14.3. Bàn giao từ SLAM sang điều hướng

Khi lưu bản đồ, `workflow` ghi lại tư thế robot trên bản đồ vừa quét, rồi gửi tư thế đó cho AMCL qua `/initialpose`
(mỗi 2 s cho tới khi AMCL phản hồi). Nhờ vậy robot định vị đúng ngay mà không cần đặt tay.
Bản đồ mới chỉ thay bản đồ cũ khi đã lưu và lọc thành công; nếu lỗi, bản đồ cũ được giữ nguyên.

---

## 15. Tay cầm D-pad

D-pad là tín hiệu nhị phân (−1, 0, 1). Node `gamepad` chuyển thành lệnh vận tốc:

```math
v^{\ast} = d \cdot v_{max} \cdot \ell \cdot \begin{cases}1 & d > 0 \\ 0{,}5 & d < 0\end{cases}, \qquad
\omega^{\ast} = t \cdot \omega_{max} \cdot \ell \cdot \begin{cases}0{,}6 & d \ne 0 \\ 1 & d = 0\end{cases}
```

- $d$: Lên/Xuống, $t$: Trái/Phải (trái là dương, quay ngược chiều kim đồng hồ), $\ell \in \lbrace 0{,}4;\ 0{,}7;\ 1 \rbrace$ đổi bằng L1/R1.
- **Tăng mềm:** $|v|$ tăng tối đa $0{,}35\ \Delta t$ m/s mỗi chu kỳ, $|\omega|$ tối đa $1{,}5\ \Delta t$ rad/s.
- **Giảm tức thì:** nhả nút, đổi chiều hoặc giảm mức thì áp dụng ngay (an toàn).
- **Khoá an toàn:** sau khi kết nối phải nhả hết D-pad một lần thì lệnh mới có hiệu lực.

---

## 16. Chuỗi phản ứng khi gặp vật cản động

Ví dụ một người bước ra chắn đường:

| Thời điểm | Thành phần | Hành động |
|---|---|---|
| ~0,1 s | Obstacle layer | Lidar thấy người, costmap đánh dấu |
| ~0,05 s sau đó | Collision monitor | Thời gian tới va chạm < 0,6 s → hạ tốc, sát quá thì dừng |
| 0,5–2 s | Behavior tree | Đường cũ bị chặn hoặc hết hạn → Smac Planner tính đường vòng qua người |
| ngay khi có đường | RPP | Bám đường mới, robot đi tiếp |
| ~0,2 s khi chạy lại | PI + bù ma sát | Bánh thắng ma sát tĩnh, xe khởi động lại nhanh |
| nếu người đứng chắn cả lối | Behavior tree | Xoá costmap, chờ 2 s / 3 s, lặp tối đa 30 vòng |
| nếu vẫn chắn | `workflow` | Tự gửi lại đúng đích 3 lần (cách 4 s), rồi tạm dừng chờ người vận hành |

Đích không bao giờ bị thay đổi trong quá trình này: khi lối thông, robot tới **đúng điểm đã chọn**.
