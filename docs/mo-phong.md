# Trình mô phỏng 2D

Thư mục `simulator/` chứa một trình mô phỏng viết bằng Python, chạy độc lập **không cần ROS**, trên Windows, Linux hoặc macOS.
Mục đích: thử lộ trình, tham số và hành vi tránh vật cản trên máy tính trước khi chạy robot thật,
và dùng làm công cụ giảng dạy về lập đường, bám đường, chống va chạm.

![Trình mô phỏng 2D](images/mo-phong-2d.png)

---

## 1. Thành phần được mô phỏng

| Thành phần trên robot | Trong mô phỏng | File |
|---|---|---|
| Lidar C1M1 (360°) | Dò tia tới tường, hộp, trụ, người; có nhiễu khoảng cách | `sim/world.py`, `sim/geometry.py` |
| `motion_bridge` và PI bánh | Robot vi sai, trễ đáp ứng bậc nhất 0,15 s, trượt ngẫu nhiên, va chạm vật lý | `sim/robot.py` |
| Global / local costmap | Lớp tĩnh (bản đồ) + lớp vật cản đánh dấu/xoá theo tia + inflation | `sim/costmap.py` |
| Planner A* | A* 8 hướng trên global costmap, giữ đường cũ khi còn thông | `sim/planner.py`, `sim/simulation.py` |
| Regulated Pure Pursuit / MPPI | Cùng nguyên lý và tên tham số với cấu hình Nav2 | `sim/controllers.py` |
| Collision monitor (approach) | Hạ tốc theo thời gian tới va chạm | `sim/safety.py` |
| Behavior tree hồi phục + `workflow` | Xoá costmap và chờ, tối đa 30 vòng; tự thử lại đúng đích 3 lần | `sim/simulation.py` |

Kích thước robot, giới hạn vận tốc và các tham số nằm trong `simulator/config/robot.yaml`.

---

## 2. Cài đặt và chạy

### 2.1. Windows với VS Code

1. Cài **Python** (đánh dấu tuỳ chọn *Add python.exe to PATH*) và **Visual Studio Code**.
2. Mở thư mục `simulator` trong VS Code, cài các extension được gợi ý (Python, Python Debugger).
3. `Terminal → Run Task… → Tạo môi trường .venv và cài thư viện`.
4. `Ctrl+Shift+P → Python: Select Interpreter` → chọn `.venv`.
5. Bấm **F5**, chọn cấu hình *Chạy mô phỏng (RPP, mặc định)* hoặc *Chạy mô phỏng (MPPI)*.

Không dùng VS Code: nháy đúp `simulator/chay_mo_phong.bat`. Lần đầu tiên file này tự tạo `.venv` và cài thư viện.

### 2.2. Linux / macOS

```bash
cd simulator
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m sim                       # RPP (mặc định)
python -m sim --controller mppi     # MPPI
```

---

## 3. Thao tác

| Phím / chuột | Việc |
|---|---|
| `1` + click | Thêm điểm đích (chuột phải: xoá điểm gần nhất) |
| `2` + kéo chuột | Vẽ hộp mới, **robot chưa biết trước**, chỉ thấy qua lidar (màu cam) |
| `3` + click | Đặt trụ tròn; lăn chuột để đổi bán kính |
| `4` + click A, click B | Thêm người đi qua lại giữa A và B; lăn chuột để đổi tốc độ |
| `5` + kéo chuột | Vẽ tường (có sẵn trong bản đồ) |
| `6` + click / kéo | Đặt vị trí và hướng robot |
| Chuột phải | Xoá vật dưới con trỏ (giữ Shift để xoá cả tường) |
| `B` | Vật dưới chuột: đưa vào / bỏ khỏi bản đồ (giống quét lại SLAM) |
| `Space` | Bắt đầu lượt; khi tạm dừng: thử lại |
| `C` | Huỷ lượt, xoá điểm |
| `M` | Đổi RPP ↔ MPPI khi đang chạy |
| `G` | Bật/tắt collision monitor |
| `K` / `L` / `T` | Costmap (tắt / global / local), lidar, quỹ đạo MPPI |
| `S` / `O` | Lưu / mở `worlds/cua_toi.json` |
| `N` | Phòng trống 7 × 5 m |
| `F5` | Nạp lại `config/robot.yaml` sau khi sửa |
| `P`, `+`, `-` | Tạm dừng, tăng / giảm tốc độ mô phỏng |

Robot đi qua các điểm theo thứ tự rồi **dừng ở điểm cuối**, giống robot thật.

Ý nghĩa màu: xám đậm là tường, xám xanh là vật có trong bản đồ, cam là vật mới, xanh dương là người,
đường xanh lơ là đường A\*, xanh lá là quỹ đạo bộ bám đường chọn, khung robot đỏ là collision monitor đang hãm tốc.

---

## 4. Bài thử gợi ý

1. **Vật cản mới trên đường:** chọn điểm, bấm Space, rồi dùng chế độ `2` vẽ hộp chắn ngang trước mũi xe.
   Với RPP, robot hãm lại và đi theo đường mới khi planner vẽ lại; bấm `M` để so với MPPI (lách sớm hơn).
2. **Vật đứng trên đích:** chế độ `3` đặt trụ lên điểm đích. Quan sát nhật ký: hồi phục (xoá costmap, chờ),
   tự thử lại 3 lần, rồi tạm dừng. Xoá trụ, bấm Space: robot đi tiếp tới đúng đích cũ.
3. **Vai trò collision monitor:** bấm `G` để tắt, cho người đi cắt ngang đường robot, so số lần va chạm.
4. **Tinh chỉnh:** sửa `config/robot.yaml` (ví dụ `rpp.lookahead`, `costmap.local_inflation`), bấm `F5` để áp dụng.

---

## 5. Chạy không cửa sổ

```bash
python -m sim --waypoints "6.3,1.6;6.3,4.3;1.2,3.0" --time 120 --shot ketqua.png
python -m pytest -q
```

Lệnh đầu chạy một lượt 3 điểm trong tối đa 120 s mô phỏng rồi lưu ảnh kết quả. Bộ test kiểm tra dò tia, va chạm,
A\*, collision monitor, tới đích trong phòng trống, tránh hộp xuất hiện bất ngờ, tự thử lại khi đích bị chặn,
lượt đầy đủ có người đi lại và thao tác chuột trên giao diện.

---

## 6. Khác biệt so với hệ thống thật

- Không mô phỏng AMCL: robot biết chính xác vị trí của mình.
- MPPI dùng softmax với nhiệt độ tương đối (chia theo độ phân tán chi phí mỗi chu kỳ) và thêm một lưới lệnh hằng
  vào tập mẫu, để hội tụ nhanh với ít mẫu hơn.
- Progress checker đo **quãng đường còn lại** tới đích thay vì quãng đường đã dịch chuyển, để phát hiện trường hợp
  robot đi vòng quanh vật đứng trên đích.
- Không mô phỏng chuyển động ngang của bánh Mecanum, độ trễ mạng ROS và trôi odometry.
