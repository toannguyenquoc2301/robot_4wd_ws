# Trình mô phỏng 2D

![Màn hình mô phỏng](docs/anh_man_hinh.png)

Mô phỏng chuỗi điều hướng của robot (lidar, costmap, A\*, Regulated Pure Pursuit / MPPI, collision monitor,
hồi phục và lộ trình nhiều điểm) bằng Python, không cần ROS. Dùng chuột để thêm hoặc xoá hộp, trụ, tường và người đi lại.

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate      Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python -m sim
```

Trên Windows có thể mở thư mục này bằng VS Code và bấm F5, hoặc nháy đúp `chay_mo_phong.bat`.

Hướng dẫn đầy đủ (thao tác, bài thử, khác biệt so với robot thật): [../docs/mo-phong.md](../docs/mo-phong.md).
