# Giao thức giữa Raspberry Pi 5 và bo điều khiển ESP32

Node `motion_bridge` trao đổi với bo **MicroROS Robot Control Expansion Board** qua một giao thức văn bản đơn giản.
Bo đóng vai trò **bộ chấp hành cấp thấp**: nhận PWM cho 4 động cơ, đếm xung encoder và báo trạng thái.
Toàn bộ điều khiển tốc độ, odometry và an toàn mức hệ thống nằm trên Raspberry Pi.

> Firmware nạp trên ESP32 phải tuân theo đúng giao thức này. Nếu bo đang chạy firmware khác, `motion_bridge`
> sẽ không nhận được trạng thái `ready=1` và động cơ luôn bị khoá ở PWM 0.

---

## 1. Lớp vật lý

| Thông số | Giá trị |
|---|---|
| Kết nối | USB, chip chuyển đổi CP2102 trên bo |
| Thiết bị trên Pi | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_...` |
| Tốc độ | 115200 baud, 8 bit dữ liệu, không parity, 1 bit stop |
| Mã hoá | ASCII, mỗi bản tin một dòng kết thúc bằng `\n` |
| Tự kết nối lại | `motion_bridge` thử mở lại cổng mỗi 1 s khi mất kết nối |

---

## 2. Bản tin từ Pi gửi xuống bo

| Bản tin | Chu kỳ | Ý nghĩa |
|---|---|---|
| `M p1 p2 p3 p4` | 50 ms (20 Hz) | PWM có dấu cho động cơ M1..M4. Dấu dương/âm là hai chiều quay. Giá trị nguyên, trị tuyệt đối không vượt `max_pwm` (mặc định 120, tối đa 255) |
| `?` | 1 s | Yêu cầu bo gửi lại dòng trạng thái |
| `STOP` | khi đóng cổng | Dừng toàn bộ động cơ |

Ví dụ:

```text
M 104 103 -98 -97
?
M 0 0 0 0
STOP
```

Dấu của từng kênh đã được `motion_bridge` đảo sẵn theo `left_channels` / `right_channels` trong `hardware.yaml`,
firmware chỉ cần áp nguyên giá trị nhận được.

---

## 3. Bản tin từ bo gửi lên Pi

### 3.1. Dữ liệu encoder

```text
<millis>,<c1>,<c2>,<c3>,<c4>
```

| Trường | Kiểu | Ý nghĩa |
|---|---|---|
| `millis` | số nguyên không dấu 32-bit | Mốc thời gian của bo (ms), được phép tràn vòng |
| `c1`..`c4` | số nguyên có dấu 32-bit | Số xung **tích luỹ** của encoder M1..M4, được phép tràn vòng |

- Tần số khuyến nghị: 20–50 Hz. `motion_bridge` tính vận tốc từ hiệu hai gói liên tiếp và mốc `millis`,
  nên tần số không cần chính xác tuyệt đối. Khoảng cách giữa hai gói phải trong khoảng (0, 500] ms.
- Đếm cầu phương hai kênh A/B (×4) để có độ phân giải cao và phân biệt chiều quay.
- Không cần đặt lại bộ đếm; phần mềm xử lý tràn số.

Ví dụ: `123456,20481,19877,-20012,-19540`

### 3.2. Trạng thái

```text
# STATUS <các trường tuỳ ý> ready=1
```

- Pi chỉ cho phép PWM khác 0 sau khi nhận một dòng `# STATUS` chứa đúng token `ready=1`.
- Gửi `ready=0` (hoặc không có token) để khoá động cơ, ví dụ khi điện áp pin thấp.

### 3.3. Lỗi

```text
# ERR <mô tả>
```

- Pi lập tức coi bo là chưa sẵn sàng, ép PWM về 0 và in cảnh báo (tối đa mỗi 2 s một lần).
- Muốn chạy lại, bo gửi lại `# STATUS ... ready=1`.

Mọi dòng khác bắt đầu bằng `#` được bỏ qua, có thể dùng để in thông tin gỡ lỗi.

---

## 4. Yêu cầu an toàn phía firmware

Phía Pi đã có watchdog (mục 2.5 trong [thuat-toan.md](thuat-toan.md)). Firmware nên có thêm lớp bảo vệ riêng:

1. **Watchdog lệnh:** không nhận được `M ...` trong khoảng 300–500 ms thì dừng động cơ.
2. **Giới hạn PWM:** cắt giá trị nhận được về thang an toàn của mạch công suất.
3. **Khởi động an toàn:** sau khi cấp nguồn, động cơ ở trạng thái dừng cho tới khi nhận lệnh hợp lệ.
4. **Báo lỗi** bằng `# ERR` khi phát hiện quá dòng, điện áp thấp hoặc lỗi encoder.

---

## 5. Khung vòng lặp firmware tham khảo

Mã giả dưới đây mô tả hành vi cần có, không phụ thuộc chân cụ thể của bo:

```text
setup():
    serial.begin(115200)
    cấu hình 4 kênh PWM + chiều quay
    cấu hình ngắt đếm encoder cầu phương cho 4 kênh
    dừng toàn bộ động cơ
    last_cmd = now()

loop():
    nếu có dòng mới trên serial:
        nếu dòng bắt đầu "M ":
            đọc p1..p4, cắt về [-PWM_MAX, PWM_MAX], áp cho 4 động cơ
            last_cmd = now()
        nếu dòng là "?":
            gửi "# STATUS vbat=<điện áp> ready=<1 hoặc 0>"
        nếu dòng là "STOP":
            dừng toàn bộ động cơ

    nếu now() - last_cmd > 500 ms:
        dừng toàn bộ động cơ

    mỗi 20–50 ms:
        gửi "<millis>,<c1>,<c2>,<c3>,<c4>"
```

---

## 6. Kiểm tra giao thức thủ công

Dừng mọi tiến trình ROS đang mở cổng, rồi:

```bash
sudo apt install -y python3-serial
python3 -m serial.tools.miniterm /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_* 115200
```

- Gõ `?` rồi Enter: phải thấy dòng `# STATUS ... ready=1`.
- Các dòng encoder phải chạy liên tục; quay tay một bánh, số tương ứng phải thay đổi.
- Gõ `M 40 0 0 0` rồi Enter (kê bánh khỏi mặt đất): chỉ M1 quay chậm, rồi tự dừng sau khoảng 0,5 s nếu firmware có watchdog.

Thoát miniterm bằng `Ctrl+]`.
