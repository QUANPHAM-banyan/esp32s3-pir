# Hệ thống Nhà thông minh ESP32-S3-CAM

Firmware cho **ESP32-S3-CAM** (ESP-IDF, FreeRTOS) kèm **server Flask** để giám sát và điều khiển nhà thông minh qua web:

- Camera OV2640 gửi ảnh JPEG lên server, xem trực tiếp trên trình duyệt (MJPEG). Server có thể chạy YOLOv8 để phát hiện người.
- Mở khóa cửa bằng **thẻ RFID (RC522)**. Danh sách thẻ hợp lệ lưu trên server, có thể đăng ký thẻ mới từ giao diện web.
- Đọc cảm biến **nhiệt độ/độ ẩm (DHT)**, **khí gas (MQ-2)** và **ánh sáng**.
- Điều khiển **3 relay** (đèn, cửa, quạt), **còi** và **servo cửa sổ (SG90)**, bằng tay từ web hoặc tự động.

---

## 1. Cấu trúc thư mục

| Đường dẫn | Mô tả |
|---|---|
| [main/main.c](main/main.c) | Toàn bộ firmware ESP32-S3 |
| [main/idf_component.yml](main/idf_component.yml) | Thư viện phụ thuộc (`espressif/esp32-camera ^2.0.0`) |
| [CMakeLists.txt](CMakeLists.txt) | File CMake của dự án ESP-IDF (tên project: `da`) |
| [partitions.csv](partitions.csv) | Bảng phân vùng: `nvs`, `phy_init`, `factory` (app 0x170000) |
| [sdkconfig](sdkconfig) | Cấu hình ESP-IDF (target `esp32s3`, flash 2MB, không bật PSRAM) |
| [server/app.py](server/app.py) | Server Flask chính: API cho thiết bị, API cho web, dashboard, stream, YOLO |
| [server/server.py](server/server.py) | Bản server đơn giản cũ, chỉ để tham khảo |
| [server/rfid_cards.json](server/rfid_cards.json) | Danh sách thẻ RFID được phép mở cửa |
| [server/requirements.txt](server/requirements.txt) | Thư viện Python (`flask`, `gunicorn`) |
| [bin2elf.py](bin2elf.py), [esp32_firmware_reader.py](esp32_firmware_reader.py) | Công cụ phụ: chuyển `app.bin` sang ELF và đọc bảng phân vùng của firmware |
| [.devcontainer/](.devcontainer/) | Dev container dựa trên image `espressif/idf` |

---

## 2. Phần cứng và sơ đồ chân

### Thiết bị điều khiển (output)

| GPIO | Thiết bị | Ghi chú |
|---|---|---|
| 47 | RELAY1: Đèn | Mức 1 = bật |
| 21 | RELAY2: Khóa cửa | Mức 1 = mở khóa |
| 20 | RELAY3: Quạt | Mức 1 = bật |
| 48 | Còi + LED trên board | Mức 1 = kêu |
| 14 | Servo SG90 (cửa sổ) | PWM 50 Hz, LEDC kênh 1, độ phân giải 13 bit |

Các chân output được đặt dòng tối đa (`GPIO_DRIVE_CAP_3`, khoảng 40 mA).

### Cảm biến (input)

| GPIO | Cảm biến | Ghi chú |
|---|---|---|
| 2 | Khí gas MQ-2 (chân DO) | Có điện trở kéo xuống; mức HIGH = phát hiện gas |
| 1 | Cảm biến ánh sáng (chân DO) | Có điện trở kéo lên; mức HIGH = sáng (đảo lại nếu module ngược logic) |
| 19 | DHT (nhiệt độ/độ ẩm) | Đọc 2 giây một lần |

### RFID RC522 (SPI2, 1 MHz)

| Tín hiệu | GPIO |
|---|---|
| MISO | 39 |
| MOSI | 40 |
| SCK | 41 |
| SDA (CS) | 42 |
| RST | 38 |

### Camera OV2640

| Tín hiệu | GPIO | Tín hiệu | GPIO |
|---|---|---|---|
| XCLK | 15 | D7 | 16 |
| SIOD (SDA) | 4 | D6 | 17 |
| SIOC (SCL) | 5 | D5 | 18 |
| VSYNC | 6 | D4 | 12 |
| HREF | 7 | D3 | 10 |
| PCLK | 13 | D2 | 8 |
| | | D1 | 9 |
| | | D0 | 11 |

Ảnh JPEG, độ phân giải QVGA (320x240), chất lượng 15, XCLK 20 MHz. Nếu có PSRAM, firmware dùng 2 frame buffer trong PSRAM; nếu không, dùng 1 buffer trong DRAM.

---

## 3. Cách firmware hoạt động

### Trình tự khởi động (`app_main`)

1. Khởi tạo NVS.
2. `init_pins()`: cấu hình GPIO và PWM cho servo. Tất cả relay và còi được tắt.
3. Chạy `servo_boot_task`: servo quay thử một nhịp rồi quay về vị trí ban đầu.
4. `init_rfid()`: khởi tạo SPI, reset RC522, đặt gain anten tối đa và in ra phiên bản chip (`0x91`, `0x92`, hoặc `0xB2` với chip clone).
5. `init_camera()`: khởi tạo OV2640.
6. `init_wifi()`: kết nối Wi-Fi ở chế độ Station, tự kết nối lại khi bị mất mạng.
7. `load_server_config()`: đặt URL server về `DEFAULT_SERVER_URL` và lưu vào NVS.
8. Chờ Wi-Fi tối đa 15 giây, sau đó đồng bộ giờ qua SNTP (`pool.ntp.org`, múi giờ UTC+7).
9. Tạo các task FreeRTOS và một timer 200 ms để quét RFID.

### Các task FreeRTOS

| Task | Core | Chu kỳ | Chức năng |
|---|---|---|---|
| `control` | 1 | 500 ms | Đọc cảm biến, tự khóa cửa khi hết giờ, dừng servo, tính trạng thái quạt và còi |
| `rfid_probe` | 1 | 200 ms (do timer đánh thức) | Đọc UID thẻ. Chỉ báo sự kiện khi có thẻ mới đặt vào, rồi đẩy vào hàng đợi |
| `rfid` | 0 | Khi có sự kiện | Gửi UID lên server để kiểm tra (mở cửa) hoặc để đăng ký thẻ |
| `server_sync` | 0 | 2 s | Gửi trạng thái lên server, sau đó lấy lệnh điều khiển về (dùng chung một kết nối HTTPS keep-alive) |
| `servo_command` | 0 | 250 ms | Lấy lệnh mở/đóng cửa sổ (servo) |
| `camera_stream` | 1 | Liên tục | Chụp ảnh và POST JPEG lên server |
| `relay_discovery` | 0 | Liên tục | Nghe UDP cổng **3333** để tìm server trong mạng nội bộ |

### Logic tự động

- **Quạt** bật khi: có lệnh bật bằng tay, **hoặc** phát hiện gas, **hoặc** nhiệt độ > 40 °C.
- **Còi** kêu khi: có lệnh bật bằng tay, **hoặc** phát hiện gas.
- **Cửa**: khi quẹt thẻ hợp lệ hoặc có lệnh `door=1`, relay cửa mở trong **20 giây** rồi tự khóa. Lệnh `door=0` khóa cửa ngay.
- **Servo cửa sổ**: lệnh `servo=1` quay khoảng 1,7 ms để mở, `servo=0` quay khoảng 1,3 ms để đóng. Mỗi lần quay kéo dài khoảng 260 ms, sau đó servo về xung trung tính 1,5 ms để dừng.

### RFID

- **Chế độ mặc định**: UID (ví dụ `"A1 B2 C3 D4"`) được gửi tới `/api/device/rfid/check`. Nếu server trả về `"authorized":true` thì cửa mở 20 giây.
- **Chế độ đăng ký**: khi server trả về `rfid_scan` khác 0 và khác giá trị lần trước, thiết bị chuyển sang chế độ đăng ký. Thẻ đầu tiên quét được gửi **một lần duy nhất** tới `/api/device/rfid/enroll`. Khi `rfid_scan` trở về 0, thiết bị quay lại chế độ mặc định.
- Firmware chỉ đọc UID 4 byte (cascade level 1).

### Tự tìm server trong mạng LAN

Nếu nhận được gói UDP broadcast tới cổng 3333 có nội dung:

```
SMART_HOME_RELAY http://192.168.1.10:5555
```

thì ESP32 chuyển sang dùng URL đó và lưu vào NVS. Lưu ý: khi khởi động lại, firmware luôn quay về `DEFAULT_SERVER_URL`.

---

## 4. Server Flask ([server/app.py](server/app.py))

### API cho thiết bị (ESP32 gọi)

| Phương thức | Endpoint | Mô tả |
|---|---|---|
| POST | `/api/device/status` | Nhận JSON trạng thái: `gas, light, door, fan, lamp, temp, hum, uptime` |
| GET | `/api/device/command` | Trả về lệnh `fan, lamp, door, buzzer, rfid_scan`. Lệnh `door` chỉ dùng một lần và bị xóa sau khi trả về |
| GET | `/api/device/servo-command` | Trả về `{"servo": 0/1/null}`, chỉ dùng một lần |
| POST | `/api/device/camera/upload` | Nhận ảnh JPEG thô (header `X-Device-Id`) |
| POST | `/api/device/rfid/check` | Kiểm tra UID; nếu hợp lệ thì trả `authorized: true` và đặt `door=1` |
| POST | `/api/device/rfid/enroll` | Nhận UID khi đang ở chế độ đăng ký |

### API cho giao diện web

| Phương thức | Endpoint | Mô tả |
|---|---|---|
| GET | `/` | Dashboard |
| GET | `/stream` | Luồng MJPEG |
| GET | `/snapshot` | Ảnh JPEG mới nhất |
| GET | `/api/web/state` | Trạng thái thiết bị, lệnh, danh sách thẻ, log, thông tin AI. Thiết bị bị coi là offline nếu không gửi dữ liệu trong 6 giây |
| POST | `/api/web/command` | Đặt lệnh, ví dụ `{"lamp":1}`, `{"door":1}`, `{"servo":0}` |
| POST | `/api/web/ai/toggle` | Bật/tắt phát hiện người bằng YOLO |
| POST | `/api/web/rfid/scan` | Bắt đầu đăng ký thẻ với tên `{"name":"..."}` |
| GET | `/api/web/rfid/result` | Lấy UID vừa quét (hoặc `WAITING` nếu chưa có) |
| POST | `/api/web/rfid/confirm` | `{"uid":"...","save":true/false}`: lưu hoặc hủy thẻ, rồi về chế độ mặc định |
| POST | `/api/web/rfid/add` | Thêm UID bằng tay |
| POST | `/api/web/rfid/delete` | Xóa UID |

Danh sách thẻ được lưu trong [server/rfid_cards.json](server/rfid_cards.json). Mỗi phần tử có thể là chuỗi UID hoặc `{"uid": "...", "name": "..."}`.

### Phát hiện người bằng AI (không bắt buộc)

Nếu đã cài `opencv-python`, `numpy`, `torch` và `ultralytics`, server sẽ tải model YOLO (mặc định `yolov8n.pt`, đổi bằng biến môi trường `YOLO_MODEL`). Model chạy trên CUDA, MPS hoặc CPU tùy máy, chỉ nhận diện lớp "người" và vẽ khung lên ảnh stream. Nếu thiếu thư viện, AI tự tắt và stream vẫn hiển thị ảnh gốc.

---

## 5. Cài đặt và chạy

### Bước 1: Cấu hình firmware

Sửa trong [main/main.c](main/main.c):

- Tên và mật khẩu Wi-Fi: trong hàm `init_wifi()` (trường `.ssid` và `.password`).
- URL server: `#define DEFAULT_SERVER_URL "https://..."`. Server phải có chứng chỉ hợp lệ khi dùng HTTPS (firmware kiểm tra bằng `esp_crt_bundle`), hoặc dùng `http://`.

> ⚠️ Mật khẩu Wi-Fi đang được ghi thẳng trong mã nguồn. Hãy đổi trước khi chia sẻ repo.

### Bước 2: Build và nạp firmware (ESP-IDF v5.x)

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32s3   # chỉ cần làm lần đầu
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Hoặc mở thư mục bằng VS Code với Dev Container ([.devcontainer/](.devcontainer/)) để có sẵn môi trường ESP-IDF.

### Bước 3: Chạy server

```bash
cd server
pip install -r requirements.txt
# Không bắt buộc, để bật AI:
# pip install ultralytics opencv-python numpy torch
python app.py               # mặc định cổng 5555, đổi bằng biến môi trường PORT
```

Chạy production với gunicorn (dùng thread vì server cần stream MJPEG):

```bash
gunicorn -w 1 --threads 8 -b 0.0.0.0:5555 app:app
```

> Chỉ chạy **1 worker**, vì trạng thái, lệnh và ảnh camera được lưu trong bộ nhớ của tiến trình.

Mở trình duyệt tại `http://<ip-server>:5555/`.

---

## 6. Lưu ý và hạn chế

- Hệ thống không còn cảm biến PIR: GPIO 14 (trước đây nối PIR) nay là chân tín hiệu **servo SG90** cho cửa sổ. Firmware không gửi trường `pir` và dashboard không hiển thị mục chuyển động nữa.
- `sdkconfig` đang tắt PSRAM nên camera dùng 1 frame buffer trong DRAM. Nếu board có PSRAM, bật `CONFIG_SPIRAM` để stream mượt hơn.
- Các API của server không có xác thực. Không nên mở server ra Internet mà không có reverse proxy hoặc lớp bảo vệ khác.
- Device ID được ghi cố định là `esp32s3cam`.
