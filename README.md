# CYBER-LIDAR X4 — ME4511 Signal Processing Suite

Giao diện đo và xử lý tín hiệu khoảng cách từ **YDLIDAR X4** (ROS 2 Humble), gồm 5 tab:

| Tab | Chức năng |
|-----|-----------|
| 1. Raw scan & save | Bật/tắt lidar, tự dò hướng 3 ray (K1–K3), ghi một bản ghi dài, xuất PNG + CSV |
| 2. Step 2 | Thống kê cơ bản, tách sai số hệ thống / ngẫu nhiên (xu hướng trượt W giây), lưu gói Step 2 |
| 3. Step 3 | Histogram v(x), đường Gauss p(x), so sánh h₁, h₂, h₃ giữa các kênh |
| 4. Step 4 | Biên độ tín hiệu và nhiễu, SNR và SNR (dB) |
| 5. Step 5 | Tiền xử lý lấy mẫu, phổ FFT (PSD), bộ lọc Butterworth, bù offset, xuất kết quả |

## Các file

| File | Nội dung |
|------|----------|
| `lidar_gui_qt.py` | Chương trình chính (Qt): ROS node, toàn bộ xử lý tín hiệu, nối các nút với hàm |
| `lidar_gui_qt.ui` | Bố cục và màu sắc giao diện. Mở và sửa bằng **Qt Designer** |
| `lidar_widgets.py` | Widget riêng mà file `.ui` dùng (banner, thanh tiến trình có robot, nhãn/nút…) |
| `lidar_gui_tk.py` | Bản Tkinter gốc, giữ để tham khảo |

Ba file `lidar_gui_qt.py`, `lidar_gui_qt.ui`, `lidar_widgets.py` phải nằm **cùng một thư mục**.

## Cài đặt (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo apt install python3-pyqt5 python3-numpy python3-matplotlib python3-scipy
# hoặc: pip install -r requirements.txt
```

Chương trình tự dùng PySide6 nếu có, nếu không thì dùng PyQt5. Driver `ydlidar_ros2_driver` cần
được build trong `~/ydlidar_ws`.

## Chạy

```bash
source /opt/ros/humble/setup.bash
source ~/ydlidar_ws/install/setup.bash
python3 lidar_gui_qt.py
```

Dữ liệu được lưu trong `~/ydlidar_ws/` (`saved_graphs/`, `step2_results/`, `step5_results/`,
`analysis_plots/`, `temp_runs/`).

Kiểm thử phần xử lý tín hiệu (không cần ROS, không mở giao diện):

```bash
python3 lidar_gui_qt.py --selftest
```

## Sửa giao diện bằng Qt Designer

```bash
sudo apt install qttools5-dev-tools      # cung cấp lệnh: designer
designer lidar_gui_qt.ui
```

- **Không đổi `objectName`** của các widget có tên (ví dụ `btn_start`, `entry_gate_min`,
  `lb_step2_files`, `lbl_preview_tab2`…), vì code tìm widget theo tên này. Nếu thiếu tên, chương trình
  sẽ báo lỗi ngay khi mở. Các khung phụ có tên bắt đầu bằng `w_` thì đổi tuỳ ý.
- Màu sắc nằm trong `styleSheet` của form gốc `LidarMainForm`. Mỗi widget chọn màu qua thuộc tính động:
  `neon` cho nút (green, pink, cyan, red, purple, yellow, dark…), `tone` cho chữ/ô nhập/danh sách,
  `cardHeader` và `neonBorder` cho thẻ viền neon.
- Banner và thanh tiến trình là widget tự vẽ (`CyberBanner`, `ProgressRobot` trong `lidar_widgets.py`).
  Trong Designer chúng hiện là khung trống.
- Giá trị mặc định của góc kênh và `d_exact` lấy từ `DEFAULT_CH_ANGLES` và `REF_DIST_M` ở đầu
  `lidar_gui_qt.py`, không lấy từ file `.ui`.
