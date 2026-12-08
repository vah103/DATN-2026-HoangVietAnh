# Đồ án tốt nghiệp — Hoàng Việt Anh (2026)

**Nghiên cứu hệ thống tự động khám phá trong nhà dựa trên lập kế hoạch đa mục tiêu và khai thác cấu trúc không gian**

Ngành Kỹ thuật Robot — Trường Đại học Công nghệ, Đại học Quốc gia Hà Nội.

## Giới thiệu

Repository tập hợp mã nguồn các phương pháp khám phá trong nhà, môi trường mô phỏng, thành phần tích hợp robot và công cụ đánh giá thực nghiệm.

- MapEx: phương pháp nền.
- MTP (Multi-Goal Tour Planning): lập kế hoạch hành trình đa mục tiêu.
- SET (Structure-Informed Exploration Targeting): định hướng mục tiêu dựa trên cấu trúc không gian.
- PIPE (Pathwise Information Gain with Map Predictions): phương pháp phát triển trên nền MapEx, đánh giá lợi ích thông tin dọc đường đi.

MTP và SET là hai phương pháp đề xuất được xây dựng và đánh giá độc lập.

## Kiến trúc hệ thống

![Kiến trúc hệ thống khám phá và hai phương pháp đề xuất](docs/images/system.png)

*Sơ đồ hệ thống và khối ra quyết định của MapEx, MTP và SET trong luận văn.*

## Bắt đầu nhanh

1. [Cài đặt môi trường và checkpoint LaMa](docs/install.md).
2. Chạy mô phỏng trên GĐ2 (từ thư mục gốc):

```bash
python -m simulation_2d.mapex_runner --map GD2 --output runs/mapex
python -m simulation_2d.mtp_runner --map GD2 --output runs/mtp
python -m simulation_2d.set_runner --map GD2 --output runs/set
python -m simulation_2d.pipe_runner --map GD2 --output runs/pipe
```

Dùng `--map GD2_3DOORS` cho bản đồ mở ba cửa. Cả bốn phương pháp hỗ trợ GĐ2 và KTH trong mô phỏng 2D. Số liệu lưu trong [results/](results/README.md) phản ánh các cấu hình đã thực nghiệm trong luận văn. Danh mục bản đồ và vị trí xuất phát nằm trong [maps/](maps/README.md).

3. Xem số liệu và dựng biểu đồ mà không cần chạy lại khám phá:

```bash
python -m evaluation.summarize --output evaluation_output
python -m evaluation.plot --output evaluation_figures
```

## Kết quả minh họa

![Độ bao phủ trung bình trên KTH](docs/images/kth-coverage.png)

*Độ bao phủ trung bình trên các cấu hình KTH đã đánh giá.* Xem thêm [kết quả thực nghiệm](results/README.md).

## Môi trường sử dụng

Mô phỏng 2D và công cụ đánh giá sử dụng Python. Gazebo sử dụng ROS 2 Jazzy; tích hợp TurtleBot4 sử dụng ROS 2 Humble và hệ giám sát an toàn vật lý riêng. Xem [hướng dẫn cài đặt](docs/install.md) và [nguồn dữ liệu thực nghiệm](results/README.md).

## Cấu trúc

| Thư mục | Nội dung |
| --- | --- |
| methods/ | Thuật toán lựa chọn mục tiêu |
| common/ | Thành phần dùng chung |
| simulation_2d/ | [Mô phỏng 2D](simulation_2d/README.md) |
| gazebo/ | [Môi phỏng GĐ2 ba cửa, ROS 2 và Nav2](gazebo/README.md) |
| turtlebot4/ | [Tích hợp TurtleBot4 và giao diện hệ giám sát](turtlebot4/README.md) |
| maps/ | Bản đồ GĐ2, KTH và danh mục vị trí xuất phát |
| pretrained_models/ | Hướng dẫn chuẩn bị mô hình dự đoán |
| evaluation/ | [Tính chỉ số, tổng hợp và vẽ biểu đồ](evaluation/README.md) |
| results/ | [Dữ liệu thực nghiệm đã thu thập](results/README.md) |
| tests/ | Kiểm thử đơn vị |
| scripts/ | Chuẩn bị thư viện bên ngoài |
| docs/ | Tài liệu cài đặt và sử dụng |

## Các phương pháp

### MapEx

Bộ đánh giá mục tiêu MapEx, thành phần dùng chung và điểm vào mô phỏng 2D. Xem [thiết lập MapEx](docs/mapex_setup.md) và [mã nguồn phương pháp](methods/mapex/README.md).

### MTP

Bộ lập hành trình đa mục tiêu và giao diện mô phỏng 2D. Xem [mã nguồn MTP](methods/mtp/README.md) và [hướng dẫn](docs/mtp_setup.md).

### SET

Bộ trích xuất cấu trúc, ứng viên cấu trúc, xếp hạng mục tiêu và giao diện mô phỏng 2D. Xem [mã nguồn SET](methods/set/README.md) và [hướng dẫn](docs/set_setup.md).

### PIPE

Phương pháp phát triển trên nền MapEx, đánh giá lợi ích thông tin dọc đường đi. Xem [mã nguồn PIPE](methods/pipe/README.md) và [hướng dẫn](docs/pipe_setup.md).
