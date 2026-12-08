# Kết quả thực nghiệm

Thư mục lưu kết quả thực nghiệm sử dụng trong luận văn. Dữ liệu được trình bày theo môi trường và phương pháp. Kết quả lưu sẵn, đặc biệt một số lượt KTH, không mặc định được sinh ra từ mã bàn giao hiện tại. Thông tin đối chiếu từng lượt được lưu trong `run_index.json`.

| Nhóm | Số lượt | Nội dung |
| --- | ---: | --- |
| kth/ | 36 | 3 bản đồ × 3 vị trí × 4 phương pháp; coverage, AUC, IoU |
| gd2/ | 6 | Hai cấu hình cửa, vị trí xuất phát cố định, 3 phương pháp |
| gazebo/ | 9 | GĐ2 3 Doors, 3 lượt mỗi phương pháp |
| turtlebot4/ | 3 | Diện tích quan sát, quỹ đạo SLAM, quyết định và ảnh lưới bản đồ |
| iou/ | 42 | Tổng hợp IoU của các lượt mô phỏng 2D |

## Minh họa kết quả

![Độ bao phủ trung bình trên KTH](../docs/images/kth-coverage.png)

*Độ bao phủ trung bình trên các cấu hình KTH.*

![Diện tích không gian trống trên TurtleBot4](../docs/images/turtlebot4-area.png)

*Diện tích trống ghi nhận từ SLAM; MTP dừng tại 802 s.*

![Bản đồ SLAM và quỹ đạo robot thật](../docs/images/turtlebot4-maps.png)

*Bản đồ và quỹ đạo tại các mốc thời gian, với ô cuối của MTP ở thời điểm dừng.*

## Nguồn dữ liệu

Nguồn dữ liệu: các kết quả thực nghiệm sử dụng trong luận văn đồ án tốt nghiệp. Các tệp số liệu và đường cong mô phỏng được lưu nguyên trạng. `kth/thesis_computation_summary.csv` lấy từ bảng chi phí tính toán trong luận văn. Số liệu TurtleBot4 lấy từ bảng kết quả và dữ liệu phục vụ hình trong luận văn.

- KTH: coverage và AUC là tỷ lệ từ 0 đến 1, ngân sách 1000 bước. `metrics.csv` gồm từng lượt; `summary.csv` là tổng hợp theo phương pháp.
- GĐ2: ngân sách 500 bước; `coverage_reachable` và `auc_reachable` tính trên thành phần có thể tiếp cận; các trường `*_all` tính trên toàn bộ ô trống của bản đồ.
- Gazebo: `cov` và `cov_all` theo phần trăm; AUC theo tỷ lệ; T50–T99 trong bảng nguồn tính theo bước tương đương. Tổng hợp sử dụng đủ 9 lượt; `illustration_selection.json` chỉ ghi các lượt minh họa.
- TurtleBot4: không có bản đồ chuẩn đủ tin cậy để tính coverage hoặc IoU; diện tích tính bằng m², thời gian bằng giây. MTP dừng do va chạm tại 802 s, so sánh diện tích trên 800 s đầu. Số quyết định SET trong bảng luận văn là 15, còn tệp chuỗi thời gian phục vụ hình chứa 14 bản ghi quyết định; giữ nguyên cả hai nguồn, không bổ sung bản ghi giả định.

Không bao gồm rosbag, video dung lượng lớn hoặc toàn bộ ảnh từng bước; dữ liệu gốc được lưu riêng.
