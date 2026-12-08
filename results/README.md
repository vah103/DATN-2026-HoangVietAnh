# Kết quả thực nghiệm

Dữ liệu thực nghiệm đã thu thập dùng trong luận văn, tách khỏi mã triển khai thống nhất cuối cùng trong repository. Một số lượt KTH được thực hiện bằng các triển khai trong quá trình nghiên cứu; không mặc định các kết quả lưu tại đây được sinh ra từ mã hiện tại. `run_index.json` giữ định danh lượt chạy, nhãn triển khai gốc và vị trí trong kho dữ liệu nghiên cứu để tra cứu.

| Nhóm | Số lượt | Nội dung |
| --- | ---: | --- |
| kth/ | 36 | 3 bản đồ × 3 vị trí × 4 phương pháp; coverage, AUC, IoU |
| gd2/ | 6 | Full và 3 Doors, P03, 3 phương pháp |
| gazebo/ | 9 | GĐ2 3 Doors, 3 lượt mỗi phương pháp |
| turtlebot4/ | 3 | Diện tích quan sát, quỹ đạo SLAM, quyết định và ảnh lưới bản đồ |
| iou/ | 42 | Tổng hợp IoU của các lượt mô phỏng 2D |

Nguồn mô phỏng: bộ kết quả ngày 03/12/2026 của kho dữ liệu nghiên cứu `tour-site-research-runs`. Các tệp số liệu và đường cong được sao chép nguyên trạng. `kth/thesis_computation_summary.csv` lấy từ bảng chi phí tính toán trong luận văn. Các số liệu TurtleBot4 lấy từ bản luận văn chốt ngày 06/12/2026 và các tệp dữ liệu phục vụ hình của cùng bản luận văn.

- KTH: coverage và AUC là tỷ lệ từ 0 đến 1, ngân sách 1000 bước. `metrics.csv` gồm từng lượt; `summary.csv` là tổng hợp theo phương pháp.
- GĐ2: ngân sách 500 bước; `coverage_reachable` và `auc_reachable` tính trên thành phần có thể tiếp cận; các trường `*_all` tính trên toàn bộ ô trống của bản đồ.
- Gazebo: `cov` và `cov_all` theo phần trăm; AUC theo tỷ lệ; T50–T99 trong bảng nguồn tính theo bước tương đương. Tổng hợp sử dụng đủ 9 lượt; `illustration_selection.json` chỉ ghi các lượt minh họa.
- TurtleBot4: không có bản đồ chuẩn đủ tin cậy để tính coverage hoặc IoU; diện tích tính bằng m², thời gian bằng giây. MTP dừng do va chạm tại 802 s, so sánh diện tích trên 800 s đầu. Số quyết định SET trong bảng luận văn là 15, còn tệp chuỗi thời gian phục vụ hình chứa 14 bản ghi quyết định; giữ nguyên cả hai nguồn, không bổ sung bản ghi giả định.

Không bao gồm rosbag, video dung lượng lớn hoặc toàn bộ ảnh từng bước; dữ liệu gốc được lưu riêng.
