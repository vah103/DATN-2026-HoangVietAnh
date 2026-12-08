# SET — Định hướng mục tiêu dựa trên cấu trúc không gian

SET trích xuất cấu trúc từ bản đồ quan sát và dự đoán LaMa, kết hợp các nút cấu trúc với tâm cụm biên, rồi lựa chọn một mục tiêu theo tỷ số lợi ích trên chi phí di chuyển.

![Minh họa các nút cấu trúc và mục tiêu SET](../../docs/images/set-structure.png)

*Khung xương, cửa, điểm giao nhánh và điểm cuối nhánh trong một quyết định SET trên KTH49.*

- Ngưỡng giả thuyết xác suất vật cản: 0,35; 0,50; 0,65.
- Phạm vi dự đoán cấu trúc: 3 m; bán kính mở hình thái 0,3 m; cắt nhánh xương ngắn hơn 1 m.
- Cửa được xác định qua điểm hẹp trên xương và bằng chứng đầu mút tường; hợp nhất cửa giữa các giả thuyết trong 1 m.
- Ứng viên: cửa, nút giao, đầu mút xương và tâm cụm biên. Nút cấu trúc phải nằm trên ô đã quan sát là trống.
- Gộp ứng viên trong 1 m theo thứ tự ưu tiên cửa > nút giao > đầu mút > biên.
- Lợi ích số ô trống mới kỳ vọng tại tọa độ ứng viên gốc; chi phí BFS tới mục tiêu thực thi; FEAS luôn bật.
- Điểm số gain/time, không giới hạn số ứng viên khả thi có lợi ích dương, không tối ưu hành trình đa mục tiêu và không lập kế hoạch lại sớm.
- Nếu không có mục tiêu SET khả thi, dùng thứ tự điểm MapEx làm fallback.

`structure.py` chứa một bộ trích xuất cấu trúc cố định; `structural_candidates.py` tạo các nút ứng viên; `planner.py` xếp hạng ứng viên. Các thông tin vùng và chuỗi xương nội bộ phục vụ mô tả cấu trúc, không tạo ứng viên bổ sung.
