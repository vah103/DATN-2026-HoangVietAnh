# MTP — Lập kế hoạch hành trình đa mục tiêu

MTP đánh giá tâm cụm biên bằng số ô trống mới kỳ vọng, sử dụng BFS để ước lượng thời gian di chuyển và A* để kiểm tra khả năng thực thi mục tiêu trong ngân sách còn lại.

- Xác suất trống: 1 trừ xác suất vật cản trung bình của ba mô hình LaMa.
- Lợi ích được tính tại tâm biên gốc; chi phí đến mục tiêu có thể thực thi.
- Không giới hạn số ứng viên hợp lệ có lợi ích dương; chỉ gộp các mục tiêu thực thi trùng tọa độ.
- Hàm mục tiêu J = tổng lợi ích biên nhân với thời gian còn lại tại mỗi điểm đến.
- Hành trình tối đa 20 mục tiêu, hai vòng cải thiện, Or-opt tối đa 3 điểm, Held–Karp trên tối đa 10 điểm đầu.
- FEAS luôn bật; không lập kế hoạch lại sớm. Thực hiện mục tiêu đầu tiên khả thi của hành trình. Khi không tìm được mục tiêu MTP khả thi, sử dụng thứ tự điểm MapEx làm fallback.

`planner.py` và `tour_optimizer.py` là triển khai duy nhất. Không có chế độ chọn phiên bản hoặc chọn thuật toán thay thế. `simulation_2d/mtp_policy.py` kết nối với lớp thực thi dùng chung, giữ khác biệt kiểm tra hình học giữa KTH và GĐ2.
