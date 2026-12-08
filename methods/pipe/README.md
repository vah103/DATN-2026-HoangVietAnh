# PIPE — Pathwise Information Gain with Map Predictions

Phương pháp đối chứng, tích hợp vào môi trường mô phỏng 2D dùng chung với GĐ2 và KTH.

- Tìm đường A* bốn hướng đến từng tâm cụm biên hoặc điểm tiếp cận khả thi sau điều chỉnh trên GĐ2.
- Lấy mẫu đường đi mỗi 3 ô (chỉ số 2, 5, 8, ...).
- Dò tia xác suất từ các điểm lấy mẫu: 250 tia, tầm 12 m trên GĐ2 hoặc 20 m trên KTH, ngưỡng tích lũy 0,8.
- Hợp nhất vùng quan sát dọc đường đi và tính tổng phương sai các ô chưa quan sát, mỗi ô chỉ tính một lần.
- Chia lợi ích cho số điểm lấy mẫu (tối thiểu 1); chọn ứng viên theo điểm số giảm dần.
- Đánh giá các đường đi độc lập bằng hai tiến trình CPU song song.
- Giữ mục tiêu đến khi đạt hoặc không còn khả thi; không áp dụng MTP hoặc SET.

Triển khai tích hợp sử dụng bộ dự đoán và cảm biến chung, dò tia xác suất tích lũy và hợp nhất đa giác giữ các vùng rỗng.

Nguồn tham khảo: Baek et al., *PIPE Planner: Pathwise Information Gain with Map Predictions for Indoor Robot Exploration*, IROS 2025.
- Bài báo: https://arxiv.org/abs/2503.07504
- Mã nguồn tham khảo: https://github.com/castacks/pipe-planner/tree/e5bcb5ec4a9a13cbe14aa9f7850bc8b5989a2bb0
