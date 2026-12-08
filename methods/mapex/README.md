# MapEx

Phương pháp nền: tâm cụm biên, dò tia xác suất, tổng phương sai ở ô chưa biết, chia cho khoảng cách Euclid. Chọn mục tiêu theo điểm số; điều hướng bằng A*.

`planner.py` là bộ đánh giá duy nhất. Tầm dò tia được truyền từ thiết lập cảm biến. Không có tùy chọn chuyển sang biến thể thuật toán khác. Cơ chế điều chỉnh mục tiêu GĐ2 nằm ở lớp thực thi, không thay công thức xếp hạng.

Mã kế thừa [MapEx (AirLab)](https://github.com/castacks/MapEx), xem giấy phép tại `common/LICENSE-MapEx`. Bộ LaMa gồm ba mô hình; không huấn luyện lại.
