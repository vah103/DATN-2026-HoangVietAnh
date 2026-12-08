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

Coverage (độ bao phủ) là tỷ lệ không gian trống đã quan sát trong phạm vi đánh giá. AUC chuẩn hóa là độ bao phủ trung bình trong ngân sách thực nghiệm; giá trị lớn hơn biểu thị khả năng thu nhận thông tin sớm và duy trì độ bao phủ cao. Trên robot thật, diện tích trống ghi nhận từ SLAM được sử dụng thay cho coverage do không có bản đồ chuẩn đủ tin cậy.

### 1. Mô phỏng 2D trên KTH

So sánh MapEx, PIPE, MTP và SET trên ba bản đồ KTH49, KTH50, KTH51, mỗi bản đồ có ba vị trí xuất phát. Ngân sách mỗi lượt là 1000 bước.

![Độ bao phủ trung bình trên KTH](../docs/images/kth-coverage.png)

*Độ bao phủ theo thời gian: (a) trung bình cả 9 cấu hình; (b) trung bình 6 cấu hình trên KTH49 và KTH50; (c) trung bình 3 cấu hình trên KTH51.*

![IoU lớp vật cản trên KTH](../docs/images/kth-iou.png)

*IoU lớp vật cản trung bình trên 9 cấu hình, thể hiện mức độ trùng khớp giữa vật cản trong bản đồ hoàn thiện và bản đồ chuẩn (giá trị càng cao càng tốt).*

Dữ liệu: [tổng hợp KTH](kth/summary.csv), [IoU](iou/summary.csv).

### 2. Mô phỏng 2D trên GĐ2

So sánh MapEx, MTP và SET trên hai cấu hình GĐ2 mở toàn bộ cửa và mở ba cửa, cùng vị trí xuất phát và ngân sách 500 bước. Coverage được tính trên phần không gian trống có thể tiếp cận.

![Độ bao phủ trên hai cấu hình GĐ2](../docs/images/gd2-coverage.png)

*Độ bao phủ theo thời gian: (a) mở toàn bộ cửa; (b) mở ba cửa.*

![Bản đồ quan sát và quỹ đạo trên GĐ2](../docs/images/gd2-trajectories.png)

*So sánh tại bước 250. Hàng trên: mở toàn bộ cửa; hàng dưới: mở ba cửa. Màu quỹ đạo thể hiện thời gian; vòng tròn rỗng là vị trí xuất phát, chấm đen là vị trí robot, chấm đỏ là vị trí chọn mục tiêu mới.*

Dữ liệu: [kết quả từng lượt GĐ2](gd2/metrics.csv).

### 3. Mô phỏng Gazebo

TurtleBot4 khám phá GĐ2 mở ba cửa với SLAM Toolbox và Nav2 MPPI. Mỗi phương pháp có ba lượt chạy, ngân sách khoảng 576 giây mô phỏng.

![Độ bao phủ theo thời gian mô phỏng Gazebo](../docs/images/gazebo-coverage.png)

*Đường biểu diễn là coverage trung bình của ba lượt mỗi phương pháp; vùng tô màu biểu thị khoảng từ giá trị nhỏ nhất đến lớn nhất.*

![Bản đồ SLAM và quỹ đạo Gazebo](../docs/images/gazebo-trajectories.png)

*Minh họa tại mốc 250 bước tương đương của lượt có AUC cao nhất mỗi phương pháp, không phải trung bình ba lượt. Trắng: ô trống; xám đậm: vật cản; xám nhạt: chưa quan sát. Vòng tròn rỗng là vị trí xuất phát, chấm đen là robot; màu quỹ đạo thể hiện thời gian.*

Dữ liệu: [tổng hợp 9 lượt Gazebo](gazebo/summary.csv).

### 4. Thực nghiệm TurtleBot4

Ba phương pháp được thực nghiệm trên robot thật tại GĐ2, mỗi phương pháp một lượt với ngân sách 900 giây. Robot sử dụng SLAM Toolbox và Nav2 DWB. MTP dừng do va chạm ở giây 802; vì vậy mốc 800 giây được dùng để so sánh trên cùng khoảng thời gian.

![Diện tích không gian trống trên TurtleBot4](../docs/images/turtlebot4-area.png)

*Diện tích trống ghi nhận từ bản đồ SLAM theo thời gian. Đường chấm đứng đánh dấu mốc so sánh chung 800 giây.*

![Bản đồ SLAM và quỹ đạo robot thật](../docs/images/turtlebot4-maps.png)

*Các cột lần lượt là 300, 600 và 900 giây; ô cuối của MTP là thời điểm dừng ở giây 802. Trắng: ô trống đã quan sát; xám nhạt: chưa quan sát; đường xám: quãng đường đã đi; chấm đỏ: vị trí robot khi chọn mục tiêu mới; chấm đen: vị trí robot tại mốc hiển thị. Số ở góc mỗi ô là diện tích trống đã ghi nhận.*

Dữ liệu: [bảng kết quả TurtleBot4](turtlebot4/summary.csv).

## Nguồn dữ liệu

Nguồn dữ liệu: các kết quả thực nghiệm sử dụng trong luận văn đồ án tốt nghiệp. Các tệp số liệu và đường cong mô phỏng được lưu nguyên trạng. `kth/thesis_computation_summary.csv` lấy từ bảng chi phí tính toán trong luận văn. Số liệu TurtleBot4 lấy từ bảng kết quả và dữ liệu phục vụ hình trong luận văn.

- KTH: coverage và AUC là tỷ lệ từ 0 đến 1, ngân sách 1000 bước. `metrics.csv` gồm từng lượt; `summary.csv` là tổng hợp theo phương pháp.
- GĐ2: ngân sách 500 bước; `coverage_reachable` và `auc_reachable` tính trên thành phần có thể tiếp cận; các trường `*_all` tính trên toàn bộ ô trống của bản đồ.
- Gazebo: `cov` và `cov_all` theo phần trăm; AUC theo tỷ lệ; T50–T99 trong bảng nguồn tính theo bước tương đương. Tổng hợp sử dụng đủ 9 lượt; `illustration_selection.json` chỉ ghi các lượt minh họa.
- TurtleBot4: không có bản đồ chuẩn đủ tin cậy để tính coverage hoặc IoU; diện tích tính bằng m², thời gian bằng giây. MTP dừng do va chạm tại 802 s, so sánh diện tích trên 800 s đầu. Số quyết định SET trong bảng luận văn là 15, còn tệp chuỗi thời gian phục vụ hình chứa 14 bản ghi quyết định; giữ nguyên cả hai nguồn, không bổ sung bản ghi giả định.

Không bao gồm rosbag, video dung lượng lớn hoặc toàn bộ ảnh từng bước; dữ liệu gốc được lưu riêng.
