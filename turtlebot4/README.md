# TurtleBot4 — thực nghiệm robot thật

Tầng tích hợp sử dụng ROS 2 Humble, SLAM Toolbox, Nav2 DWB, bộ ba mô hình LaMa và các thuật toán chung trong methods/. Không sử dụng mã điều khiển Gazebo để điều khiển robot thật.

<p align="center"><img src="../docs/images/turtlebot4.jpg" alt="Robot TurtleBot4 trong môi trường thực nghiệm GĐ2" width="420"></p>

*Robot TurtleBot4 và môi trường thực nghiệm tại Giảng đường 2.*

| Thông số | Giá trị |
| --- | --- |
| LiDAR | 12 m, 360° |
| SLAM | 0,05 m/ô |
| Lưới lập kế hoạch | 0,1 m/ô |
| Điều khiển cục bộ | DWB |
| Vận tốc tối đa | 0,26 m/s |
| Vận tốc góc tối đa | 1 rad/s |
| Ngân sách | 900 s |

config/ chứa thông số SLAM và Nav2 của bộ chạy robot thật, behavior tree và QoS ghi dữ liệu. snapshot.py chuyển lưới SLAM sang 10 cm và chuyển đổi hệ tọa độ, giữ ô chưa biết riêng với ô trống. planner.py dùng common/live_planner.py (cũng dùng bởi Gazebo), gọi methods/mapex, methods/mtp, methods/set. MTP/SET sử dụng ngân sách 780 bước tương đương theo 0,26/0,30 bước mỗi giây; không dùng bản đồ chuẩn.

## Đánh giá một snapshot đã lưu (không điều khiển robot)

Chuẩn bị Python ML, LaMa và checkpoint theo docs/mapex_setup.md. Snapshot là JSON gồm map (height, width, resolution, origin, data nén zlib/base64 int8) và pose_in_map.position (x,y,z). Ví dụ:

```bash
python -m turtlebot4.planner --method mtp \
  --snapshot snapshot.json --elapsed 120 \
  --models pretrained_models/weights/lama_ensemble \
  --output proposal.json
```

Đầu ra chỉ là đề xuất mục tiêu, không phát lệnh di chuyển. Lệnh đánh giá một snapshot là độc lập; phiên thực nghiệm liên tục dùng planner_worker.py để lưu trạng thái giữa các quyết định.

## Giao diện hệ giám sát vật lý

planner_worker.py và worker_client.py duy trì một tiến trình lập kế hoạch cho mỗi lượt chạy, nạp LaMa một lần và giữ trạng thái SET trong bộ nhớ. Khi SLAM mở rộng hoặc dịch gốc lưới theo số nguyên ô, nhãn cấu trúc được chuyển sang lưới mới; nếu hệ tọa độ không tương thích thì khởi tạo lại trạng thái để tránh liên kết sai. Worker dừng khi phiên kết thúc, có tín hiệu dừng hoặc lỗi; không tự khởi động lại trong cùng lượt.

supervisor_adapter.make_driver(...) là factory để nối bộ lập kế hoạch chung vào hệ giám sát TurtleBot4 đã cài đặt. plan_preview.py giữ các bước kiểm tra danh tính bản đồ, thời điểm, TF, cảm biến, điểm đích, khoảng cách an toàn và đường Nav2. Factory kế thừa lớp thực thi hiện có; không thay thế bộ điều khiển chuyển động, cổng an toàn trên Pi, cơ chế cấp lease, nhận diện robot, xác nhận người vận hành, kiểm tra pin/hazard/dock/kidnap, dừng khẩn cấp, ghi rosbag hoặc watchdog 900 s.

Dùng factory dưới dạng context manager (with make_driver(...) as driver) hoặc gọi driver.close() trong finally để đóng tiến trình lập kế hoạch. Cần triển khai hệ giám sát vật lý tương ứng trên máy điều khiển và nối factory vào điểm tạo session của launcher trước khi sử dụng robot. Không có lệnh tự khởi động hoặc tự arm trong thư mục này. Người vận hành phải kiểm tra tại chỗ, xác nhận đúng robot, bảo đảm SLAM, Nav2, cảm biến, cổng an toàn và cơ chế dừng hoạt động. Không sử dụng cổng an toàn Gazebo trên robot thật. Không chạy đồng thời hai robot. Bộ tích hợp không dùng đường đi bootstrap của bộ điều khiển cũ; nếu chưa có đủ không gian quan sát an toàn thì dừng.
