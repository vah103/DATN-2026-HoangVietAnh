# Gazebo — GĐ2 ba cửa

TurtleBot4 trong môi trường GĐ2 mở ba cửa, với vị trí xuất phát mặc định (x = 14,3 m, y = −7,8 m, yaw = 0). ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox, Nav2 MPPI và StoppedGoalChecker. LiDAR 12 m, 1080 tia, 360°, 10 Hz. Bản đồ SLAM 0,05 m/ô, lưới lập kế hoạch 0,1 m/ô. Vận tốc giới hạn 0,26 m/s và 1 rad/s; ngân sách 575,769 s mô phỏng (500 bước tương đương). Khởi tạo quan sát khi robot đứng yên.

![Bản đồ SLAM và quỹ đạo trong Gazebo](../docs/images/gazebo-trajectories.png)

*Bản đồ SLAM và quỹ đạo tại mốc 250 của lượt có AUC cao nhất theo từng phương pháp trong thực nghiệm Gazebo.*

## Cấu trúc

- worlds/: world SDF của GĐ2 ba cửa.
- urdf/: mô hình TurtleBot4 và RPLIDAR; dùng gói ROS nav2_minimal_tb4_description.
- config/: thông số Nav2, SLAM, bridge và behavior tree.
- nodes/: chuyển đổi scan, lưới SLAM 10 cm và cổng kiểm tra an toàn mô phỏng.
- planner_worker.py: dự đoán LaMa và gọi trực tiếp methods/mapex, methods/mtp, methods/set.
- planner_node.py: nhận bản đồ và TF, chuyển tọa độ, kiểm tra đường đi Nav2, gửi/hủy mục tiêu và quản lý ngân sách.
- launch/gd2.launch.py: khởi chạy hệ thống và ghi rosbag.

World, cấu hình Nav2 và SLAM được lấy từ cấu hình thực nghiệm GĐ2. Planner nhận bản đồ quan sát, không dùng bản đồ chuẩn hoặc pose thật Gazebo để chọn mục tiêu. Topic pose thật chỉ được ghi phục vụ đánh giá.

## Cài đặt và chạy

Cần ROS 2 Jazzy và các gói Gazebo Harmonic, ros_gz_bridge, ros_gz_sim, robot_state_publisher, xacro, nav2_minimal_tb4_description, Nav2 (bao gồm MPPI), slam_toolbox, rosbag2 SQLite3. Chuẩn bị môi trường Python của LaMa/MapEx theo docs/mapex_setup.md và ba checkpoint trong pretrained_models/README.md. Môi trường ROS dùng Python hệ thống; tiến trình planner dùng interpreter ML riêng. Nếu range_libc không nằm trong site-packages của interpreter ML, truyền thư mục module qua planner_extra_pythonpath.

Chỉ chạy một phiên mô phỏng trong domain 98. Không dùng launch này cho robot thật.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
export GZ_PARTITION="gd2_${USER}_$$"

ros2 launch gazebo/launch/gd2.launch.py \
  method:=mtp \
  output:=runs/gazebo_mtp \
  planner_python:=/path/to/ml_env/bin/python \
  lama_root:=/path/to/lama
```

Đổi method thành mapex hoặc set. Không chạy PIPE trong Gazebo. Đặt device:=cuda nếu môi trường ML có GPU phù hợp. Nếu cần thư viện động riêng của môi trường ML, dùng planner_ld_library_path. Đầu ra phải là thư mục mới; gồm rosbag, dữ liệu đầu vào từng quyết định, log chọn mục tiêu và trạng thái kết thúc.
