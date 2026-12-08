# Cài đặt

Môi trường lập kế hoạch: Linux x86-64, Python 3.6.13, PyTorch 1.10.2, torchvision 0.11.3. Đây là môi trường tương thích với LaMa gốc; dùng riêng, không thay thế Python hệ thống hay môi trường ROS. Python 3.6 đã hết hỗ trợ, vì vậy không dùng môi trường này cho dịch vụ công khai.

## 1. Thư viện

Cần Git, Conda/Mamba và trình biên dịch C/C++ (gcc, g++). Tại thư mục gốc:

```bash
export CC=/usr/bin/gcc CXX=/usr/bin/g++ LDSHARED="/usr/bin/gcc -shared"
conda env create -f environment.yml
conda activate datn-exploration
bash scripts/setup_upstream.sh
source scripts/activate_upstream.sh
```

environment.yml cài PyTorch CPU; requirements.txt chứa các phiên bản phụ thuộc chính. Script tải mã MapEx và LaMa ở commit cố định và biên dịch range_libc. Không tải checkpoint tự động. Nếu thư viện C++ của Conda cũ hơn trình biên dịch hệ thống và gặp lỗi GLIBCXX, trên Ubuntu x86-64 có thể dùng thư viện C++ hệ thống cho tiến trình ML:

```bash
export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6
```

Chỉ thiết lập khi cần; không áp dụng cho môi trường ROS. Cài đặt sạch có thể cần xử lý kho gói cũ do Python 3.6 không còn được hỗ trợ.

## 2. Checkpoint

Xem [pretrained_models/README.md](../pretrained_models/README.md). Tải ba checkpoint gốc MapEx, đặt trong pretrained_models/weights/lama_ensemble/train_1, train_2 và train_3, mỗi thư mục có config.yaml và models/best.ckpt. Tổng dung lượng khoảng 2,7 GB. Không cần mô hình big_lama.

## 3. Kiểm tra cài đặt

```bash
python -m unittest discover -s tests
python -m simulation_2d.mapex_runner --map GD2 --pose P03 --max-steps 1 --output runs/smoke_mapex
```

--max-steps chỉ giới hạn số bước chạy thử, không thay đổi ngân sách lập kế hoạch. Để chạy thực nghiệm đầy đủ, bỏ tham số này. Đầu ra phải là thư mục mới.

## 4. Chỉ xem kết quả

Không cần LaMa, PyTorch hoặc ROS để tổng hợp và vẽ biểu đồ từ dữ liệu lưu sẵn. Dùng môi trường Python 3.6 riêng và cài requirements-evaluation.txt:

```bash
python -m pip install -r requirements-evaluation.txt
python -m evaluation.summarize --output evaluation_output
python -m evaluation.plot --output evaluation_figures
```

## 5. ROS 2

Gazebo sử dụng ROS 2 Jazzy và TurtleBot4 thật dùng ROS 2 Humble; không dùng Python ML để chạy các node ROS. Xem [Gazebo](../gazebo/README.md) và [TurtleBot4](../turtlebot4/README.md). Tầng robot thật yêu cầu hệ giám sát an toàn vật lý đã cài đặt riêng.
