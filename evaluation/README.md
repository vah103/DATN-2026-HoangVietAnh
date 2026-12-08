# Đánh giá thực nghiệm

Các hàm độc lập với phương pháp khám phá, sử dụng NumPy, SciPy và Matplotlib.

| File | Nội dung |
| --- | --- |
| coverage.py | Độ bao phủ ô trống và miền có thể tiếp cận |
| auc.py | AUC coverage trung bình trên ngân sách cố định |
| exploration_time.py | Bước đầu tiên đạt T50–T99 |
| iou.py | IoU lớp vật cản, ô trống và mIoU |
| travel_distance.py | Quãng đường từ chuỗi vị trí |
| computation_time.py | Thống kê thời gian lựa chọn mục tiêu |
| observed_area.py | Diện tích trống SLAM và trung bình theo thời gian |
| summarize.py | Tính lại chỉ số từ chuỗi đã lưu, tổng hợp trung bình và độ lệch chuẩn mẫu |
| plot.py | Vẽ đường coverage, IoU và diện tích trống |

Chạy tại thư mục gốc:

```bash
python -m evaluation.summarize --results results --output evaluation_output
python -m evaluation.plot --results results --output evaluation_figures
```

Mỗi lệnh tạo thư mục đầu ra mới, không ghi đè dữ liệu nguồn.

## Quy ước

- Coverage: giao ô đã quan sát trống với ô trống GT, chia số ô trống GT trong phạm vi đánh giá. GĐ2 dùng miền liên thông 4 hướng từ vị trí xuất phát.
- AUC: trung bình các mẫu coverage trong ngân sách; giữ giá trị cuối khi kết thúc sớm.
- IoU: ô đã biết dùng nhãn quan sát, ô chưa biết dùng mean LaMa tại quyết định gần nhất, ngưỡng vật cản >=0,5. Footprint proxy là giãn ô trống GT 3 ô (4 hướng) và lấp lỗ. AUC IoU là trung bình tại bước 0,10,...; mẫu cuối ngân sách dùng riêng cho IoU cuối. Union rỗng trả về giá trị thiếu.
- Gazebo sử dụng coverage đã trích xuất từ LiDAR và vị trí thực; T90/T95 có thể quy đổi sang giây theo thời lượng một bước tương đương. Không tính IoU dự đoán khi không có dữ liệu.
- TurtleBot4: diện tích ô trống nhân bình phương độ phân giải, so sánh trong 800 giây đầu. Tệp tính lại dùng giữ giá trị mẫu SLAM gần nhất trong từng khoảng thời gian. Bảng luận văn lưu tại results/turtlebot4/summary.csv; không thay thế bảng này bằng kết quả tính từ chuỗi phục vụ hình.

Tệp kết quả lưu sẵn đủ để tính lại AUC, ngưỡng coverage, tổng hợp IoU từ chuỗi đã trích và dựng biểu đồ. Muốn tính lại IoU từ bản đồ gốc hoặc tính quãng đường và thời gian lựa chọn mục tiêu cho toàn bộ các lượt cần cung cấp lưới dự đoán, quỹ đạo hoặc log tương ứng.
