# Mô phỏng khám phá 2D

Bốn phương pháp sử dụng chung môi trường lưới chiếm chỗ, cảm biến mô phỏng và bộ dự đoán LaMa. GĐ2 là bản đồ mặc định; có thể chọn GĐ2 mở ba cửa hoặc KTH thông qua danh mục bản đồ.

![Hai cấu hình mặt bằng GĐ2](../docs/images/gd2-layout.png)

## Chạy mô phỏng

Sau khi [cài đặt](../docs/install.md), chọn phương pháp và bản đồ:

```bash
python -m simulation_2d.mapex_runner --map GD2 --output runs/mapex
python -m simulation_2d.mtp_runner --map GD2 --output runs/mtp
python -m simulation_2d.set_runner --map GD2 --output runs/set
python -m simulation_2d.pipe_runner --map GD2 --output runs/pipe
```

| Cấu hình | GĐ2 | KTH |
| --- | --- | --- |
| Ngân sách | 500 bước | 1000 bước |
| Tầm cảm biến | 12 m | 20 m |
| Độ phân giải | 0,1 m/ô | 0,1 m/ô |
| Dịch chuyển | 3 ô/bước | 3 ô/bước |

Dùng `--map GD2_3DOORS` cho cấu hình ba cửa. Xem [danh mục bản đồ](../maps/README.md) để chọn vị trí xuất phát. Đường dẫn đầu ra phải chưa tồn tại. Kết quả tạo mới không ghi đè dữ liệu luận văn trong `results/`.
