# PIPE — mô phỏng 2D

Sử dụng cùng môi trường phụ thuộc và ba mô hình LaMa với MapEx (xem mapex_setup.md).

```bash
python -m simulation_2d.pipe_runner --map GD2 --output PATH_TO_NEW_OUTPUT
```

GĐ2: 500 bước, tầm cảm biến 12 m; KTH: 1000 bước, tầm cảm biến 20 m. Cả hai dùng độ phân giải 0,1 m/ô và 3 ô/bước. Chọn bản đồ bằng --map; mặc định GD2. PIPE có thể chạy trên cả hai nhóm bản đồ, nhưng số liệu PIPE trong luận văn được thu thập trên KTH. Bộ tính điểm sử dụng hai tiến trình CPU song song bằng multiprocessing (spawn). Cần Linux và ít nhất hai lõi CPU khả dụng. Các tiến trình dùng lại vùng nhớ ánh xạ chỉ đọc và không tải mô hình LaMa. Không yêu cầu checkout PIPE bên ngoài.

Log `pipe_decisions.jsonl` ghi điểm từng đường đi, lợi ích, số điểm lấy mẫu và thời gian tính toán.
