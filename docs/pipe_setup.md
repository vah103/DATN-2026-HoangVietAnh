# PIPE — mô phỏng 2D KTH

Sử dụng cùng môi trường phụ thuộc và ba mô hình LaMa với MapEx (xem mapex_setup.md).

```bash
python -m simulation_2d.pipe_runner --map KTH49 --pose P00 --output PATH_TO_NEW_OUTPUT
```

KTH: 1000 bước, độ phân giải 0,1 m/ô, tầm cảm biến 20 m và 3 ô/bước. PIPE chỉ áp dụng cho KTH trong phạm vi đồ án. Bộ tính điểm sử dụng hai tiến trình CPU song song bằng multiprocessing (spawn). Cần Linux và ít nhất hai lõi CPU khả dụng. Các tiến trình dùng lại vùng nhớ ánh xạ chỉ đọc và không tải mô hình LaMa. Không yêu cầu checkout PIPE bên ngoài.

Log `pipe_decisions.jsonl` ghi điểm từng đường đi, lợi ích, số điểm lấy mẫu và thời gian tính toán.
