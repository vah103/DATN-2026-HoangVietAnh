# SET — mô phỏng 2D

SET dùng cùng môi trường phụ thuộc, mô hình và bản đồ với MapEx (xem mapex_setup.md).

Cú pháp sử dụng:

```bash
python -m simulation_2d.set_runner --map GD2 --pose P03 --output PATH_TO_NEW_OUTPUT
```

GĐ2 dùng `--environment gd2`. Cùng một bộ mã SET; chỉ thiết lập cảm biến, ngân sách, inflation và kiểm tra khả năng thực thi mục tiêu khác nhau. KTH không dời mục tiêu; GĐ2 dùng điều chỉnh tối đa 1,2 m.

Log `set_decisions.jsonl` ghi thông tin ứng viên cấu trúc, xếp hạng, FEAS, mục tiêu được chọn và fallback. Cấu trúc được lưu theo trạng thái giữa các quyết định, tái sử dụng trong cùng bước khi cần chọn lại mục tiêu.
