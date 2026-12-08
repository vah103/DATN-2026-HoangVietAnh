# MTP — mô phỏng 2D

MTP dùng cùng môi trường phụ thuộc, mô hình và bản đồ với MapEx (xem mapex_setup.md).

Cú pháp sử dụng:

```bash
python -m simulation_2d.mtp_runner --map GD2 --pose P03 --output PATH_TO_NEW_OUTPUT
```

GĐ2 dùng `--environment gd2`. Hai môi trường dùng chung MTPPlanner, bộ tối ưu hành trình, dò tia và lợi ích kỳ vọng. Tầm cảm biến, ngân sách, inflation và cách kiểm tra mục tiêu là khác biệt môi trường. Mục tiêu trên KTH không được dời; GĐ2 có điều chỉnh tối đa 1,2 m.

Log `mtp_decisions.jsonl` chứa hành trình dự kiến, mục tiêu thực tế, FEAS và fallback. Các log tham chiếu điểm MapEx không phải kết quả lựa chọn MTP.
