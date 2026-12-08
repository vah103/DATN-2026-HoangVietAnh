# Mô hình dự đoán LaMa

Sử dụng ba checkpoint ensemble của MapEx: https://drive.google.com/drive/u/0/folders/1u9WZ9ftwaMbP-RVySuNSVEdUDV_x4Dw6

Giải nén theo cấu trúc `pretrained_models/weights/lama_ensemble/train_1`, `train_2`, `train_3`. Mỗi thư mục có `config.yaml` và `models/best.ckpt`. Không đưa checkpoint lớn vào Git. Kiểm tra quyền phân phối trước khi công bố dữ liệu.

LaMa upstream: https://github.com/castacks/lama (commit b61dcb33e063fe9586b50e2dc7b70f97d5046c1d).
