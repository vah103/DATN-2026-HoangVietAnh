# Bản đồ mô phỏng 2D

Bản đồ chiếm chỗ lưu dưới dạng NumPy (.npy): 0 = ô trống, 1 = vật cản; độ phân giải 0,1 m/ô. Tọa độ xuất phát trong catalog.json theo (hàng, cột) trên lưới chưa padding.

![Hai cấu hình mặt bằng Giảng đường 2](../docs/images/gd2-layout.png)

*GĐ2 mở toàn bộ cửa và GĐ2 mở ba cửa; vòng tròn biểu thị vị trí xuất phát.*

| Map | Mô tả | Pose |
| --- | --- | --- |
| GD2 | GĐ2 Full | P03 |
| GD2_3DOORS | GĐ2 3 Doors | P03 |
| KTH49 | KTH 50052749 | P00, P01, P02 |
| KTH50 | KTH 50052750 | P00, P01, P02 |
| KTH51 | KTH 50052751 | P00, P01, P02 |

GĐ2 là lựa chọn mặc định của cả MapEx, MTP, SET và PIPE. Bản đồ KTH được lấy từ bộ dữ liệu sử dụng trong [MapEx](https://github.com/castacks/MapEx).
