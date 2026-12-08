# MapEx — thiết lập

Thực hiện [hướng dẫn cài đặt chung](install.md) trước. Chạy từ thư mục gốc repository. Cần môi trường Python tương thích với LaMa của MapEx, PyTorch, torchvision, NumPy, SciPy, OpenCV, scikit-image, albumentations, matplotlib, tqdm, OmegaConf, PyYAML, Numba, Shapely, pyastar2d và range_libc. Dùng hướng dẫn upstream tại https://github.com/castacks/MapEx/tree/53636bd1c79153acc3c74a532837d78c926bae5e để cài LaMa và range_libc; thêm thư mục LaMa đã checkout đúng commit vào PYTHONPATH.

Cú pháp sử dụng:

```bash
python -m simulation_2d.mapex_runner --map GD2 --pose P03 --output PATH_TO_NEW_OUTPUT
```

Chọn `--map GD2` (mặc định) hoặc `--map GD2_3DOORS` cho GĐ2; chọn `--map KTH49`, `KTH50` hoặc `KTH51` cho KTH. Vị trí mặc định là P03 cho GĐ2 và P00 cho KTH. KTH: 1000 bước, 20 m, inflation 3 ô; GĐ2: 500 bước, 12 m, inflation 7 ô và điều chỉnh mục tiêu tối đa 1,2 m. Cả hai dùng 250 tia dự đoán, 2500 tia cảm biến, 0,1 m/ô, 3 ô/bước và bán kính đạt mục tiêu 1 m.
