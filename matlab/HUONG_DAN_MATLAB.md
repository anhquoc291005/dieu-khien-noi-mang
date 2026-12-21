# Hướng dẫn chạy mô phỏng bằng MATLAB

File [mo_phong_doi_hinh.m](mo_phong_doi_hinh.m) là bản MATLAB của thí nghiệm **ngũ giác, đồ thị cứng toàn cục** (Bảng 5.1d) trong bài báo Xiao & Zhou (2023). Nó cài đặt đúng hệ (3.4) giống [code/model.py](../code/model.py): lực thế + đồng thuận hướng + đồng thuận vận tốc.

## Yêu cầu

- MATLAB R2016b trở lên (script có hàm cục bộ ở cuối file).
- Không cần toolbox nào. Hàm `yline` cần R2018b; nếu dùng bản cũ, xóa dòng `yline(...)` (chỉ là đường tham chiếu).

## Cách chạy

1. Mở MATLAB, chuyển thư mục làm việc vào thư mục `matlab/` của repo:
   ```matlab
   cd('đường/dẫn/tới/dieu-khien-noi-mang/matlab')
   ```
2. Chạy:
   ```matlab
   mo_phong_doi_hinh
   ```
   Hoặc mở file rồi bấm **Run** (F5). Thời gian chạy khoảng vài chục giây.

## Kết quả

Cửa sổ lệnh in sai số hình dạng cuối của từng seed thử, rồi báo seed hội tụ. Hai cửa sổ hình:

| Hình | Nội dung |
|---|---|
| Quỹ đạo & đội hình | Quỹ đạo 5 agent; đội hình ở thời điểm cuối cùng với mũi tên vận tốc |
| Khoảng cách, năng lượng, vận tốc | Khoảng cách các cạnh tiến về d*; sai lệch (log); năng lượng Ep, Ek, tổng; độ lệch vận tốc → 0 |

Hội tụ đúng khi sai số hình dạng < `cfg.tol` (đội hình đúng ngũ giác, các agent cùng vận tốc).

## Tham số chỉnh trong khối `THAM SO`

| Tham số | Ý nghĩa | Mặc định |
|---|---|---|
| `cfg.k` | hệ số đồng thuận vận tốc (thử 0, 0.5, 2 để so sánh) | 1.0 |
| `cfg.T` | thời gian mô phỏng | 300 |
| `cfg.seed`, `cfg.maxTry` | seed bắt đầu và số seed thử liên tiếp | 3, 30 |
| `cfg.useDir` | bật/tắt thành phần đồng thuận hướng | true |
| `cfg.side` | cạnh ngũ giác mục tiêu | 5 |
| `cfg.edges` | danh sách cạnh đồ thị (đổi sang Bảng 5.1b/c/e để thấy khác biệt) | Bảng 5.1d |

Ví dụ đồ thị Bảng 5.1b (không cứng) — đội hình thường không giữ được hình:
```matlab
cfg.edges = [1 2; 1 5; 2 3; 3 4; 4 5];
```

## Lưu ý

- Điều kiện đầu ngẫu nhiên; bài báo và bản Python đều cho thấy chỉ **một phần** điều kiện đầu hội tụ về đúng đội hình (hệ có các cực tiểu khác, ví dụ đội hình lật gương). Vì vậy script tự thử các seed liên tiếp tới khi tìm được ca hội tụ. Bộ sinh số ngẫu nhiên của MATLAB khác NumPy nên ca hội tụ **không trùng** với bản Python.
- Nếu không seed nào hội tụ, tăng `cfg.maxTry` hoặc `cfg.T`.
- Tích phân dùng `ode45` (RelTol 1e-8); bản Python dùng DOP853, kết quả tương đương về định tính.
- Tôi không có MATLAB trong môi trường này nên **chưa chạy thử**; nếu gặp lỗi cú pháp/phiên bản, báo lại để sửa.
