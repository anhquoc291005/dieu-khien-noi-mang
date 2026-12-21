# Điều khiển nối mạng: tái hiện bài báo về điều khiển đội hình hệ đa tác tử

Tái hiện mô phỏng và phân tích bài báo:

> Y. Xiao, L. Zhou, *Dynamic modelling and numerical simulation of formation control for intelligent multi-agent system with target geometric configuration*, Applied Mathematics and Computation **444** (2023) 127826. [doi:10.1016/j.amc.2022.127826](https://doi.org/10.1016/j.amc.2022.127826)

File PDF của bài báo không có trong repo vì lý do bản quyền; xem bài qua DOI ở trên.

## Nội dung

| File / thư mục | Nội dung |
|---|---|
| [HUONG_DAN_VA_BAO_CAO.md](HUONG_DAN_VA_BAO_CAO.md) | Báo cáo đầy đủ: kiến thức nền (có giải thích từng công thức), mô hình và chứng minh, kết quả tái hiện, thí nghiệm mở rộng, kịch bản slide, câu hỏi khi bảo vệ |
| [kien_thuc_co_ban.md](kien_thuc_co_ban.md) | Kiến thức cơ bản, giải thích đơn giản theo thứ tự slide |
| [kich_ban_thuyet_trinh.md](kich_ban_thuyet_trinh.md) | Kịch bản thuyết trình (13 slide, khoảng 14 phút) |
| [slide_thuyet_trinh.pptx](slide_thuyet_trinh.pptx) | Slide thuyết trình |
| [code/](code/) | `model.py` (hệ động lực, luật điều khiển), `graphs.py` (đồ thị, kiểm tra tính cứng), `run_all.py` (chạy toàn bộ thí nghiệm) |
| [matlab/](matlab/) | `mo_phong_doi_hinh.m` — mô phỏng bằng MATLAB (ngũ giác, đồ thị cứng toàn cục); xem [HUONG_DAN_MATLAB.md](matlab/HUONG_DAN_MATLAB.md) |
| [figures/](figures/) | Hình kết quả và `results.json` |

## Chạy lại mô phỏng

```bash
python3 -m venv .venv
.venv/bin/pip install numpy scipy matplotlib networkx
cd code
../.venv/bin/python run_all.py      # khoảng 10 phút, hình lưu trong figures/
```
