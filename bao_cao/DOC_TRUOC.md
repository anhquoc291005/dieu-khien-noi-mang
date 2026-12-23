# Báo cáo LaTeX: cách dùng

1. **Điền thông tin bìa**: mở `bao_cao.tex`, tìm khối "THÔNG TIN TRÊN BÌA", điền họ tên và MSSV của hai học viên (`\HoTenMot`, `\MSSVMot`, `\HoTenHai`, `\MSSVHai`), `\MaLop`, `\GVHD`. Ví dụ: `\newcommand{\HoTenMot}{Nguyễn Văn A}`.
2. **Biên dịch bằng XeLaTeX** (không dùng pdfLaTeX):
   - Trên máy: `latexmk -xelatex bao_cao.tex`
   - Trên Overleaf: tải cả thư mục lên, vào Menu, chọn Compiler là XeLaTeX.
3. **Code Matlab** nằm trong `matlab/`. Mở Matlab tại thư mục đó rồi chạy `chay_tat_ca`. Phần `monte_carlo` chạy lâu nhất; muốn thử nhanh, đổi `1:200` thành `1:10`.

Mã Matlab đã chạy thử bằng GNU Octave 8.4, chưa chạy trên Matlab thật. Hình trong báo cáo vẽ bằng bản Python với cùng điều kiện đầu.
