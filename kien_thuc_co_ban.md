# Kiến thức cơ bản để hiểu bài thuyết trình

Tài liệu này giải thích đơn giản các khái niệm dùng trong bài, theo đúng thứ tự slide. Mỗi mục có: **ý tưởng**, **ví dụ dễ hình dung**, và **dùng ở slide nào**. Muốn đọc sâu hơn, xem Phần A trong `HUONG_DAN_VA_BAO_CAO.md`.

---

## 1. Hệ đa tác tử (multi-agent system) — slide 2

**Ý tưởng:** nhiều "agent" (robot, UAV, xe tự hành) cùng làm một việc. Không có ai chỉ huy (không leader). Mỗi agent chỉ nhìn thấy vài hàng xóm gần nó.

**Ví dụ:** đàn chim bay. Không con nào ra lệnh cho cả đàn, mỗi con chỉ nhìn mấy con bên cạnh, vậy mà cả đàn vẫn bay thành hình chữ V.

**Hai mục tiêu của bài:**
- **Đồng thuận (flocking):** mọi agent bay cùng vận tốc, cùng hướng.
- **Đội hình (formation):** khoảng cách giữa các agent đúng bằng khoảng cách mong muốn, nên cả đàn tạo thành một hình cho trước (ngũ giác, thập giác…).

**Lưu ý:** agent không cần GPS (vị trí tuyệt đối), nhưng cần đo được vị trí tương đối, vận tốc của hàng xóm và một hướng gốc chung (như la bàn).

---

## 2. Mô hình tích phân kép — slide 2

$$\dot r_i = v_i,\qquad \dot v_i = u_i$$

- $r_i$: vị trí, $v_i$: vận tốc, $u_i$: gia tốc (tín hiệu điều khiển).
- Đây chính là định luật Newton $F = ma$ với khối lượng bằng 1.
- Gọi là "tích phân kép" vì lấy tích phân gia tốc 2 lần mới ra vị trí.

**Ý nghĩa:** ta không "đặt" vị trí trực tiếp được, chỉ "đẩy" được. Agent có **quán tính**, nên có thể vọt lố, dao động. Vì vậy cần thêm thành phần giảm chấn (mục 7).

---

## 3. Đồ thị: ai nói chuyện với ai — slide 3

**Đồ thị** gồm các **đỉnh** (agent) và **cạnh** (hai agent trao đổi thông tin với nhau).

| Ma trận | Định nghĩa | Ý nghĩa |
|---|---|---|
| Ma trận kề $A$ | $a_{ij}=1$ nếu $i$, $j$ có cạnh nối | Ai là hàng xóm của ai |
| Ma trận bậc $D$ | đường chéo, $d_{ii}$ = số hàng xóm của $i$ | Mỗi agent có bao nhiêu hàng xóm |
| Ma trận Laplace $L$ | $L = D - A$ | Công cụ chính để phân tích |

**Ví dụ:** 3 agent nối thành đường 1–2–3:

$$A=\begin{pmatrix}0&1&0\\1&0&1\\0&1&0\end{pmatrix},\quad D=\begin{pmatrix}1&0&0\\0&2&0\\0&0&1\end{pmatrix},\quad L=\begin{pmatrix}1&-1&0\\-1&2&-1\\0&-1&1\end{pmatrix}$$

**Ba tính chất cần nhớ của $L$:**
1. Tổng mỗi hàng bằng 0, nên $L\mathbf 1 = 0$.
2. $L$ không âm: $x^\top L x = \tfrac12\sum a_{ij}(x_i-x_j)^2 \ge 0$.
3. Nếu đồ thị **liên thông** (đi từ đỉnh nào cũng tới được đỉnh khác) thì $Lx = 0$ **chỉ khi** mọi $x_i$ bằng nhau.

---

## 4. Đồng thuận (consensus) — slide 3, 6

Luật $\dot v = -kLv$ viết cho từng agent là:

$$\dot v_i = -k\sum_j a_{ij}(v_i - v_j)$$

**Ý tưởng:** mỗi agent tự chỉnh vận tốc của mình về phía trung bình của hàng xóm. Nhanh hơn hàng xóm thì giảm, chậm hơn thì tăng.

**Kết quả:** nhờ tính chất 3 ở trên, nếu đồ thị liên thông thì cuối cùng **mọi vận tốc bằng nhau**. Hệ số $k$ càng lớn thì kéo càng mạnh.

**Ví dụ đời thường:** một nhóm người đi bộ cùng nhau, ai cũng tự điều chỉnh bước chân theo người bên cạnh, cuối cùng cả nhóm đi đều.

---

## 5. Tính cứng của đồ thị (rigidity) — slide 3, 4 ⭐

Đây là ý quan trọng nhất. Hãy tưởng tượng mỗi cạnh là **một thanh cứng**, mỗi đỉnh là **một khớp xoay**.

| Loại | Nghĩa | Ví dụ với 5 điểm |
|---|---|---|
| **Không cứng** | Hình có thể bị bẻ cong mà các thanh không đổi độ dài | Vòng 5 thanh: lắc qua lắc lại được |
| **Cứng** | Không bẻ cong liên tục được, nhưng có thể "lật" một phần sang vị trí khác | 7 thanh: đỉnh 5 lật qua đường 1–4 được |
| **Cứng toàn cục** | Độ dài các thanh quyết định **duy nhất** hình dạng | 8 thanh, nối đủ chặt |

**Cần bao nhiêu cạnh?** Mỗi điểm trên mặt phẳng có 2 tọa độ, $N$ điểm có $2N$ bậc tự do. Cả hình được phép tịnh tiến (2) và quay (1) mà không đổi hình, nên còn $2N-3$ bậc tự do cần khóa, tức cần **ít nhất $2N-3$ cạnh** để cứng.
- $N=5$: cần 7 cạnh để cứng, ít nhất 8 cạnh để cứng toàn cục ($2N-2$).

**Cách máy tính kiểm tra:** lập **ma trận cứng** $R$ (mỗi hàng ứng với một cạnh). Đồ thị cứng khi $\operatorname{rank} R = 2N-3$.

**Định lý Laman:** đồ thị cứng (tổng quát) khi có $2N-3$ cạnh "phân bố đều", tức không có nhóm $k$ đỉnh nào bị nối thừa quá $2k-3$ cạnh.

**Định lý Jackson–Jordán:** cứng toàn cục khi đồ thị **3-liên thông** (bỏ 2 đỉnh bất kỳ vẫn liên thông) **và** cứng dư thừa (bỏ 1 cạnh bất kỳ vẫn cứng).

**Vì sao bài báo cần điều này?** Luật điều khiển chỉ ép **khoảng cách trên các cạnh**. Nếu đồ thị không cứng toàn cục, có nhiều hình khác nhau cùng thỏa mọi khoảng cách, và hệ có thể dừng ở hình sai.

---

## 6. Hàm thế nhân tạo (artificial potential) — slide 5

**Ý tưởng:** gắn giữa hai agent có cạnh nối một "lò xo ảo". Năng lượng lò xo nhỏ nhất khi khoảng cách đúng bằng $d^*$.

$$P(d) = \left(\frac{d^*}{d}\right)^2 + \ln\left(\frac{d}{d^*}\right)^2$$

- Cực tiểu tại $d = d^*$.
- **Lực** = $-$ đạo hàm của thế. Gần quá thì bị **đẩy** ra, xa quá thì bị **hút** lại.
- Khi $d \to 0$, lực đẩy rất lớn nên hai agent không đâm vào nhau.

**Ví dụ:** hòn bi lăn trong một cái bát. Đáy bát là $d^*$; bi lăn đi đâu cũng bị kéo về đáy.

---

## 7. Giảm chấn và hệ số k — slide 6, 10, 11

Không có ma sát, hòn bi trong bát sẽ lăn qua lăn lại mãi. Thành phần đồng thuận vận tốc $-k\sum(v_i - v_j)$ đóng vai trò **ma sát**: tiêu bớt năng lượng để hệ dừng lại ở đáy.

- $k = 0$: không có ma sát, năng lượng bảo toàn, hệ có thể dao động mãi.
- $k$ vừa phải: hội tụ nhanh.
- $k$ quá lớn: **quá cản**, giống bi lăn trong mật ong, rất chậm mới tới đáy.

---

## 8. Phương pháp Lyapunov — slide 7, 11

**Câu hỏi:** làm sao chứng minh hệ hội tụ mà không cần giải phương trình?

**Ý tưởng:** tìm một hàm $V$ giống như "năng lượng":
1. $V \ge 0$, và $V = 0$ (nhỏ nhất) ở trạng thái mong muốn.
2. Theo thời gian $V$ **không bao giờ tăng**: $\dot V \le 0$.

Khi đó hệ giống hòn bi chỉ lăn xuống dốc, không lăn lên, nên phải dần ổn định.

**Ví dụ:** con lắc có ma sát. Năng lượng (thế năng + động năng) giảm dần, nên con lắc cuối cùng đứng yên ở vị trí thấp nhất.

Trong bài: năng lượng cơ học $E$ = thế năng các lò xo ảo + động năng, và $\dot E = -\tfrac{k}{2}\sum a_{ij}\lVert v_i - v_j\rVert^2 \le 0$.

---

## 9. Nguyên lý bất biến LaSalle — slide 7

Lyapunov chỉ nói $V$ không tăng, chứ $\dot V \le 0$ (không phải $<0$) thì chưa chắc hệ về đúng chỗ. **LaSalle** bổ sung:

> Hệ sẽ hội tụ về tập lớn nhất mà trên đó $\dot V = 0$ và hệ **ở yên được trong tập đó**.

Trong bài: $\dot V = 0$ khi mọi agent cùng vận tốc. Khi cùng vận tốc thì hợp lực lên mỗi agent bằng 0. Có hai trường hợp:
- **Từng lực bằng 0:** mọi cạnh đúng $d^*$, đạt đội hình. ✅
- **Các lực triệt tiêu nhau:** cạnh không đúng nhưng kéo đẩy cân bằng, kẹt ở **cân bằng sai**. ❌

Tập điều kiện ban đầu dẫn đến trường hợp đúng được gọi là $U^0$. Bài báo không ước lượng nó; mô phỏng Monte Carlo (slide 12) cho thấy khoảng 37 % điều kiện đầu ngẫu nhiên bị kẹt.

---

## 10. Mô phỏng số và Monte Carlo — slide 8, 12

- **Giải phương trình vi phân bằng máy:** dùng bộ giải Runge–Kutta (DOP853 trong `scipy`), tính trạng thái từng bước nhỏ theo thời gian.
- **Monte Carlo:** chạy rất nhiều lần với điều kiện đầu ngẫu nhiên, rồi đếm tỉ lệ đạt / sai hình / kẹt. Dùng khi không tính được bằng công thức.

---

## Bảng tóm tắt nhanh

| Khái niệm | Một câu để nhớ |
|---|---|
| Tích phân kép | Chỉ điều khiển gia tốc, agent có quán tính |
| Laplace $L$ | Đo "độ chênh lệch" giữa hàng xóm; $Lx=0$ nghĩa là mọi người bằng nhau |
| Đồng thuận | Ai cũng chỉnh theo hàng xóm, cuối cùng giống nhau |
| Cứng toàn cục | Biết độ dài các cạnh là biết duy nhất hình |
| Hàm thế | Lò xo ảo, đúng khoảng cách thì năng lượng nhỏ nhất |
| Hệ số $k$ | Ma sát: ít quá thì dao động, nhiều quá thì chậm |
| Lyapunov | Năng lượng không tăng thì hệ phải ổn định |
| LaSalle | Chỉ ra hệ dừng ở đâu; có thể dừng ở cân bằng sai |

## Nên đọc theo thứ tự

1. Mục 1, 2, 3, 4: hiểu bài toán và đồng thuận (khoảng 15 phút).
2. Mục 5: tính cứng, phần quan trọng nhất (15 phút, thử vẽ hình 5 điểm ra giấy).
3. Mục 6, 7, 8, 9: hàm thế và chứng minh ổn định (20 phút).
4. Đọc lại kịch bản thuyết trình và đối chiếu với từng mục.
