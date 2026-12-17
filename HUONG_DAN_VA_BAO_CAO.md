# Tái hiện bài báo: Điều khiển đội hình hệ đa tác tử với cấu hình hình học mục tiêu

> **Bài báo gốc:** Y. Xiao, L. Zhou, *Dynamic modelling and numerical simulation of formation control for intelligent multi-agent system with target geometric configuration*, Applied Mathematics and Computation **444** (2023) 127826. doi:10.1016/j.amc.2022.127826

Tài liệu gồm 3 phần:

- **Phần A – Kiến thức nền:** những gì cần hiểu để đọc được bài báo (đồ thị, tính cứng, hàm thế, đồng thuận, Lyapunov). Mỗi mục có phần **📐 Giải thích công thức** (dùng ở đâu, vì sao dùng, ý nghĩa); mục A7 là bảng tra nhanh công thức.
- **Phần B – Mô hình và chứng minh:** giải thích từng công thức, kèm nhận xét phản biện.
- **Phần C – Tái hiện mô phỏng:** code, kết quả, so sánh với bài báo và các thí nghiệm mở rộng.

Cuối tài liệu có **dàn ý slide** và **các câu hỏi thường gặp khi bảo vệ**.

---

## 0. Cách chạy code

```bash
cd "Dieu _khien_noi_mang"
python3 -m venv .venv && .venv/bin/pip install numpy scipy matplotlib networkx   # (đã cài sẵn)
cd code
../.venv/bin/python run_all.py          # ~10 phút, hình lưu trong figures/
```

| File                              | Nội dung                                                                                                                     |
| --------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| [code/model.py](code/model.py)     | Hệ động lực (3.4): hàm thế, 3 thành phần điều khiển, tích phân số, năng lượng, sai số hình dạng           |
| [code/graphs.py](code/graphs.py)   | Đội hình mục tiêu, đồ thị Bảng 5.1 và Hình 5.8; kiểm tra Laman, k-liên thông, cứng dư thừa, cứng toàn cục |
| [code/run_all.py](code/run_all.py) | Chạy tất cả thí nghiệm, vẽ hình, ghi `figures/results.json`                                                          |

---

# PHẦN A – KIẾN THỨC NỀN

## A1. Bài toán là gì?

Có N robot/UAV (gọi là **agent**) chuyển động trên mặt phẳng. Ta muốn chúng **tự tổ chức** (không có leader, không có GPS áp vị trí tuyệt đối) để:

1. tạo thành một **hình hình học cho trước** (ngũ giác, thập giác, …) — *formation*;
2. **cùng vận tốc, cùng hướng** khi di chuyển — *flocking / swarming*.

Mỗi agent chỉ dùng thông tin của **một vài hàng xóm**. Đây là *điều khiển đội hình dựa trên khoảng cách* (distance-based formation control): đội hình mục tiêu được mô tả bằng **khoảng cách** giữa các cặp agent.

> **Chính xác thì mỗi agent cần đo những gì?** Luật (3.2) cần nhiều hơn khoảng cách:
>
> | Đại lượng cần đo | Dùng cho thành phần | Cần hệ quy chiếu chung? |
> |---|---|---|
> | Vector vị trí tương đối $r_i-r_j$ (khoảng cách **và** phương) | (1) lực thế | Không: mỗi agent dùng hệ trục riêng của mình cũng được |
> | Vận tốc của hàng xóm $v_j$ | (3) đồng thuận vận tốc | Có |
> | Góc hướng tuyệt đối $\theta_j=\operatorname{atan2}(\dot y_j,\dot x_j)$ | (2) đồng thuận hướng | **Có**: cả đàn phải dùng chung một hướng gốc, ví dụ la bàn |
>
> Vì vậy câu đúng là: **không cần GPS** (vị trí tuyệt đối) và không cần leader, nhưng **cần chung một hệ quy chiếu hướng**.

**Ý tưởng của bài báo, gồm 4 bước:**

```
Hình mục tiêu ──► Thiết kế đồ thị CỨNG TOÀN CỤC ──► Khoảng cách mong muốn d*_ij trên mỗi cạnh
                                                              │
                     Lyapunov chứng minh ổn định ◄── Luật điều khiển u_i = lực thế + đồng thuận hướng + đồng thuận vận tốc
```

## A2. Mô hình tích phân kép (double integrator)

Theo định luật Newton (khối lượng = 1):

$$
\dot r_i = v_i,\qquad \dot v_i = u_i,\qquad r_i, v_i\in\mathbb R^2 .
$$

Ta không điều khiển trực tiếp vị trí hay vận tốc mà điều khiển **gia tốc** $u_i$, tức "lực" tác dụng lên agent. Mô hình này gần với robot và UAV thực hơn mô hình bậc 1 ($\dot r_i = u_i$), nhưng khó hơn vì có quán tính: agent có thể "vọt lố" và dao động.

#### 📐 Giải thích công thức A2

**Công thức $\dot r_i=v_i,\ \dot v_i=u_i$**

- **Dùng ở đâu:**
  - Đây chính là mô hình (3.4) của bài báo. Mọi phân tích ở phần B đều xuất phát từ nó.
  - Trong code: `FormationSystem.rhs` trong [code/model.py](code/model.py) trả về cặp $(v,\,u)$ để `solve_ivp` tích phân theo thời gian.
- **Vì sao dùng:**
  - Robot và UAV thật được điều khiển bằng **lực** (động cơ, cánh quạt), tức là bằng gia tốc. Chúng không thể đổi vận tốc tức thời.
  - Mô hình bậc 1 ($\dot r_i=u_i$) giả định ta "ra lệnh vận tốc" được ngay, tức bỏ qua quán tính.
  - Tích phân kép là mô hình **đơn giản nhất mà vẫn có quán tính**. Nó tuyến tính và giống hệt cơ học Newton, nên có thể phân tích bằng **năng lượng**.
- **Ý nghĩa:**
  - Trạng thái của mỗi agent là cặp $(r_i,v_i)\in\mathbb R^4$, nên toàn hệ có $4N$ chiều.
  - Có thể đọc mọi thành phần của $u_i$ như một **lực**: lực thế là lực bảo toàn, giống lò xo; đồng thuận vận tốc là lực cản, giống giảm chấn.
  - Vì thế toàn hệ là một **hệ cơ học "lò xo – giảm chấn"**, và hàm Lyapunov tự nhiên của nó là **năng lượng cơ học** (B3-1).
  - Có quán tính nên **bắt buộc phải có cơ chế tiêu tán** thì dao động mới tắt dần. Đó là vai trò của hệ số $k$.
  - Luật điều khiển không có giảm chấn tuyệt đối ($-c\,v_i$), nên đàn **không dừng lại** mà bay đều với một vận tốc chung. Đó chính là flocking.

## A3. Lý thuyết đồ thị đại số

- **Đồ thị** $G=(V,E)$: mỗi đỉnh là một agent, mỗi cạnh $(i,j)$ nghĩa là $i$ và $j$ "nhìn thấy nhau" (tương tác hai chiều, đồ thị vô hướng).
- **Ma trận kề** $A_G=(\alpha_i^j)$: $\alpha_i^j = 1$ nếu có cạnh, ngược lại bằng 0.
- **Ma trận trọng số** $B_G=(d^*_{ij})$: khoảng cách mong muốn trên mỗi cạnh, bằng 0 nếu không có cạnh.
- **Ma trận Laplace** $L = \operatorname{diag}(\text{bậc}) - A_G$, phương trình (4.2). Các tính chất **cần nhớ**:
  - Tổng mỗi hàng bằng 0, nên $L\mathbf 1 = 0$.
  - $L$ đối xứng và nửa xác định dương: $x^\top L x = \tfrac12\sum_{i,j}\alpha_i^j (x_i-x_j)^2 \ge 0$.
  - Nếu đồ thị **liên thông** ("ma trận bất khả quy" trong bài báo) thì $\ker L = \operatorname{span}\{\mathbf 1\}$ có số chiều bằng 1. Đây chính là **Bổ đề 4.2**: nghiệm của $Lv=0$ chỉ có dạng $\rho(1,\dots,1)$.
  - Bổ đề 4.2(3) là **định lý ma trận–cây (Kirchhoff)**: với đồ thị vô hướng, **mọi** phần bù đại số $C_{ij}$ của $L$, không riêng các phần tử đường chéo $C_{kk}$, đều bằng số cây khung của đồ thị. Số này dương khi và chỉ khi đồ thị liên thông. Vì vậy trong (4.3) các hệ số $c_i$ đều bằng một hằng số $\rho$.
  - **Trị riêng thứ hai** $\lambda_2(L)>0$ (độ liên thông đại số, hay giá trị Fiedler) đo mức độ "liên kết chặt" của đồ thị. Hệ đồng thuận thuần $\dot v=-kLv$ hội tụ với tốc độ $e^{-k\lambda_2t}$.

> **Ý nghĩa:** hạng tử $-k\sum_j \alpha_i^j(v_i-v_j) = -k\big((L\otimes I_2)v\big)_i$ là **luật đồng thuận (consensus)**. Vận tốc nằm trong $\mathbb R^2$ nên phải dùng $L\otimes I_2$, tức áp $L$ riêng cho từng tọa độ $x$, $y$. Mỗi agent kéo vận tốc của mình về phía vận tốc của các hàng xóm.
>
> Với hệ đồng thuận **thuần** $\dot v=-kLv$, vì $\ker L$ chỉ chứa vector hằng nên mọi $v_i$ trở nên bằng nhau. Trong hệ kín (3.4) còn có lực thế và lực hướng, nên kết luận "mọi $v_i$ bằng nhau" phải được chứng minh qua **LaSalle** (A6), không suy ra ngay được.
>
> **Động lượng tổng không được bảo toàn:**
> - Tổng lực thế trên cả đàn bằng 0 (định luật III Newton). Tổng thành phần đồng thuận vận tốc cũng bằng 0, vì $\mathbf 1^\top L=0$.
> - Nhưng thành phần **hướng** (2) **không đối xứng**: nó chứa $\lVert v_i\rVert$ và $n(i)$ riêng của từng agent, nên tổng của nó trên cả đàn nói chung khác 0.
> - Vì vậy vận tốc chung cuối cùng **không phải** trung bình vận tốc ban đầu. Ví dụ khi $k=0$, tốc độ cuối đạt 3,55 (C3).

#### 📐 Giải thích công thức A3

**1. Ma trận kề $A_G=(\alpha_i^j)$**

- **Dùng ở đâu:** trong mọi tổng $\sum_j\alpha_i^j(\dots)$ của luật (3.2), ở cả ba thành phần. Trong code là `A`, được tạo bởi `build` trong [code/graphs.py](code/graphs.py).
- **Vì sao dùng:** cần mã hóa "ai nhìn thấy ai" thành số để viết luật điều khiển dưới dạng tổng.
- **Ý nghĩa:**
  - Thừa số $\alpha_i^j$ "bật/tắt" từng hàng xóm. Agent $i$ chỉ dùng thông tin của $j$ khi $\alpha_i^j=1$.
  - Nhờ đó luật điều khiển là **phân tán**: mỗi agent chỉ cần thông tin cục bộ.

**2. Ma trận khoảng cách mong muốn $B_G=(d^*_{ij})$**

- **Dùng ở đâu:** mỗi cạnh có một hàm thế $P$ với $d^*_{ij}$ riêng (A5). Trong code là `D`, được tính từ tọa độ của hình mục tiêu trong hàm `build`.
- **Vì sao dùng:**
  - Hình mục tiêu được **mã hóa bằng khoảng cách** chứ không bằng tọa độ.
  - Khoảng cách không đổi khi tịnh tiến hay quay cả đàn, và mỗi agent tự đo được.
  - Nhờ vậy không cần GPS hay leader.
- **Ý nghĩa:** $B_G$ là "bản vẽ kỹ thuật" của đội hình. Riêng $B_G$ thì **chưa đủ** xác định hình: còn cần đồ thị **cứng toàn cục** (A4).

**3. Ma trận Laplace $L=D-A_G$, phương trình (4.2)**

- **Dùng ở đâu:**
  - Viết gọn thành phần (3) của (3.2).
  - Trong chứng minh: Bổ đề 4.2, các hệ số $c_i$ ở (4.3), đánh giá $\dot V$ ở bước 3 của B2.
  - Trong code: `self.L` và `vel_term = k * L @ v` trong [code/model.py](code/model.py).
- **Vì sao dùng:**
  - Ta có $(Lx)_i=\sum_j\alpha_i^j(x_i-x_j)$, đúng dạng "**chênh lệch giữa tôi và hàng xóm**" mà mọi luật đồng thuận cần.
  - Nhờ vậy một bài toán trên đồ thị trở thành bài toán **đại số tuyến tính** (trị riêng, nhân, dạng toàn phương).
- **Ý nghĩa:** $L$ là "toán tử khuếch tán" trên đồ thị, phiên bản rời rạc của $-\nabla^2$. Áp $-L$ vào một đại lượng sẽ làm nó **san bằng** giữa các đỉnh, giống nhiệt truyền từ chỗ nóng sang chỗ lạnh.

**4. $L\mathbf 1=0$**

- **Dùng ở đâu:** để thấy trạng thái "cả đàn cùng vận tốc" là trạng thái cân bằng của thành phần (3).
- **Ý nghĩa:** khi mọi $v_i$ bằng nhau thì lực đồng thuận bằng 0. Thành phần này **không cản chuyển động chung** của cả đàn, chỉ cản **chuyển động tương đối**. Vì vậy đàn vẫn bay được.

**5. $x^\top Lx=\tfrac12\sum_{i,j}\alpha_i^j(x_i-x_j)^2\ge0$**

- **Dùng ở đâu:**
  - B2 bước 3: phần hướng $-\rho\,\theta^\top L\theta\le0$.
  - B3-1: $\dot E=-k\,v^\top(L\otimes I_2)v\le0$.
- **Vì sao dùng:** công thức này biến một dạng toàn phương thành **tổng các bình phương**, nhờ đó biết ngay **dấu** của $\dot V$. Chứng minh Lyapunov cần đúng điều này.
- **Ý nghĩa:**
  - $x^\top Lx$ đo **mức bất đồng** của cả đàn.
  - Nó bằng 0 khi và chỉ khi $x_i=x_j$ trên **mọi cạnh**.

**6. $\ker L=\operatorname{span}\{\mathbf 1\}$ khi đồ thị liên thông (Bổ đề 4.2)**

- **Dùng ở đâu:** bước LaSalle (A6, B2 bước 4). Từ "bằng nhau trên mọi cạnh" suy ra "**bằng nhau trên toàn đàn**".
- **Vì sao cần liên thông:** nếu đồ thị tách thành hai cụm, mỗi cụm có thể bay với một vận tốc riêng mà $Lv$ vẫn bằng 0.
- **Ý nghĩa:** đồng thuận toàn cục cần đúng một điều kiện, là **đồ thị liên thông**.

**7. Phần bù đại số $c_i$ và định lý ma trận–cây (Bổ đề 4.2(3), (4.3))**

- **Dùng ở đâu:** làm trọng số khi gộp các hàm Lyapunov cục bộ: $V=\sum_ic_iV_i$ (B2 bước 1).
- **Vì sao dùng:**
  - Đây là kỹ thuật "đồ thị–Lyapunov" của Li–Shuai, vốn thiết kế cho **đồ thị có hướng**, khi các agent ảnh hưởng nhau không đối xứng nên cần trọng số khác nhau.
  - Với đồ thị vô hướng, mọi $c_i$ bằng nhau và bằng $\rho$ (số cây khung). Khi đó $V$ chỉ là $\rho$ nhân tổng các $V_i$, nên kỹ thuật này thực ra **không cần thiết** ở bài này.
- **Ý nghĩa:** $\rho>0$ khi và chỉ khi đồ thị liên thông, tức tồn tại ít nhất một cây khung.

**8. Thành phần đồng thuận vận tốc $-k\sum_j\alpha_i^j(v_i-v_j)=-k\big((L\otimes I_2)v\big)_i$**

- **Dùng ở đâu:** thành phần (3) của luật (3.2). Vận tốc nằm trong $\mathbb R^2$ nên phải dùng $L\otimes I_2$, tức áp $L$ riêng cho từng tọa độ $x$ và $y$.
- **Vì sao dùng:**
  - Đây là luật đồng thuận **đơn giản nhất**: tuyến tính, phân tán, chỉ cần vận tốc của hàng xóm.
  - Nó làm **hai việc cùng lúc**: kéo các vận tốc về bằng nhau, và **tiêu tán năng lượng** của chuyển động tương đối.
- **Ý nghĩa:**
  - Mỗi cạnh giống như một **bộ giảm chấn nhớt** (dashpot) nối hai agent, với $k$ là hệ số cản.
  - $k$ quá nhỏ thì hệ dao động lâu và dễ kẹt. $k$ quá lớn thì hệ **quá cản**, các agent khó dịch chuyển tương đối nên hội tụ chậm (xem C3, C4).
  - Tốc độ đồng thuận thuần tỉ lệ với $k\lambda_2(L)$, trong đó $\lambda_2$ là trị riêng dương nhỏ nhất của $L$ (độ liên thông đại số).

## A4. Tính cứng của đồ thị (rigidity)

Đây là phần **mới và khó nhất** với người học điều khiển. Hãy hình dung mỗi cạnh là một **thanh cứng** nối hai khớp quay.

| Khái niệm                                          | Định nghĩa trong bài                                     | Hiểu nôm na                                                 |
| ---------------------------------------------------- | ------------------------------------------------------------ | ------------------------------------------------------------- |
| **Hiện thực hóa** (realization, ĐN 2.1)    | Gán vị trí $p_i\in\mathbb R^2$ cho mỗi đỉnh          | "Vẽ" đồ thị lên mặt phẳng                              |
| **Khung** (framework, ĐN 2.2)                 | Cặp $(G,p)$                                               | Đồ thị đã được vẽ                                    |
| **Tương đương** (ĐN 2.3)                 | Hai khung có độ dài **các cạnh** bằng nhau      | Cùng độ dài các thanh                                    |
| **Tương đẳng** (congruent)  | **Mọi cặp đỉnh** có khoảng cách bằng nhau      | Chỉ khác nhau một phép tịnh tiến, quay hoặc lật       |
| **Cứng** (rigid, ĐN 2.4)                     | Khung tương đương **ở gần** thì tương đẳng | Không thể **uốn liên tục**                         |
| **Cứng toàn cục** (globally rigid, ĐN 2.5) | **Mọi** khung tương đương đều tương đẳng   | Không uốn được, cũng không **lật/gập** được |

**Tại sao cần cứng toàn cục?** Luật điều khiển chỉ ép các **khoảng cách trên cạnh**. Nếu đồ thị:

- **không cứng**: hình còn "lắc" được, nên mỗi điều kiện đầu cho ra một hình khác (Hình 5.2, 5.3);
- **cứng nhưng không cứng toàn cục**: không lắc được nhưng có thể **lật một đỉnh qua một đường chéo** (Hình 5.5: đỉnh 5 lật vào trong);
- **cứng toàn cục**: độ dài các cạnh **xác định duy nhất** hình dạng, sai khác một phép tịnh tiến, quay hoặc phản xạ gương.

**Các công cụ kiểm tra (2D):**

1. **Định lý Laman (Bổ đề 2.1):** $G$ **cứng tổng quát** (generic, tức cứng với hầu hết mọi vị trí đỉnh) khi và chỉ khi $G$ chứa một **đồ thị con bao trùm** có đúng $2N-3$ cạnh, trong đó mọi tập $k\ge2$ đỉnh cảm sinh không quá $2k-3$ cạnh.
   *Đếm bậc tự do:* $N$ điểm trên mặt phẳng có $2N$ bậc tự do, trừ đi 3 chuyển động rigid (2 tịnh tiến + 1 quay) còn $2N-3$, nên cần ít nhất $2N-3$ ràng buộc. Phép đếm này chỉ cho **điều kiện cần**.
2. **Ma trận cứng** $R(p)\in\mathbb R^{|E|\times 2N}$, mỗi hàng ứng với một cạnh $(i,j)$: $[\dots,(p_i-p_j)^\top,\dots,-(p_i-p_j)^\top,\dots]$. Khung cứng vô cùng bé khi và chỉ khi $\operatorname{rank} R = 2N-3$.
   - Cứng vô cùng bé thì **cứng**. Chiều ngược lại chỉ đúng ở **vị trí tổng quát**; tại vị trí đặc biệt, hạng có thể bị tụt (B3-5: thập giác đều có hạng 16).
   - Hàm `is_rigid` trong [code/graphs.py](code/graphs.py) tính hạng tại **vị trí ngẫu nhiên**. Do đó nó kiểm tra tính cứng **tổng quát** của đồ thị, chứ không kiểm tra tại hình mục tiêu. Hạng tại đúng hình mục tiêu được tính riêng ở B3-5.
3. **k-liên thông (ĐN 2.6):** phải xóa ít nhất $k$ đỉnh thì đồ thị mới mất liên thông.
4. **Cứng dư thừa (ĐN 2.7):** bỏ **bất kỳ** một cạnh nào thì đồ thị vẫn cứng.
5. **Định lý Jackson–Jordán (Bổ đề 2.2):** với $N\ge4$ trong 2D, đồ thị **cứng toàn cục tổng quát** khi và chỉ khi nó **3-liên thông** và **cứng dư thừa**. Hendrickson (1992) chứng minh chiều cần; Connelly (2005) và Jackson–Jordán (2005) chứng minh chiều đủ.
6. **Kiểm tra cho một hình cụ thể (tiêu chuẩn ứng suất của Connelly):** định lý Jackson–Jordán chỉ nói về vị trí tổng quát. Để chắc chắn tại **đúng** hình mục tiêu, có thể dùng điều kiện đủ sau:
   - khung cứng vô cùng bé;
   - có một **ma trận ứng suất** (stress matrix) nửa xác định dương với hạng $N-3$.

   Khi đó khung **cứng phổ quát**, nên cũng cứng toàn cục. Tính cho **ngũ giác đều** với đồ thị (d) và (e):
   - có đúng 1 ứng suất tự cân bằng;
   - ma trận ứng suất có trị riêng $\{1{,}63;\ 0{,}73;\ 0;\ 0;\ 0\}$ (sau khi đổi dấu), tức nửa xác định dương với hạng $2=N-3$.

   Vậy hình mục tiêu của mục 5.1 cứng toàn cục **ngay tại chính nó**, không chỉ "tổng quát". Thập giác đều không cứng vô cùng bé (hạng 16), nên tiêu chuẩn này không áp dụng được cho nó.

#### 📐 Giải thích công thức A4

**1. Số cạnh tối thiểu $2N-3$**

- **Dùng ở đâu:** cột "cần $2N-3$" trong bảng dưới; Định lý Laman (Bổ đề 2.1).
- **Vì sao đúng là $2N-3$:**
  - $N$ điểm trên mặt phẳng có $2N$ tọa độ.
  - Có 3 chuyển động không làm đổi bất kỳ khoảng cách nào: 2 tịnh tiến và 1 quay.
  - Vậy còn $2N-3$ "kiểu biến dạng" cần khóa, và mỗi cạnh khóa được **nhiều nhất 1** kiểu.
- **Ý nghĩa:**
  - Đồ thị có ít hơn $2N-3$ cạnh thì **chắc chắn mềm**. Ví dụ đồ thị (b) có $5<7$ cạnh.
  - Đủ số cạnh thì **chưa chắc** cứng, vì các cạnh có thể dồn vào một chỗ. Điều này dẫn tới điều kiện "$2k-3$" của Laman.
  - Muốn **cứng toàn cục** cần ít nhất $2N-2$ cạnh, tức thêm 1 cạnh dư thừa. Đồ thị (d) và (e) có $8=2\cdot5-2$ cạnh, thập giác có $18=2\cdot10-2$ cạnh, đều là mức tối thiểu.

**2. Ma trận cứng $R(p)$**

- **Công thức này từ đâu ra:**
  - Giữ độ dài cạnh $(i,j)$ không đổi nghĩa là $\lVert p_i-p_j\rVert^2=\text{hằng số}$.
  - Đạo hàm theo thời gian: $(p_i-p_j)^\top(\dot p_i-\dot p_j)=0$.
  - Viết chung cho mọi cạnh được $R(p)\,\dot p=0$. Mỗi hàng của $R$ chính là một phương trình như vậy.
- **Dùng ở đâu:**
  - Hàm `rigidity_matrix` và `is_rigid` trong [code/graphs.py](code/graphs.py).
  - Nhận xét B3-5 (thập giác đều có hạng 16).
  - Phân loại cân bằng ở A6.
- **Vì sao dùng:** nó biến câu hỏi hình học "khung có uốn được không?" thành câu hỏi đại số "**hạng của ma trận bằng bao nhiêu?**", và máy tính trả lời câu hỏi này ngay lập tức.
- **Ý nghĩa:**
  - $\ker R$ là tập các vận tốc **không làm đổi độ dài cạnh nào**. Tập này luôn chứa 3 chuyển động rigid, nên $\operatorname{rank}R\le2N-3$.
  - Hạng **bằng** $2N-3$ nghĩa là chỉ còn các chuyển động rigid: khung **cứng vô cùng bé**.
  - **Liên hệ trực tiếp với luật điều khiển:** $R$ là **Jacobian của các khoảng cách** theo vị trí. Vì vậy tổng lực thế viết được là $\nabla\Phi=R^\top g$, với $g_{ij}=P'(d_{ij})/d_{ij}$ (xem A6). Ma trận cứng vừa dùng để kiểm tra đồ thị, vừa mô tả lực thế.

**3. Định lý Laman: $2N-3$ cạnh, và mọi đồ thị con $k$ đỉnh có không quá $2k-3$ cạnh**

- **Dùng ở đâu:** Bổ đề 2.1; hàm `laman_check`.
- **Vì sao dùng:** điều kiện này **thuần tổ hợp**, chỉ cần đếm cạnh mà không cần tọa độ.
- **Ý nghĩa:**
  - Nếu một nhóm $k$ đỉnh có hơn $2k-3$ cạnh thì nhóm đó thừa cạnh, nên phải có nơi khác thiếu cạnh và nơi đó sẽ mềm.
  - Định lý nói về tính cứng **tổng quát** (generic), tức đúng với hầu hết mọi vị trí đỉnh.

**4. 3-liên thông + cứng dư thừa, khi và chỉ khi cứng toàn cục (Jackson–Jordán, Bổ đề 2.2)**

- **Dùng ở đâu:** Bổ đề 2.2; hàm `is_globally_rigid`; hai cột cuối của bảng dưới.
- **Vì sao dùng:** định nghĩa cứng toàn cục đòi so sánh với **mọi** khung tương đương, nên không thể kiểm tra trực tiếp. Định lý thay nó bằng hai điều kiện máy tính kiểm tra được.
- **Ý nghĩa của từng điều kiện:**
  - **3-liên thông:** nếu bỏ 2 đỉnh mà đồ thị bị tách, ta lật được một phía **qua đường thẳng nối 2 đỉnh đó** mà mọi cạnh giữ nguyên độ dài. Đó là Hình 5.5: trong đồ thị (c), đỉnh 5 chỉ nối với 1 và 4 nên lật được qua đường 1–4.
  - **Cứng dư thừa:** nếu bỏ một cạnh mà khung mềm ra, ta uốn khung cho tới khi cạnh vừa bỏ trở lại đúng độ dài, nhưng ở một hình khác. Đây là lập luận của Hendrickson.

**Áp dụng cho Hình 5.1** (kết quả do code tính, khớp với phân loại của bài báo):

| Đồ thị                           | Số cạnh (cần $2N-3=7$) | Cứng | Độ liên thông đỉnh κ | Cứng dư thừa | **Cứng toàn cục** |
| ----------------------------------- | --------------------------- | ----- | ------------ | --------------- | -------------------------- |
| (b) vòng 5 cạnh                   | 5                           | ✗    | 2            | ✗              | ✗                         |
| (c) + 2 đường chéo từ đỉnh 1 | 7                           | ✓    | 2            | ✗              | ✗                         |
| (d) + đường chéo 2–5           | 8                           | ✓    | 3            | ✓              | **✓**               |
| (e)                                 | 8                           | ✓    | 3            | ✓              | **✓**               |
| Thập giác Hình 5.8               | 18 (cần 17)                | ✓    | 3            | ✓              | **✓**               |

![Đồ thị Bảng 5.1](figures/fig5_1_graphs.png)

## A5. Hàm thế nhân tạo (artificial potential)

Với mỗi cạnh, bài báo dùng (mục 3, với $s = d/d^*$):

$$
P(d) = \frac{1}{(d/d^*)^2} + \ln\!\Big(\frac{d}{d^*}\Big)^2,\qquad P'(d) = \frac{2}{d}-\frac{2d^{*2}}{d^3}.
$$

- $P'(d^*) = 0$ và $P$ đạt **cực tiểu duy nhất** $P_{\min}=1$ tại $d=d^*$.
- Khi $d\to0$ thì $P\to\infty$: **lực đẩy vô hạn**, hai agent có cạnh nối **không bao giờ va chạm**.
- Khi $d\to\infty$ thì $P\to\infty$ (tăng như $\ln d$): **lực hút**, nhưng lực hút này yếu dần theo $2/d$.
- $P$ **không đối xứng** quanh $d^*$. Phía $d\to0$ nó tăng như $1/d^2$, phía $d\to\infty$ chỉ tăng như $\ln d$. Nghĩa là "đẩy" mạnh hơn nhiều so với "hút".
- Tính "không va chạm" chỉ đúng cho **cặp có cạnh nối**. Lý do: $V(t)\le V(0)<\infty$ nên $P$ trên mỗi cạnh bị chặn, do đó khoảng cách trên cạnh không thể tiến về 0. Hai agent **không có cạnh nối** vẫn có thể va chạm.
- **Cầu nối sang A6:** mỗi cạnh có **đúng một** cực tiểu. Nhưng **thế năng tổng** $\Phi=\sum_{\text{cạnh}}P(d_{ij})$ của cả đàn có **nhiều điểm tới hạn**, vì các cạnh "giằng co" nhau. Đây chính là nguồn gốc của các **cân bằng sai** (4.20).
- Lực tác dụng lên $i$ là $-\nabla_{r_i}P = -P'(d)\,\frac{r_i-r_j}{d}$, hướng dọc theo đoạn nối hai agent.

> ⚠️ Khi đọc bài trên PDF dễ hiểu nhầm số mũ 2. Nếu đọc thành $1/s + \ln s^2$ thì cực tiểu nằm ở $d=d^*/2$; nếu đọc thành $(\ln s)^2$ thì cực tiểu ở $d\approx1{,}53\,d^*$. Chỉ cách viết $1/s^2+\ln s^2$ mới cho cực tiểu đúng tại $d^*$ như Hình 3.2.

![Hàm thế](figures/fig3_2_potential.png)

#### 📐 Giải thích công thức A5

**1. Hàm thế $P(d)=\dfrac{1}{(d/d^*)^2}+\ln\Big(\dfrac{d}{d^*}\Big)^2$**

- **Dùng ở đâu:**
  - Tạo thành phần (1) của luật (3.2) qua $P_i=\sum_j\alpha_i^jP(\lVert r_i-r_j\rVert)$. Mỗi cạnh lấy $d^*_{ij}$ của mình từ $B_G$.
  - Là phần "thế năng" trong hàm Lyapunov $V$ (B2) và trong năng lượng $E$ (B3-1).
  - Trong code: hàm `potential` trong [code/model.py](code/model.py).
- **Vì sao chọn đúng dạng này:** hàm thế phải có đủ **4 tính chất**, mỗi tính chất phục vụ một mục đích:

  | Tính chất | Do hạng tử nào | Phục vụ điều gì |
  |---|---|---|
  | Cực tiểu **duy nhất** tại $d=d^*$ | Hai hạng tử cân bằng nhau đúng tại $s=1$ | Khoảng cách mong muốn là điểm cân bằng ổn định của từng cạnh |
  | $P\to\infty$ khi $d\to0$ | $1/s^2$ | **Tránh va chạm** giữa hai agent có cạnh nối |
  | $P\to\infty$ khi $d\to\infty$ | $\ln s^2$ | Tạo **lực hút**, giữ đàn không tan rã; các tập mức của $V$ bị chặn, điều LaSalle cần |
  | Trơn với mọi $d>0$ | Cả hai | Tính được đạo hàm, gradient, $\dot V$ |

- **So sánh với thế lò xo $(d-d^*)^2$:**
  - Thế lò xo đơn giản hơn nhưng **không chống va chạm**, vì tại $d=0$ thế năng hữu hạn.
  - Lực hút của nó tăng tuyến tính theo khoảng cách, nên đòi gia tốc rất lớn khi agent ở xa.
  - Hàm logarit cho lực hút giảm dần như $2/d$, "mềm" hơn với cơ cấu chấp hành.
- **Vì sao dùng biến $s=d/d^*$:**
  - $s$ không có thứ nguyên, nên **mọi cạnh dùng chung một dạng hàm** dù $d^*$ khác nhau (cạnh ngũ giác 5, đường chéo 8,09).
  - Với mọi cạnh, $P(d^*)=1$.
- **Ý nghĩa:**
  - $P$ là "thế năng đàn hồi" của một **thanh ảo** nối hai agent.
  - $P-1\ge0$ là năng lượng biến dạng: bằng 0 khi thanh đúng chiều dài.

**2. Đạo hàm $P'(d)=\dfrac2d-\dfrac{2d^{*2}}{d^3}$**

- **Dùng ở đâu:** tính lực (hàm `dpotential`); điều kiện cân bằng (4.17), vì $P'(d)=0$ khi và chỉ khi $d=d^*$.
- **Ý nghĩa của dấu và độ lớn:**
  - Khi $d<d^*$ thì $P'<0$: lực **đẩy**. Khi $d>d^*$ thì $P'>0$: lực **hút**.
  - Gần 0, $|P'|\approx2d^{*2}/d^3$ tăng rất nhanh, nên hệ phương trình **cứng (stiff)** và phải dùng bộ giải có bước thích nghi (DOP853 với sai số nhỏ).
  - Ở xa, $P'\approx2/d$ giảm dần, nên agent ở rất xa được kéo về **chậm**.

**3. Lực thế $-\nabla_{r_i}P=-P'(d)\,\dfrac{r_i-r_j}{d}$**

- **Dùng ở đâu:** thành phần (1) của (3.2). Trong code là biến `grad`, khoảng dòng 69–70 của [code/model.py](code/model.py).
- **Vì sao viết dưới dạng gradient của một thế năng:**
  - Lực gradient là **lực bảo toàn**: công của nó đúng bằng $-\frac{d}{dt}P$.
  - Vì vậy khi tính $\dot V$ hay $\dot E$, phần thế năng **triệt tiêu chính xác** với công của lực thế (B2 bước 2). Không có điều này, chứng minh Lyapunov không thực hiện được.
- **Ý nghĩa:**
  - $\frac{r_i-r_j}{d}$ là vector đơn vị, nên lực hướng **dọc theo đoạn nối** hai agent với độ lớn $|P'(d)|$.
  - Agent $j$ chịu lực **ngược dấu**, đúng định luật III Newton. Do đó **tổng lực thế trên cả đàn bằng 0**, và kết quả này được dùng ở A6.
- **Lập luận không va chạm:**
  - $V(t)\le V(0)<\infty$, nên $P$ trên mỗi cạnh luôn bị chặn.
  - Do đó khoảng cách trên mỗi cạnh luôn lớn hơn một số dương.
  - Lập luận này chỉ đúng cho các **cặp có cạnh nối**.

## A6. Phương pháp Lyapunov thứ hai và nguyên lý bất biến LaSalle

- **Lyapunov:** giả sử tìm được hàm $V$, giống "năng lượng", sao cho $\dot V\le 0$ dọc theo nghiệm. Để kết luận hệ **ổn định** và nghiệm **bị chặn**, còn cần:
  - $V$ **xác định dương** đối với tập cân bằng đang xét;
  - các **tập mức** $\{V\le c\}$ bị chặn.

  Vị trí tuyệt đối $r_i$ tiến ra vô cùng vì cả đàn bay đi. Vì vậy phải xét hệ trong **tọa độ tương đối** $(r_i-r_j,\ v)$. Điều này hợp lệ vì hệ không đổi khi tịnh tiến cả đàn. Trong tọa độ tương đối, các tập mức bị chặn vì đồ thị liên thông và $P\to\infty$ ở cả hai đầu.
- **LaSalle:** nếu chỉ có $\dot V \le 0$ (không âm chặt) thì nghiệm vẫn hội tụ về **tập bất biến lớn nhất** nằm trong $\{\dot V = 0\}$. Giả thiết cần có: hệ dừng (autonomous), tồn tại tập compact bất biến dương, và $V$ thuộc lớp $C^1$.
  - Bài báo dùng đúng lập luận này: $\dot V = 0$ khi và chỉ khi $v_i=v_j$ và $\theta_i=\theta_j$, từ đó suy ra tập bất biến $\Omega_0$ (4.13).
  - **Lưu ý:** $V$ của bài báo chứa $\theta_i^2$. Đại lượng này nhảy $2\pi$ và không xác định khi $v_i=0$, nên về mặt kỹ thuật **vi phạm giả thiết $C^1$**. Năng lượng cơ học $E$ (B3-1) không gặp vấn đề này. Với $E$, tập $\{\dot E=0\}$ là $\{v_i=v_j$ trên mọi cạnh$\}$; đồ thị liên thông nên mọi $v_i$ bằng nhau, và các góc hướng tự động bằng nhau.
- Trong $\Omega_0$, vận tốc các agent bằng nhau **tại mọi thời điểm**, nên **gia tốc bằng nhau**: $u_i=u_j$. Điều này **chưa** có nghĩa là gia tốc bằng 0. Muốn kết luận gia tốc bằng 0, ta lập luận như sau:
  - Trong $\Omega_0$, thành phần (2) và (3) bằng 0, nên $u_i=-\nabla_{r_i}P_i$ và giá trị này giống nhau với mọi $i$; gọi chung là $a$.
  - Lấy tổng theo $i$: tổng lực thế bằng 0 theo định luật III Newton, nên $Na=0$, tức $a=0$.
  - Suy ra $\nabla_{r_i}P_i=0$ với mọi $i$ (4.15). Tức là **hợp lực thế trên từng agent bằng 0**.

  Phương trình này có hai loại nghiệm:

  - **(4.17):** từng lực trên từng cạnh đều bằng 0, nên $d_{ij}=d^*_{ij}$: **đạt đội hình** (tập hút $U^0$);
  - **(4.20):** các lực khác 0 nhưng **triệt tiêu nhau**: **cân bằng sai** (tập hút $U^*$).

  Định lý 4.1 chỉ khẳng định hội tụ đúng khi điều kiện ban đầu thuộc $U^0$.

  **Hai điểm cần nói rõ khi trình bày:**
  - Loại (4.17) **chưa chắc** là đúng hình. Nếu đồ thị không cứng toàn cục, mọi cạnh có thể đúng độ dài mà hình vẫn bị gập, như Hình 5.5. Cứng toàn cục là điều kiện để (4.17) đồng nghĩa với "đúng hình".
  - $U^0$ được định nghĩa là "tập các điều kiện đầu hội tụ đúng". Vì vậy câu "nếu điều kiện đầu thuộc $U^0$ thì hội tụ đúng" **gần như lặp lại định nghĩa**. Định lý không cho biết $U^0$ lớn cỡ nào; phần này được đo bằng Monte Carlo ở C4.
  - Điều này phù hợp với tài liệu: trong điều khiển đội hình dựa trên khoảng cách, với đồ thị tổng quát, kết quả chặt chẽ thường chỉ là **ổn định tiệm cận cục bộ** (Krick–Broucke–Francis 2009).

#### 📐 Giải thích công thức A6

**1. Hàm năng lượng $V$ (hoặc $E$) và điều kiện $\dot V\le0$**

- **Dùng ở đâu:** B2 bước 1–3 (Định lý 4.1); B3-1. Trong code là hàm `energy` trong [code/model.py](code/model.py), được kiểm chứng ở Mở rộng 1.
- **Vì sao dùng phương pháp Lyapunov:**
  - Hệ phi tuyến $4N$ chiều, **không giải tường minh được**.
  - Phương pháp Lyapunov cho phép kết luận về hành vi của nghiệm **mà không cần giải**. Ta chỉ cần một đại lượng không bao giờ tăng.
- **Cách tính $\dot E$**, để thấy rõ ý nghĩa của từng thành phần, với $E=\Phi+\tfrac12\sum_i\lVert v_i\rVert^2$ và $\Phi=\sum_{\text{cạnh}}P(d_{ij})$:

  $$
  \dot E=\sum_i\underbrace{\nabla_{r_i}\Phi\cdot v_i}_{\text{thế năng thay đổi}}+\sum_i v_i\cdot u_i
  =\sum_i v_i\cdot\big(\underbrace{\nabla_{r_i}\Phi-\nabla_{r_i}\Phi}_{=0}-\underbrace{(\text{hướng})_i}_{\perp v_i}-k(Lv)_i\big)
  =-k\,v^\top(L\otimes I_2)v\le0 .
  $$

  Ba thành phần của luật điều khiển, đọc theo năng lượng:
  - **Lực thế** chuyển năng lượng giữa thế năng và động năng, không làm mất mát.
  - **Thành phần hướng** vuông góc với $v_i$, nên **không sinh công**.
  - **Chỉ có thành phần đồng thuận vận tốc làm mất năng lượng.** Vì vậy khi $k=0$ thì $E$ được bảo toàn (B3-2).
- **Lưu ý khi trình bày:**
  - Vị trí tuyệt đối tiến ra vô cùng vì cả đàn bay đi, nên phải xét hệ trong **tọa độ tương đối** $(r_i-r_j,\,v)$.
  - Trong tọa độ này, $E$ có các tập mức **bị chặn**, vì đồ thị liên thông và $P\to\infty$ ở cả hai đầu.

**2. Tập bất biến $\Omega_0=\{\theta_i=\theta_j,\ v_i=v_j\}$, công thức (4.13), theo nguyên lý LaSalle**

- **Dùng ở đâu:** B2 bước 4.
- **Vì sao cần LaSalle mà không dừng ở Lyapunov:**
  - $\dot V$ chỉ $\le0$, không âm chặt. $\dot V=0$ ngay khi mọi vận tốc bằng nhau, **kể cả khi đàn chưa đúng hình**.
  - Riêng Lyapunov chỉ cho kết luận "ổn định, bị chặn", chưa cho "hội tụ".
  - LaSalle nói thêm: nghiệm hội tụ về **tập bất biến lớn nhất** nằm trong $\{\dot V=0\}$.
- **Ý nghĩa:**
  - Hệ "trôi" dần về nơi **không còn gì để tiêu tán**, tức mọi agent cùng vận tốc.
  - Từ $\dot E=0$ suy ra $v_i=v_j$ trên mọi cạnh. Theo Bổ đề 4.2 ($\ker L=\operatorname{span}\{\mathbf 1\}$), điều này kéo theo $v_i$ bằng nhau trên **toàn đàn**.
- **Giả thiết của LaSalle:** hệ dừng (autonomous), tồn tại tập compact bất biến dương, và $V$ thuộc lớp $C^1$. Hàm $V$ của bài báo chứa $\theta_i^2$, đại lượng nhảy $2\pi$ nên **vi phạm điều kiện $C^1$**; hàm $E$ không gặp vấn đề này.

**3. Hợp lực thế bằng 0: $\nabla_{r_i}P_i=0$, công thức (4.15)**

- **Lập luận đầy đủ:**
  1. Trong $\Omega_0$, các vận tốc bằng nhau **tại mọi thời điểm**. Điều này chỉ cho $u_i=u_j$, tức gia tốc **bằng nhau**, chưa phải bằng 0.
  2. Trong $\Omega_0$, thành phần (2) và (3) bằng 0, nên $u_i=-\nabla_{r_i}\Phi$ và giá trị này giống nhau với mọi $i$; gọi chung là $a$.
  3. Lấy tổng theo $i$: $\sum_i\nabla_{r_i}\Phi=0$ theo định luật III Newton (A5). Suy ra $Na=0$, tức $a=0$.
  4. Vậy **từng** $\nabla_{r_i}\Phi=0$, và vận tốc chung là hằng số.
- **Ý nghĩa:** đàn bay đều với hình dạng không đổi, khi và chỉ khi **hợp lực thế trên từng agent bằng 0**.

**4. Hai loại nghiệm (4.17) và (4.20), viết lại bằng ma trận cứng**

- **Công thức:** viết gradient dưới dạng $\nabla\Phi=R(r)^\top g$, với $g_{ij}=P'(d_{ij})/d_{ij}$ (A4). Điều kiện cân bằng là $R^\top g=0$, và có đúng hai khả năng:

  | Loại | Điều kiện | Nghĩa vật lý | Cột tương ứng trong Monte Carlo (C4) |
  |---|---|---|---|
  | **(4.17)** | $g=0$, tức mọi $d_{ij}=d^*_{ij}$ | Không thanh nào bị kéo hay nén | **Đạt** nếu đồ thị cứng toàn cục; **"đúng cạnh, sai hình"** nếu không (ví dụ hình gập 5.5) |
  | **(4.20)** | $g\ne0$ nhưng $g\in\ker R^\top$ | Các thanh bị kéo/nén nhưng lực **tự cân bằng** (ứng suất tự cân bằng, self-stress) | **"Kẹt cân bằng sai"** |

- **Vì sao cách viết này hữu ích:**
  - Nó giải thích **vì sao cứng toàn cục không loại bỏ được (4.20)**. Cứng toàn cục chỉ đảm bảo rằng $g=0$ thì đúng hình. Nó không ngăn được những cấu hình mà $R^\top$ có nhân khác 0 và lực "kẹt" trong đó.
  - Đồ thị có nhiều cạnh hơn thì $R^\top$ dễ có nhân khác 0 hơn, nên nhiều cân bằng sai hơn. Điều này khớp với kết quả Monte Carlo: (b) và (c) không bị kẹt, còn (d) và (e) kẹt khoảng 37 %.
- **Liên hệ với tài liệu:**
  - Trong điều khiển đội hình dựa trên khoảng cách, với đồ thị tổng quát, kết quả chặt chẽ thường chỉ là **ổn định tiệm cận cục bộ** (Krick–Broucke–Francis 2009).
  - Muốn hội tụ **mũ** tại hình mục tiêu thì $R$ phải có hạng đầy đủ ($2N-3$) tại đó. Thập giác đều chỉ có hạng 16, nên hội tụ chậm (B3-5).

## A7. Bảng tra nhanh: công thức nào dùng ở đâu

| Công thức | Trong bài báo | Dùng ở phần | Trong code |
|---|---|---|---|
| $\dot r_i=v_i,\ \dot v_i=u_i$ | (3.4) | B1, mọi mô phỏng | `FormationSystem.rhs` |
| $A_G$, $B_G$ | mục 3–4 | B1 | `build`, biến `A`, `D` |
| $L=D-A_G$ | (4.2) | B1 (thành phần 3), B2, B3-1 | `self.L` |
| $x^\top Lx\ge0$ | Bổ đề 4.2 | B2 bước 3, B3-1 | `energy` (kiểm chứng số) |
| $\ker L=\operatorname{span}\{\mathbf 1\}$ | Bổ đề 4.2 | B2 bước 4 (LaSalle) | không cần tính trực tiếp |
| $c_i=\rho$ (Kirchhoff) | (4.3) | B2 bước 1 | không cần tính trực tiếp |
| $2N-3$, Laman | Bổ đề 2.1 | Bảng A4 | `laman_check`, `is_rigid` |
| Ma trận cứng $R$ | không có trong bài | Bảng A4, B3-5, A6 | `rigidity_matrix` |
| Jackson–Jordán | Bổ đề 2.2 | Bảng A4, C2, C4 | `is_globally_rigid`, `describe` |
| $P(d)$, $P'(d)$ | mục 3, Hình 3.2 | B1 (thành phần 1), B2, B3-1 | `potential`, `dpotential` |
| $-\nabla_{r_i}P_i$ | (3.2) | B1, B2 bước 2 | biến `grad` trong `_control` |
| $\dot E=-k\,v^\top(L\otimes I_2)v$ | không có trong bài (đề xuất thêm) | B3-1, B3-2, C4 Mở rộng 1 | `energy` |
| $\Omega_0$, (4.15), (4.17), (4.20) | (4.13)–(4.20) | B2 bước 4–5, B3-4, C4 Monte Carlo | `shape_error`, `shape_error_any` |

---

# PHẦN B – MÔ HÌNH VÀ CHỨNG MINH

## B1. Luật điều khiển (3.2) và mô hình (3.4)

$$
u_i = \underbrace{-\nabla_{r_i}P_i}_{\text{(1) lực thế}}
\;-\;\underbrace{\sum_{j\ne i}\alpha_i^j\frac{(\theta_i-\theta_j)\,\|v_i\|}{\|r_i-r_j\|}\,n(i)}_{\text{(2) đồng thuận hướng}}
\;-\;\underbrace{k\sum_{j\ne i}\alpha_i^j (v_i-v_j)}_{\text{(3) đồng thuận vận tốc}}
$$

| Thành phần                                                                 | Vai trò                                                                                                                                                                                                                         | Ghi chú cài đặt                                                                                                                                       |
| ---------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| (1) $-\nabla P_i$, với $P_i = \sum_j \alpha_i^jP(\lVert r_i-r_j\rVert)$ | Kéo/đẩy để khoảng cách về $d^*_{ij}$, tạo **hình dạng**                                                                                                                                                       | Chỉ tính trên các cạnh có $\alpha_i^j=1$                                                                                                          |
| (2) Đồng thuận hướng                                                    | Xoay vector vận tốc về hướng của hàng xóm. $n(i)$ là vector đơn vị **vuông góc** với $v_i$, nên thành phần này chỉ đổi **hướng**, không đổi **độ lớn** $\lVert v_i \rVert$ | $\theta_i=\operatorname{atan2}(\dot y_i,\dot x_i)$; hiệu $\theta_i-\theta_j$ phải quy về $(-\pi,\pi]$, nếu không sẽ có bước nhảy $2\pi$ |
| (3) Đồng thuận vận tốc, hệ số $k\ge0$                               | Kéo vận tốc về bằng nhau, đồng thời **tiêu tán năng lượng** (như giảm chấn)                                                                                                                                | $=k\,(Lv)_i$                                                                                                                                            |

Mã nguồn tương ứng: `FormationSystem._control` trong [code/model.py](code/model.py).

## B2. Các bước chứng minh Định lý 4.1 (tóm tắt để trình bày)

1. Chọn hàm Lyapunov $V=\sum_i c_iV_i$ với $V_i = \tfrac12\big(\sum_j\alpha_i^jP_i^j + \lVert v_i\rVert^2 + \theta_i^2\big)$ và $c_i$ là phần bù đại số của $L$. Do Bổ đề 4.2 và $L$ đối xứng nên $c_i=\rho$.
2. Đạo hàm theo nghiệm. Hạng tử $\nabla P\cdot v$ triệt tiêu với $v\cdot(-\nabla P)$. Hạng tử hướng vuông góc với $v$ nên $v\cdot n=0$, chỉ còn lại (4.7).
3. Dùng Bổ đề 4.1 cho $\dot\theta$ thì phần hướng trở thành $-\rho\,\theta^\top L_G\theta\le0$. Phần vận tốc được đánh giá bằng bất đẳng thức $ab\le\frac{a^2+b^2}{2}$ và điều kiện chu trình (ĐN 4.1, kỹ thuật "đồ thị–Lyapunov" của Li–Shuai), cho ra $\dot V\le0$.
4. Áp dụng LaSalle: hệ hội tụ về $\Omega_0=\{\theta_i=\theta_j,\ v_i=v_j\}$. Trong $\Omega_0$ hợp lực bằng 0, nên có hai khả năng (4.17) và (4.20) như ở A6.
5. Nếu điều kiện ban đầu thuộc $U^0$ thì khoảng cách trên mọi cạnh bằng $d^*_{ij}$. Đồ thị cứng toàn cục nên hình dạng trùng hình mục tiêu.

## B3. Nhận xét phản biện (nên nêu trong báo cáo để thể hiện hiểu sâu)

1. **Có một hàm Lyapunov đơn giản và chặt chẽ hơn.** Đó là năng lượng cơ học
   $$
   E=\tfrac12\sum_i\sum_j\alpha_i^jP_i^j+\tfrac12\sum_i\lVert v_i\rVert^2,\qquad \dot E = -k\,v^\top(L\otimes I_2)\,v = -\tfrac{k}{2}\sum_{i,j}\alpha_i^j\lVert v_i-v_j\rVert^2\le 0 .
   $$

   (Thành phần hướng **không sinh công** vì $n(i)\perp v_i$.) Bài báo thêm $\theta_i^2$ vào $V$ là không cần thiết và gây vấn đề: $\theta$ có bước nhảy $2\pi$, và $\theta_i^2$ không bất biến khi xoay hệ trục. Mô phỏng xác nhận $E(t)$ giảm đơn điệu (Hình mở rộng 1).
2. **Khi $k=0$, năng lượng $E$ được bảo toàn** ($\dot E\equiv0$). Hệ **không có tiêu tán**, nên LaSalle không suy ra được hội tụ. Bài báo vẫn báo hội tụ ở $t\approx13000$ (Hình 5.9). Mô phỏng của tôi cho thấy điều đó **chỉ xảy ra với một số điều kiện ban đầu** (4/10 hướng vận tốc ngẫu nhiên đã thử). Khi hội tụ, toàn bộ "năng lượng thừa" chuyển thành động năng tịnh tiến chung, nên đàn bay rất nhanh: tọa độ cuối cỡ $10^5$, đúng như Hình 5.9 có trục $x\sim1{,}6\times10^5$.
3. **Bổ đề 4.1** dùng $\lVert r_i-r_j\rVert^2$ ở mẫu số, trong khi luật (3.2) dùng $\lVert r_i-r_j\rVert$. Ngoài ra lực thế (1) cũng có thành phần vuông góc với $v_i$, nên cũng làm thay đổi $\theta_i$; chứng minh đã bỏ qua phần này.
4. **Tập $U^0$ không được ước lượng.** Định lý chỉ đúng "nếu điều kiện ban đầu thuộc $U^0$", mà $U^0$ chỉ được định nghĩa ngầm là "tập các điều kiện đầu hội tụ đúng". Tác giả cũng thừa nhận điều này ở mục 6. Thí nghiệm Monte Carlo (C4) cho thấy với đồ thị cứng toàn cục vẫn có **khoảng 37 % điều kiện đầu ngẫu nhiên bị kẹt** ở cân bằng sai. Đây là hiện tượng đã biết của điều khiển đội hình dựa trên khoảng cách.
5. **Vị trí không tổng quát.** Cứng (toàn cục) là tính chất *tổng quát* (generic). Tại **đúng** thập giác đều, ma trận cứng chỉ có hạng **16 < 17**: thập giác đều mềm vô cùng bé do tính đối xứng. Hệ quả là hội tụ ở bước cuối **chậm** (dạng đa thức, không phải hàm mũ). Ngũ giác đều không gặp vấn đề này (hạng 7 = $2N-3$).

---

# PHẦN C – TÁI HIỆN MÔ PHỎNG

## C1. Thiết lập

| Mục                   | Giá trị                                                                                                                                                                                                                                                                                                |
| ---------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Ngôn ngữ, bộ giải  | Python 3, `scipy.integrate.solve_ivp`, **DOP853** (Runge–Kutta bậc 8), `rtol = 1e-8`, `atol = 1e-10`                                                                                                                                                                                       |
| Ngũ giác (mục 5.1)  | cạnh $d^*=5$, đường chéo $d^*=10\sin0{,}3\pi=8{,}09$, $k=1$                                                                                                                                                                                                                                   |
| Thập giác (mục 5.2) | bán kính 1: cạnh $0{,}618$, dây cung $1{,}618$, đường kính $2$, khớp với 3 mức khoảng cách trong Hình 5.10b; $k=0,1,5$                                                                                                                                                             |
| Vị trí ban đầu     | **đọc từ các hình** 5.2a–5.7a và 5.8b                                                                                                                                                                                                                                                       |
| Vận tốc ban đầu    | **bài báo không công bố**. Hướng được ước lượng từ mũi tên trong hình, độ lớn 0,7. Với Hình 5.6 và mục 5.2, hướng ước lượng dẫn tới cân bằng sai, nên tôi dùng hướng ngẫu nhiên có seed cố định cho kết quả giống bài báo (ghi rõ trong code). |
| Tiêu chí "đạt"     | sai số mọi cạnh $<0{,}02$ **và** sai số hình dạng (sau khi bỏ tịnh tiến, quay, phản xạ) $<0{,}02$, xét ở $t=3000$                                                                                                                                                              |

> Vì vận tốc ban đầu khác bài báo nên **quỹ đạo và tọa độ cuối khác về số**. Thứ cần tái hiện là **kết luận định tính** của mỗi hình.

## C2. Mục 5.1 – Ảnh hưởng của loại đồ thị (N = 5)

**Bảng tổng hợp:** kết luận xét ở $t=3000$; "sai số hình" là sai số sau khi bỏ tịnh tiến, quay và phản xạ.

| Hình | Đồ thị            | Bài báo                            | Tái hiện                                       | Sai số cạnh | Sai số hình | Khớp? |
| ----- | -------------------- | ------------------------------------ | ------------------------------------------------ | ------------- | ------------- | ------ |
| 5.2   | (b) không cứng     | đúng cạnh, không ra ngũ giác   | đúng cạnh, **sai hình**                | ≈ 0          | 3,47          | ✓     |
| 5.3   | (b) không cứng     | sai hình, **khác** hình 5.2 | đúng cạnh, **sai hình khác**          | ≈ 0          | 3,30          | ✓     |
| 5.4   | (c) cứng            | đạt đội hình                    | **đạt**                                  | ≈ 0          | ≈ 0          | ✓     |
| 5.5   | (c) cứng            | lật cục bộ                        | đúng cạnh, **đỉnh 5 lật vào trong** | ≈ 0          | 2,35          | ✓     |
| 5.6   | (d) cứng toàn cục | đạt đội hình                    | **đạt**                                  | ≈ 0          | ≈ 0          | ✓     |
| 5.7   | (e) cứng toàn cục | đạt đội hình                    | **đạt**                                  | ≈ 0          | ≈ 0          | ✓     |

**Nhận xét chính:**

- **Không cứng (5.2, 5.3):** mọi cạnh đều đúng 5 và mọi agent cùng vận tốc, nhưng hình cuối là một **ngũ giác méo**. Hai điều kiện đầu khác nhau cho hai hình khác nhau. Đây là bằng chứng trực quan nhất cho việc *ràng buộc trên cạnh không đủ để xác định hình*.
- **Cứng (5.4, 5.5):** đồ thị không còn "lắc" được, nhưng ở Hình 5.5 đỉnh 5 **lật qua đường thẳng 1–4** và nằm vào trong. Độ dài 5–1 và 5–4 vẫn đúng bằng 5, nên lực thế bằng 0 và hệ hài lòng với hình sai này.
- **Cứng toàn cục (5.6, 5.7):** ra đúng ngũ giác đều. Hình 5.6c có các **đoạn khoảng cách nằm ngang** (t ≈ 50–350): hệ đi ngang qua gần một cân bằng sai rồi mới thoát ra. Hình trong bài báo cũng có hiện tượng này.
- Ở Hình 5.4 và 5.7, tại đúng mốc thời gian của bài (400 và 300) hệ **chưa hội tụ hẳn** (sai số hình 0,09 và 0,22) nhưng đến $t=3000$ thì đạt. Lý do là vận tốc ban đầu của tôi khác bài báo.
- **Độ nhạy:** với Hình 5.6, chỉ cần **làm tròn góc vận tốc ban đầu tới 1°** là kết quả chuyển từ "đạt" sang "kẹt ở cân bằng sai". Đây là minh chứng cho tập $U^0$ có biên phức tạp.

![Hình 5.2](figures/fig5_2.png)
![Hình 5.3](figures/fig5_3.png)
![Hình 5.4](figures/fig5_4.png)
![Hình 5.5](figures/fig5_5.png)
![Hình 5.6](figures/fig5_6.png)
![Hình 5.7](figures/fig5_7.png)

## C3. Mục 5.2 – Ảnh hưởng của hệ số k (N = 10)

![Hình 5.8](figures/fig5_8_decagon.png)

|                                                              | k = 0 (Hình 5.9) | k = 1 (Hình 5.10) | k = 5 (Hình 5.11) |
| ------------------------------------------------------------ | ----------------- | ------------------ | ------------------ |
| Bài báo: thời điểm ổn định                           | ≈ 13 000         | ≈ 60              | ≈ 200             |
| **Tái hiện: thời điểm hội tụ** (sai số < 0,02) | **≈ 58**   | **≈ 63**    | **≈ 234**   |
| Tốc độ chung cuối cùng ‖v̄‖                          | **3,55**    | 1,31               | 0,67               |
| Kết luận                                                   | đạt             | đạt              | đạt              |

**Nhận xét:**

- **k = 1 và k = 5 khớp rất sát bài báo** (63 so với 60, 234 so với 200). Có cùng hiện tượng: **k = 5 chậm hơn k = 1**, tức đồng thuận vận tốc "mạnh hơn không phải tốt hơn".
- **k = 0:** với điều kiện đầu của tôi, hệ vẫn hội tụ, và nhanh (≈ 58) chứ không mất tới 13 000 như bài báo. Nhưng:
  - khi $k=0$ **năng lượng được bảo toàn** (đường $k=0$ nằm ngang ở hình năng lượng bên dưới), nên toàn bộ thế năng thừa chuyển thành **động năng tịnh tiến**. Tốc độ cuối 3,55 lớn gấp 2,7 lần trường hợp k = 1, nên đàn **bay rất xa** (tọa độ cuối cỡ $5\times10^4$). Điều này giải thích nhận xét của bài báo rằng khi k = 0 thì "khoảng cách di chuyển quá dài";
  - với 10 hướng vận tốc ngẫu nhiên đã thử, chỉ **4/10 hội tụ** khi k = 0. Thời gian hội tụ của bài báo (13 000) phụ thuộc vào điều kiện đầu mà bài báo không công bố.
- **Thập giác đều là vị trí đặc biệt:** ma trận cứng có hạng 16 thay vì 17. Vì vậy bước cuối hội tụ chậm; ví dụ k = 5 tại t = 400 vẫn còn sai số hình 0,016.

![Hình 5.9 (k=0)](figures/fig5_9_k0.png)
![Hình 5.10 (k=1)](figures/fig5_10_k1.png)
![Hình 5.11 (k=5)](figures/fig5_11_k5.png)

## C4. Thí nghiệm mở rộng (không có trong bài báo)

### Mở rộng 1 – Kiểm chứng hàm Lyapunov (năng lượng)

![Năng lượng](figures/ext_energy.png)

- **Trái:** năng lượng cơ học $E(t)$ **không bao giờ tăng** ($\dot E = -k\,v^\top(L\otimes I)v\le0$). Với k = 0 thì $E$ **hằng số tuyệt đối**. Đây là kiểm chứng số trực tiếp cho nhận xét B3-1 và B3-2.
- **Phải:** "năng lượng nội" (sau khi trừ thế năng cực tiểu và động năng tịnh tiến chung) giảm về 0 ở cả ba trường hợp, tức là đạt đội hình. Với k = 1 nó giảm nhanh nhất, cỡ $10^{-8}$ tại t ≈ 150.

### Mở rộng 2 – Quét hệ số k (bài báo chỉ thử 0, 1, 5)

![Quét k](figures/ext_k_sweep.png)

| k          | 0,1  | 0,2  | 0,3  | **0,5** | 0,7  | 1  | 1,5 | 2   | 3   | 5   | 10  |
| ---------- | ---- | ---- | ---- | ------------- | ---- | -- | --- | --- | --- | --- | --- |
| t hội tụ | kẹt | kẹt | kẹt | **41**  | kẹt | 64 | 82  | 104 | 148 | 234 | 448 |

- Khi **k ≥ 1**, thời gian hội tụ **tăng gần tuyến tính theo k**: hệ bị **quá cản**, vì giảm chấn mạnh làm các agent khó dịch chuyển tương đối với nhau.
- Khi **k nhỏ**, hệ có thể nhanh hơn (k = 0,5 nhanh nhất) nhưng **dễ kẹt ở cân bằng sai** (k = 0,1; 0,2; 0,3; 0,7). Mọi trường hợp kẹt đều có gradient $\approx10^{-8}$ và sai số cạnh ≈ 0,2.
- **Kết luận:** tồn tại sự đánh đổi giữa **tốc độ** và **độ tin cậy**. Đây chính là "bài toán tối ưu k" mà bài báo nêu ở mục 6 là hướng phát triển.

### Mở rộng 3 – Monte Carlo: đồ thị nào thực sự đảm bảo đội hình?

200 điều kiện đầu ngẫu nhiên (vị trí đều trong $[0,15]^2$, vận tốc chuẩn $\mathcal N(0,0{,}7^2)$), k = 1, t = 2000, cùng một bộ điều kiện đầu cho cả 4 đồ thị.

![Monte Carlo](figures/ext_monte_carlo.png)

| Đồ thị            | Đạt đội hình | Đúng cạnh, sai hình | Kẹt cân bằng sai |
| -------------------- | ----------------- | ----------------------- | ------------------- |
| (b) không cứng     | 0 %               | **100 %**         | 0 %                 |
| (c) cứng            | 8 %               | **92 %**          | 0 %                 |
| (d) cứng toàn cục | **62 %**    | **0 %**           | 38 %                |
| (e) cứng toàn cục | **64 %**    | **0 %**           | 36 %                |

**Đọc kết quả:**

1. Cứng toàn cục **loại bỏ hoàn toàn** trường hợp "đúng cạnh nhưng sai hình" (0 %). Đây là vai trò lý thuyết của nó, và kết quả số xác nhận điều đó.
2. Nhưng cứng toàn cục **không** loại bỏ cân bằng sai: **khoảng 37 %** điều kiện đầu ngẫu nhiên bị kẹt. Định lý 4.1 đúng nhưng **chỉ trong $U^0$**, và $U^0$ không phải là "gần như mọi điều kiện đầu".
3. Đồ thị (c) có 4 cách gập (đỉnh 2 và đỉnh 5 mỗi đỉnh lật hoặc không), nên chỉ khoảng 1/4 cơ hội ra đúng hình; kết quả đo được còn thấp hơn, 8 %.
4. Đồ thị có ít cạnh hơn (b, c) không bị kẹt: càng nhiều ràng buộc thì càng nhiều cân bằng sai có thể xuất hiện.

## C5. Kết luận tái hiện

- Đã cài đặt đầy đủ mô hình (3.4) và **tái hiện được kết luận định tính của toàn bộ 10 hình** trong mục 5.
- Kết quả định lượng của k = 1 và k = 5 gần với bài báo. Riêng k = 0 khác nhiều, vì phụ thuộc mạnh vào vận tốc ban đầu mà bài báo không công bố.
- Ba điểm bổ sung so với bài báo:
  1. $E(t)$ là hàm Lyapunov đơn giản hơn; khi k = 0 thì $E$ bảo toàn;
  2. tỷ lệ kẹt ở cân bằng sai khoảng 37 % với đồ thị cứng toàn cục;
  3. tồn tại k tối ưu, và k nhỏ dễ kẹt.

---

# KỊCH BẢN SLIDE VÀ THUYẾT TRÌNH (16 slide, khoảng 20 phút)

Mỗi slide gồm 3 phần: **Trên slide** (nội dung đặt lên slide), **Nói** (lời thuyết trình gợi ý) và thời lượng. Hình lấy trực tiếp từ thư mục `figures/`.

---

### Slide 1 – Tiêu đề (0,5 phút)

**Trên slide:** Tên bài báo; tác giả Y. Xiao, L. Zhou; tạp chí *Applied Mathematics and Computation* 444 (2023); tên người trình bày; tên môn học (Điều khiển nối mạng).
**Nói:** "Em xin trình bày bài báo về điều khiển đội hình cho hệ đa tác tử với cấu hình hình học mục tiêu. Ngoài việc trình bày lại nội dung, em đã lập trình tái hiện toàn bộ mô phỏng và làm thêm một số thí nghiệm mở rộng."

### Slide 2 – Động cơ (1 phút)

**Trên slide:** 3 gạch đầu dòng kèm hình minh họa (UAV hoặc đàn chim):

- Bầy đàn trong tự nhiên: cá, chim, kiến.
- Ứng dụng: bay đội hình tiết kiệm nhiên liệu, mạng UAV liên lạc cứu hộ, trình diễn UAV.
- Yêu cầu: **tự tổ chức**, không leader, chỉ dùng thông tin cục bộ.

**Nói:** "Một bầy robot làm được việc mà một robot không làm được, nhưng điều kiện là chúng phải giữ được đội hình. Trình diễn drone hiện nay dùng GPS để áp vị trí cho từng chiếc, tức là không tự tổ chức. Bài báo đặt câu hỏi: chỉ dùng thông tin tương đối với vài hàng xóm, không cần GPS hay leader, có tạo được **một hình bất kỳ cho trước** hay không?"

### Slide 3 – Phát biểu bài toán (1,5 phút)

**Trên slide:**

- Mô hình: $\dot r_i=v_i,\ \dot v_i=u_i$ (tích phân kép, Newton).
- Cho trước: hình mục tiêu (ví dụ ngũ giác đều).
- Mục tiêu: (i) $v_i \to v_j$, cùng vận tốc và hướng; (ii) $\lVert r_i-r_j\rVert \to d^*_{ij}$, đúng hình.
- Sơ đồ 4 bước ở mục A1.

**Nói:** "Mỗi agent là một chất điểm theo định luật Newton. Ta chỉ điều khiển gia tốc, nên agent có quán tính. Hướng tiếp cận của bài có 4 bước: từ hình mục tiêu thiết kế một đồ thị, đồ thị cho ra các khoảng cách mong muốn, khoảng cách này đưa vào hàm thế, và cuối cùng chứng minh ổn định bằng Lyapunov."

### Slide 4 – Đồ thị và đồng thuận (1,5 phút)

**Trên slide:** ma trận kề $A_G$, ma trận khoảng cách $B_G$, Laplace $L=D-A$; 3 tính chất $L\mathbf 1=0$, $L\succeq0$, $\ker L=\operatorname{span}\{\mathbf1\}$ khi đồ thị liên thông. Công thức đồng thuận $\dot v=-kLv$.
**Nói:** "Đồ thị mô tả ai nói chuyện với ai. Ma trận Laplace là công cụ trung tâm: vì nhân của $L$ chỉ chứa vector hằng, luật $-kLv$ sẽ kéo mọi vận tốc về bằng nhau. Đây là Bổ đề 4.2 trong bài."

### Slide 5 – Tính cứng: vì sao cần? (2 phút) ⭐

**Trên slide:** Hình `fig5_1_graphs.png` + bảng A4 (cứng, liên thông, dư thừa).
**Nói:** "Đây là ý tưởng quan trọng nhất. Ta chỉ ép **khoảng cách trên các cạnh**. Nếu đồ thị là một vòng 5 cạnh như hình (b), nó giống một chuỗi 5 thanh nối khớp, lắc được, nên ra hình méo. Hình (c) có đủ $2N-3=7$ cạnh nên không lắc được nữa, nhưng đỉnh 5 vẫn có thể **lật** qua đường 1–4. Phải đến (d) và (e), khi đồ thị **cứng toàn cục**, thì độ dài các cạnh mới quyết định duy nhất hình dạng."

### Slide 6 – Kiểm tra tính cứng (1 phút)

**Trên slide:**

- Laman: cứng **tổng quát** khi và chỉ khi có đồ thị con bao trùm $2N-3$ cạnh, mọi tập $k$ đỉnh có không quá $2k-3$ cạnh.
- Ma trận cứng: $\operatorname{rank}R=2N-3$.
- Jackson–Jordán: cứng toàn cục (tổng quát) khi và chỉ khi 3-liên thông và cứng dư thừa; cần ít nhất $2N-2$ cạnh.

**Nói:** "$2N-3$ đến từ đếm bậc tự do: $2N$ tọa độ trừ 3 chuyển động rigid. Em dùng hạng ma trận cứng để máy tính kiểm tra. Kết quả khớp với phân loại của bài báo cho cả 5 đồ thị."

### Slide 7 – Hàm thế (1 phút)

**Trên slide:** Hình `fig3_2_potential.png`; công thức $P=(d^*/d)^2+\ln(d/d^*)^2$; 3 tính chất (cực tiểu duy nhất tại $d^*$; tiến tới vô cùng ở hai đầu; **không đối xứng**: đẩy mạnh như $1/d^2$, hút yếu như $\ln d$).
**Nói:** "Khi gần hơn $d^*$ thì đẩy, khi xa hơn thì hút. Khi khoảng cách tiến về 0 thì lực đẩy tiến tới vô cùng, nên hai agent có cạnh nối không bao giờ va chạm."

### Slide 8 – Luật điều khiển (1,5 phút)

**Trên slide:** công thức (3.2) có gạch chân 3 thành phần, kèm bảng B1.
**Nói:** "Thành phần thứ nhất tạo hình dạng. Thành phần thứ hai xoay vector vận tốc cho cùng hướng với hàng xóm; nó vuông góc với vận tốc nên chỉ đổi hướng. Thành phần thứ ba kéo vận tốc về bằng nhau với hệ số $k$; ta sẽ thấy nó đóng vai trò **giảm chấn**."

### Slide 9 – Phân tích ổn định (2 phút)

**Trên slide:** 5 bước ở B2 dạng sơ đồ; hai loại cân bằng: (4.17) đạt đội hình ($U^0$) và (4.20) cân bằng sai ($U^*$).
**Nói:** "Bài báo xây dựng hàm Lyapunov, chứng minh đạo hàm của nó không dương, rồi dùng LaSalle: hệ hội tụ về tập mà mọi agent cùng vận tốc. Ở đó hợp lực bằng 0, nhưng hợp lực bằng 0 có hai khả năng: từng lực bằng 0, tức đúng hình, hoặc các lực triệt tiêu nhau, tức cân bằng sai. Định lý chỉ khẳng định đúng hình khi điều kiện đầu thuộc $U^0$. Lát nữa em sẽ đo xem $U^0$ lớn cỡ nào."

### Slide 10 – Thiết lập tái hiện (1 phút)

**Trên slide:** bảng C1 (Python, DOP853, tham số, vị trí đọc từ hình); câu cảnh báo "vận tốc ban đầu không được công bố".
**Nói:** "Em đọc vị trí ban đầu từ hình. Vận tốc ban đầu bài báo không cho, nên em ước lượng hướng từ mũi tên. Ở hai ca, em phải thử các seed ngẫu nhiên để có kết quả giống bài, và em ghi rõ điều này trong code."

### Slide 11 – Kết quả 5.1: loại đồ thị (2 phút) ⭐

**Trên slide:** lưới 2×2 các panel (b) của `fig5_2`, `fig5_5`, `fig5_6`, `fig5_7` + bảng tổng hợp C2.
**Nói:** "Với cả 6 trường hợp, kết luận khớp bài báo. Không cứng thì ra ngũ giác méo, và mỗi điều kiện đầu cho một hình khác. Cứng thì có trường hợp đỉnh 5 lật vào trong; mọi khoảng cách đều đúng nhưng hình sai. Cứng toàn cục thì ra đúng ngũ giác đều."

### Slide 12 – Kết quả 5.2: ảnh hưởng của k (2 phút) ⭐

**Trên slide:** `fig5_10_k1.png` + bảng C3 (k = 0, 1, 5: bài báo so với tái hiện).
**Nói:** "Với 10 agent, k = 1 hội tụ ở t ≈ 63, bài báo ghi khoảng 60. k = 5 hội tụ ở t ≈ 234, bài báo khoảng 200. Tức là k lớn hơn lại chậm hơn. Với k = 0, tốc độ cuối gấp gần 3 lần, đàn bay rất xa. Điều này khớp nhận xét 'quãng đường quá dài' của bài báo."

### Slide 13 – Mở rộng 1: năng lượng (1 phút)

**Trên slide:** `ext_energy.png`; công thức $\dot E=-k\,v^\top(L\otimes I)v\le0$.
**Nói:** "Em đề xuất một hàm Lyapunov đơn giản hơn: năng lượng cơ học. Đạo hàm của nó chỉ phụ thuộc thành phần đồng thuận vận tốc. Hệ quả: với k = 0 năng lượng được **bảo toàn**, nên chứng minh Lyapunov không áp dụng được cho k = 0. Mô phỏng xác nhận đường k = 0 nằm ngang hoàn toàn."

### Slide 14 – Mở rộng 2: quét k (1 phút)

**Trên slide:** `ext_k_sweep.png`.
**Nói:** "Khi k ≥ 1, thời gian hội tụ tăng tuyến tính theo k do quá cản. Khi k nhỏ thì có thể nhanh hơn, với k = 0,5 nhanh nhất, nhưng dễ kẹt. Vậy có một đánh đổi tốc độ – độ tin cậy, đúng là bài toán tối ưu mà tác giả nêu làm hướng phát triển."

### Slide 15 – Mở rộng 3: Monte Carlo (1,5 phút) ⭐

**Trên slide:** `ext_monte_carlo.png` + 2 kết luận in đậm.
**Nói:** "Em chạy 200 điều kiện đầu ngẫu nhiên cho mỗi đồ thị. Thứ nhất, cứng toàn cục loại bỏ hoàn toàn trường hợp đúng cạnh nhưng sai hình, đúng như lý thuyết. Thứ hai, khoảng 37 % vẫn bị kẹt ở cân bằng sai. Nghĩa là định lý đúng, nhưng miền $U^0$ không lớn như ta có thể nghĩ. Ước lượng $U^0$ là vấn đề mở mà chính tác giả cũng thừa nhận."

### Slide 16 – Kết luận và hướng phát triển (1 phút)

**Trên slide:**

- **Đóng góp của bài:** kết hợp tính cứng toàn cục + hàm thế + đồng thuận, tạo được đội hình hình học bất kỳ.
- **Kết quả tái hiện:** khớp kết luận của cả 10 hình.
- **Phát hiện thêm:** (1) khi k = 0 năng lượng bảo toàn; (2) khoảng 37 % bị kẹt; (3) tồn tại k tối ưu; (4) thập giác đều có hạng 16.
- **Hướng phát triển:** ước lượng $U^0$, chống kẹt, trễ truyền thông, nhiễu, đồ thị có hướng, tránh va chạm giữa các agent không có cạnh nối.

**Nói:** "Tóm lại, ý tưởng của bài báo đúng và được kiểm chứng bằng mô phỏng, nhưng điều kiện $U^0$ là điểm yếu thực sự về mặt ứng dụng. Em xin cảm ơn thầy cô và các bạn đã lắng nghe."

> **Mẹo:** nếu chỉ có 10–12 phút, gộp slide 4 với 6, slide 13 với 14, và lược slide 2. Ba slide có dấu ⭐ (5, 11, 15) là trọng tâm, không nên cắt.

# CÂU HỎI THƯỜNG GẶP KHI BẢO VỆ

**H: Tại sao không nối tất cả các agent với nhau (đồ thị đầy đủ) cho chắc?**
Đồ thị đầy đủ có $N(N-1)/2$ cạnh, mỗi agent phải đo khoảng cách tới mọi agent khác. Cách này không khả thi khi $N$ lớn và tầm cảm biến giới hạn. Đồ thị cứng toàn cục là cấu trúc *ít cạnh* mà vẫn bảo đảm hình dạng duy nhất. Thập giác chỉ cần 18 cạnh thay vì 45.

**H: Đồ thị (c) có đủ $2N-3$ cạnh, sao vẫn ra hình sai?**
Đủ $2N-3$ cạnh (Laman) chỉ bảo đảm *cứng*, tức không uốn liên tục được. Đồ thị (c) chỉ 2-liên thông: bỏ đỉnh 1 và 4 thì đỉnh 5 tách khỏi phần còn lại, nên đỉnh 5 có thể **lật đối xứng qua đường thẳng 1–4** mà mọi cạnh vẫn giữ nguyên độ dài (Hình 5.5).

**H: Đồ thị cứng toàn cục có luôn hội tụ đúng không?**

| col1 | col2 | col3 |
| ---- | ---- | ---- |
|      |      |      |
|      |      |      |


Không. Có các **cân bằng sai** ($U^*$): hợp lực trên mỗi agent bằng 0 nhưng từng cạnh chưa đúng độ dài. Kết quả Monte Carlo ở mục C4 đo được tỷ lệ này. Định lý 4.1 chỉ đúng trong miền hút $U^0$.

**H: Vì sao k lớn lại hội tụ chậm hơn?**
Hạng tử $-kLv$ hoạt động như **giảm chấn**. Khi $k$ quá lớn hệ bị *quá cản* (overdamped): vận tốc tương đối bị "khóa" lại nên các agent khó di chuyển về đúng vị trí. Khi $k$ quá nhỏ hệ *dưới cản*, dao động lâu. Tồn tại một $k$ tối ưu nằm giữa (mục C4).

**H: Agent có va chạm nhau không?**
Hai agent **có cạnh nối** thì không, vì lực đẩy tiến tới $\infty$ khi $d\to0$. Hai agent **không có cạnh nối** thì không có gì ngăn chúng va chạm. Đây là một hạn chế; bài báo gợi ý dùng $d-D$ để tạo vùng an toàn.

**H: Thành phần đồng thuận hướng có thực sự cần không?**
Thành phần này không làm thay đổi năng lượng ($n\perp v$), chỉ xoay vận tốc. Khi $k>0$, riêng hạng tử đồng thuận vận tốc đã đủ làm các vận tốc bằng nhau. Có thể kiểm chứng bằng cách đặt `use_direction=False` trong `FormationSystem`.

# TÀI LIỆU NÊN ĐỌC THÊM

- R. Olfati-Saber, R. Murray, *Consensus problems in networks of agents…*, IEEE TAC 2004 — đồng thuận, ma trận Laplace.
- H. Tanner, A. Jadbabaie, G. Pappas, *Stable flocking of mobile agents* (2003) — nguồn gốc hàm thế và thành phần hướng (tài liệu [26], [54] trong bài).
- B. Anderson, C. Yu, B. Fidan, J. Hendrickx, *Rigid graph control architectures for autonomous formations*, IEEE Control Systems Magazine 2008 — tổng quan về tính cứng.
- K.-K. Oh, M.-C. Park, H.-S. Ahn, *A survey of multi-agent formation control*, Automatica 2015.
- H. Khalil, *Nonlinear Systems*, chương 4 — Lyapunov và LaSalle.
- L. Krick, M. Broucke, B. Francis, *Stabilisation of infinitesimally rigid formations of multi-robot networks*, International Journal of Control 2009 — ổn định cục bộ và cân bằng sai trong điều khiển đội hình dựa trên khoảng cách.
- B. Hendrickson, *Conditions for unique graph realizations*, SIAM J. Computing 1992; B. Jackson, T. Jordán, *Connected rigidity matroids and unique realizations of graphs*, J. Combin. Theory Ser. B 2005; R. Connelly, *Generic global rigidity*, Discrete Comput. Geom. 2005 — tính cứng toàn cục.
