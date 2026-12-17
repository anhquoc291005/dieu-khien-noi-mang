# Kịch bản thuyết trình (13 slide, khoảng 14 phút 0 giây)

Lời nói đã được chép vào phần Notes của từng slide trong file PowerPoint. Nói chậm, khoảng 130–150 từ mỗi phút. Ba slide trọng tâm: 4, 9, 12, không nên cắt.

| Slide | Nội dung | Thời lượng | Mốc cộng dồn |
|---|---|---|---|
| 1 | Tiêu đề | 0:30 | 0:30 |
| 2 | Bài toán | 1:00 | 1:30 |
| 3 | Công cụ | 1:00 | 2:30 |
| 4 | Vì sao cần cứng toàn cục | 1:30 | 4:00 |
| 5 | Hàm thế | 0:45 | 4:45 |
| 6 | Luật điều khiển | 1:15 | 6:00 |
| 7 | Phân tích ổn định | 1:15 | 7:15 |
| 8 | Thiết lập tái hiện | 0:30 | 7:45 |
| 9 | Kết quả 5.1 | 1:45 | 9:30 |
| 10 | Kết quả 5.2 | 1:15 | 10:45 |
| 11 | Mở rộng: năng lượng và k | 1:15 | 12:00 |
| 12 | Monte Carlo | 1:15 | 13:15 |
| 13 | Kết luận | 0:45 | 14:00 |

## Slide 1. Tiêu đề (0:30)

Em xin chào thầy cô và các bạn. Hôm nay em trình bày bài báo của Xiao và Zhou, đăng trên Applied Mathematics and Computation năm 2023, về điều khiển đội hình cho hệ đa tác tử với một cấu hình hình học mục tiêu. Ngoài việc trình bày lại lý thuyết, em đã lập trình tái hiện toàn bộ mô phỏng của bài và làm thêm ba thí nghiệm mở rộng.

## Slide 2. Bài toán (1:00)

Ta có N agent, có thể là robot hay UAV, chuyển động trên mặt phẳng. Không có leader, không có GPS; mỗi agent chỉ dùng thông tin tương đối với vài hàng xóm. Mỗi agent được mô hình như một chất điểm theo định luật Newton: ta chỉ điều khiển gia tốc, nên agent có quán tính. Mục tiêu có hai phần: thứ nhất, mọi agent cùng vận tốc và hướng; thứ hai, khoảng cách giữa các cặp agent tiến về giá trị mong muốn, tức là tạo đúng hình. Hướng tiếp cận của bài gồm năm bước như bên phải: từ hình mục tiêu, thiết kế một đồ thị cứng toàn cục, đồ thị cho ra khoảng cách mong muốn trên mỗi cạnh, đưa vào luật điều khiển, và cuối cùng chứng minh ổn định bằng Lyapunov.

## Slide 3. Công cụ (1:00)

Có ba công cụ lý thuyết. Thứ nhất là ma trận Laplace, L bằng D trừ A. Vì nhân của L chỉ chứa vector hằng khi đồ thị liên thông, luật trừ k L v sẽ kéo mọi vận tốc về bằng nhau. Thứ hai là tính cứng: một hình phẳng N điểm có 2N tọa độ, trừ 3 chuyển động tịnh tiến và quay, nên cần ít nhất 2N trừ 3 cạnh; em kiểm tra bằng hạng ma trận cứng. Thứ ba là cứng toàn cục: theo Jackson và Jordán, đồ thị phải 3-liên thông và cứng dư thừa, khi đó độ dài cạnh xác định duy nhất hình dạng.

## Slide 4. Vì sao cần cứng toàn cục (1:30)

Đây là ý quan trọng nhất của bài. Ta chỉ ép khoảng cách trên các cạnh. Với đồ thị b, chỉ là vòng 5 cạnh, nó giống chuỗi 5 thanh nối khớp, lắc được, nên dù mọi cạnh đúng độ dài thì hình vẫn méo. Đồ thị c có đủ 7 cạnh, bằng 2N trừ 3, nên không lắc được nữa; nhưng đỉnh 5 chỉ nối với đỉnh 1 và 4, nên có thể lật đối xứng qua đường thẳng 1–4 mà mọi cạnh vẫn giữ độ dài. Chỉ đến d và e, khi đồ thị cứng toàn cục, độ dài cạnh mới quyết định duy nhất ngũ giác đều.

## Slide 5. Hàm thế (0:45)

Để ép khoảng cách, bài dùng hàm thế nhân tạo. Hàm này có cực tiểu duy nhất tại d bằng d sao. Gần hơn thì đẩy, xa hơn thì hút. Khi khoảng cách tiến về 0, lực đẩy tiến tới vô cùng, nên hai agent có cạnh nối không bao giờ va chạm. Lưu ý hàm không đối xứng: đẩy mạnh như 1 trên d bình phương, còn hút yếu như log.

## Slide 6. Luật điều khiển (1:15)

Luật điều khiển có ba thành phần. Thành phần một là lực thế, tạo hình dạng. Thành phần hai là đồng thuận hướng: nó nhân với vector n(i) vuông góc với vận tốc, nên chỉ xoay hướng mà không đổi tốc độ. Thành phần ba là đồng thuận vận tốc với hệ số k, kéo vận tốc các agent về bằng nhau. Lát nữa ta sẽ thấy thành phần này thực chất đóng vai trò giảm chấn, và việc chọn k ảnh hưởng lớn đến kết quả.

## Slide 7. Phân tích ổn định (1:15)

Bài báo chọn một hàm Lyapunov gồm thế năng, động năng và góc hướng, chứng minh đạo hàm không dương, rồi dùng nguyên lý LaSalle: hệ hội tụ về tập mà mọi agent cùng hướng, cùng vận tốc. Tại đó hợp lực lên mỗi agent bằng 0. Nhưng hợp lực bằng 0 có hai khả năng: từng lực bằng 0, tức đúng hình; hoặc các lực triệt tiêu nhau, tức hệ đứng ở một cân bằng sai. Vì vậy định lý chỉ đảm bảo đúng hình khi điều kiện đầu thuộc tập U không, và bài báo không ước lượng tập này. Lát nữa em sẽ đo xem nó lớn cỡ nào.

## Slide 8. Thiết lập tái hiện (0:30)

Em dùng Python với bộ giải Runge–Kutta bậc 8, sai số rất nhỏ. Ngũ giác cạnh 5 cho mục 5.1, thập giác bán kính 1 cho mục 5.2. Vị trí ban đầu em đọc từ hình. Điểm cần lưu ý: bài báo không công bố vận tốc ban đầu, nên em ước lượng hướng từ mũi tên trong hình. Do đó em so sánh kết luận định tính, không so từng con số.

## Slide 9. Kết quả 5.1 (1:45)

Đây là kết quả về ảnh hưởng của loại đồ thị. Góc trên trái, đồ thị không cứng: mọi cạnh đúng bằng 5, mọi agent cùng vận tốc, nhưng hình cuối là ngũ giác méo; với điều kiện đầu khác lại ra một hình méo khác. Góc trên phải, đồ thị cứng: đỉnh 5 lật vào trong, mọi khoảng cách vẫn đúng nên lực thế bằng 0 và hệ dừng ở hình sai này. Hai hình dưới, đồ thị cứng toàn cục: ra đúng ngũ giác đều. Bảng bên phải cho thấy cả 6 trường hợp đều khớp kết luận của bài báo. Một chi tiết thú vị: với hình 5.6, chỉ cần làm tròn góc vận tốc ban đầu tới 1 độ là kết quả chuyển từ đạt sang kẹt, cho thấy biên của U không rất phức tạp.

## Slide 10. Kết quả 5.2 (1:15)

Với 10 agent tạo thập giác, hình này là trường hợp k bằng 1. Bảng dưới so sánh ba giá trị k. Với k bằng 1, em hội tụ ở khoảng 63, bài báo ghi khoảng 60. Với k bằng 5, em được 234, bài báo khoảng 200. Tức là k lớn hơn lại chậm hơn. Với k bằng 0, hệ của em hội tụ nhanh hơn bài báo nhiều, nhưng tốc độ chung cuối cùng gấp gần 3 lần, đàn bay rất xa; điều này khớp với nhận xét quãng đường quá dài của bài báo.

## Slide 11. Mở rộng: năng lượng và k (1:15)

Phần mở rộng thứ nhất: em đề xuất dùng năng lượng cơ học làm hàm Lyapunov. Thành phần hướng không sinh công vì vuông góc với vận tốc, nên đạo hàm năng lượng chỉ còn trừ k nhân một dạng toàn phương của Laplace, luôn không dương. Hệ quả quan trọng: khi k bằng 0, năng lượng được bảo toàn, đường k bằng 0 trên hình nằm ngang, nên LaSalle không chứng minh được hội tụ cho trường hợp này. Phần mở rộng thứ hai: em quét k. Khi k từ 1 trở lên, thời gian hội tụ tăng gần tuyến tính, do hệ bị quá cản. Khi k nhỏ, có thể nhanh hơn, k bằng 0,5 nhanh nhất, nhưng dễ kẹt. Đây là đánh đổi giữa tốc độ và độ tin cậy, đúng bài toán tối ưu k mà bài báo nêu làm hướng phát triển.

## Slide 12. Monte Carlo (1:15)

Thí nghiệm thứ ba: em chạy 200 điều kiện đầu ngẫu nhiên, dùng chung cho cả bốn đồ thị. Hai kết luận. Thứ nhất, đồ thị cứng toàn cục loại bỏ hoàn toàn trường hợp đúng cạnh nhưng sai hình: 0 phần trăm, đúng như lý thuyết. Thứ hai, khoảng 37 phần trăm điều kiện đầu vẫn bị kẹt ở cân bằng sai. Nghĩa là định lý đúng, nhưng miền U không không lớn như ta có thể nghĩ. Ước lượng miền này là vấn đề mở mà chính tác giả cũng thừa nhận.

## Slide 13. Kết luận (0:45)

Tóm lại: bài báo kết hợp cứng toàn cục, hàm thế và đồng thuận để tạo đội hình hình học bất kỳ. Em đã tái hiện được kết luận của cả 10 hình. Em phát hiện thêm: khi k bằng 0 năng lượng bảo toàn, khoảng 37 phần trăm điều kiện đầu bị kẹt, và tồn tại k tối ưu. Hướng phát triển là ước lượng U không, chống kẹt, xét trễ truyền thông, nhiễu và đồ thị có hướng. Em xin cảm ơn thầy cô và các bạn đã lắng nghe, em sẵn sàng nhận câu hỏi.

## Nếu bị cắt thời gian

- Còn 10 phút: bỏ slide 8 (nói 1 câu ở slide 9), rút slide 3 và 5 còn 30 giây mỗi slide.
- Thừa thời gian: ở slide 9 nói thêm hình 5.3 (cùng đồ thị không cứng nhưng ra hình méo khác).

## Câu hỏi hay gặp (xem thêm cuối file HUONG_DAN_VA_BAO_CAO.md)

- Sao không nối tất cả agent với nhau? Đồ thị đầy đủ cần N(N−1)/2 cạnh, không khả thi khi N lớn; thập giác chỉ cần 18 cạnh thay vì 45.
- Đồ thị (c) đủ 2N−3 cạnh sao vẫn sai hình? Nó chỉ cứng, chưa cứng toàn cục: chỉ 2-liên thông nên đỉnh 5 lật qua đường 1–4 được.
- Cứng toàn cục có luôn hội tụ đúng không? Không, Monte Carlo cho thấy khoảng 37 % kẹt ở cân bằng sai.
