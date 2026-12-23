# Kịch bản thuyết trình (15 slide, khoảng 15 phút)

Lời nói đã được chép vào phần Notes của từng slide trong file PowerPoint. Nói chậm, khoảng 130–150 từ mỗi phút. Ba slide trọng tâm: 4, 9, 14, không nên cắt.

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
| 9 | Ảnh hưởng của loại đồ thị | 1:45 | 9:30 |
| 10 | Quá trình hội tụ của ngũ giác | 0:30 | 10:00 |
| 11 | Ảnh hưởng của hệ số k | 1:15 | 11:15 |
| 12 | So sánh ba giá trị k | 0:30 | 11:45 |
| 13 | Mở rộng: năng lượng và k | 1:15 | 13:00 |
| 14 | Monte Carlo | 1:15 | 14:15 |
| 15 | Kết luận | 0:45 | 15:00 |

## Slide 1. Tiêu đề (0:30)

Chúng em xin chào thầy cô và các bạn. Hôm nay nhóm chúng em trình bày bài báo của Xiao và Zhou, đăng trên Applied Mathematics and Computation năm 2023, về điều khiển đội hình cho hệ đa tác tử với một cấu hình hình học mục tiêu. Ngoài việc trình bày lại lý thuyết, chúng em đã lập trình tái hiện toàn bộ mô phỏng của bài và làm thêm ba thí nghiệm mở rộng.

## Slide 2. Bài toán (1:00)

Ta có N tác tử, có thể là robot hay UAV, chuyển động trên mặt phẳng. Không có tác tử dẫn đầu, không có GPS; mỗi tác tử chỉ dùng thông tin của vài tác tử lân cận. Riêng vận tốc và góc hướng cần đo theo một hướng tham chiếu chung cho cả nhóm, ví dụ như la bàn. Mỗi tác tử được mô hình như một chất điểm theo định luật Newton: ta chỉ điều khiển gia tốc, nên tác tử có quán tính. Mục tiêu có hai phần: thứ nhất, mọi tác tử cùng vận tốc và hướng; thứ hai, khoảng cách giữa các cặp tác tử tiến về giá trị mong muốn, tức là tạo đúng hình. Hướng tiếp cận của bài gồm năm bước như bên phải: từ hình mục tiêu, thiết kế một đồ thị cứng toàn cục, đồ thị cho ra khoảng cách mong muốn trên mỗi cạnh, đưa vào luật điều khiển, và cuối cùng chứng minh ổn định bằng Lyapunov.

## Slide 3. Công cụ (1:00)

Có ba công cụ lý thuyết. Thứ nhất là ma trận Laplace, L bằng D trừ A. Vì nhân của L chỉ chứa vector hằng khi đồ thị liên thông, luật trừ k L v sẽ kéo mọi vận tốc về bằng nhau. Thứ hai là tính cứng: một hình phẳng N điểm có 2N tọa độ, trừ 3 chuyển động tịnh tiến và quay, nên cần ít nhất 2N trừ 3 cạnh; chúng em kiểm tra bằng hạng ma trận cứng. Thứ ba là cứng toàn cục: theo Jackson và Jordán, đồ thị phải 3-liên thông và cứng dư thừa, khi đó độ dài cạnh xác định duy nhất hình dạng.

## Slide 4. Vì sao cần cứng toàn cục (1:30)

Đây là ý quan trọng nhất của bài. Ta chỉ ép khoảng cách trên các cạnh. Với đồ thị b, chỉ là vòng 5 cạnh, nó giống chuỗi 5 thanh nối khớp, lắc được, nên dù mọi cạnh đúng độ dài thì hình vẫn méo. Đồ thị c có đủ 7 cạnh, bằng 2N trừ 3, nên không lắc được nữa; nhưng đỉnh 5 chỉ nối với đỉnh 1 và 4, nên có thể lật đối xứng qua đường thẳng 1–4 mà mọi cạnh vẫn giữ độ dài. Chỉ đến d và e, khi đồ thị cứng toàn cục, độ dài cạnh mới quyết định duy nhất ngũ giác đều.

## Slide 5. Hàm thế (0:45)

Để ép khoảng cách, bài dùng hàm thế nhân tạo. Hàm này có cực tiểu duy nhất tại d bằng d sao. Gần hơn thì đẩy, xa hơn thì hút. Khi khoảng cách tiến về 0, lực đẩy tiến tới vô cùng, nên hai tác tử có cạnh nối không bao giờ va chạm. Lưu ý hàm không đối xứng: khi d nhỏ, hàm thế tăng nhanh như 1 trên d bình phương, còn khi d lớn chỉ tăng chậm như log d.

## Slide 6. Luật điều khiển (1:15)

Luật điều khiển có ba thành phần. Thành phần một là lực thế, tạo hình dạng. Thành phần hai là đồng thuận hướng: nó nhân với vector n(i) vuông góc với vận tốc, nên chỉ xoay hướng mà không trực tiếp đổi tốc độ. Thành phần ba là đồng thuận vận tốc với hệ số k, kéo vận tốc các tác tử về bằng nhau. Lát nữa ta sẽ thấy thành phần này thực chất đóng vai trò giảm chấn, và việc chọn k ảnh hưởng lớn đến kết quả.

## Slide 7. Phân tích ổn định (1:15)

Bài báo chọn một hàm Lyapunov gồm thế năng, động năng và góc hướng, chứng minh đạo hàm không dương, rồi dùng nguyên lý LaSalle: hệ hội tụ về tập mà mọi tác tử cùng hướng, cùng vận tốc. Tại đó hợp lực lên mỗi tác tử bằng 0. Nhưng hợp lực bằng 0 có hai khả năng: từng lực bằng 0, tức đúng hình; hoặc các lực triệt tiêu nhau, tức là cân bằng sai: cả nhóm vẫn bay đều cùng vận tốc nhưng hình thì sai. Vì vậy định lý chỉ đảm bảo đúng hình khi điều kiện đầu thuộc tập U không, và bài báo không ước lượng tập này. Lát nữa chúng em sẽ đo xem nó lớn cỡ nào.

## Slide 8. Thiết lập tái hiện (0:30)

Chúng em viết chương trình bằng cả Python và Matlab, dùng hai bộ giải khác nhau và cùng điều kiện đầu; mã Matlab được chạy kiểm chứng trên phần mềm tương thích Octave, và hai bản cho kết quả trùng nhau. Ngũ giác cạnh 5 cho mục 5.1, thập giác bán kính 1 cho mục 5.2. Vị trí ban đầu chúng em đọc từ hình. Điểm cần lưu ý: bài báo không công bố vận tốc ban đầu, nên chúng em ước lượng hướng từ mũi tên trong hình, hoặc chọn một bộ hướng ngẫu nhiên cố định ở hình 5.6 và các trường hợp mười tác tử. Do đó chúng em so sánh kết luận định tính, không so từng con số.

## Slide 9. Ảnh hưởng của loại đồ thị (1:45)

Đây là kết quả về ảnh hưởng của loại đồ thị. Hai hình đầu, 5.2 và 5.3, là đồ thị không cứng: mọi cạnh đúng bằng 5, mọi tác tử cùng vận tốc, nhưng với hai điều kiện đầu khác nhau thì ra hai ngũ giác méo khác nhau. Hình 5.4 và 5.5 là đồ thị cứng: có trường hợp đạt, có trường hợp đỉnh 5 lật vào trong; lúc đó mọi khoảng cách vẫn đúng nên lực thế bằng 0 và hệ giữ nguyên hình sai này. Hai hình cuối, đồ thị cứng toàn cục: ra đúng ngũ giác đều. Bảng bên phải cho thấy cả 6 trường hợp đều khớp kết luận của bài báo. Một chi tiết thú vị: với hình 5.6, chỉ cần làm tròn góc vận tốc ban đầu tới 1 độ là kết quả chuyển từ đạt sang kẹt, cho thấy biên của U không rất phức tạp.

## Slide 10. Quá trình hội tụ của ngũ giác (0:30)

Đây là khoảng cách trên các cạnh theo thời gian của cả sáu trường hợp vừa rồi. Mọi đường đều về đúng giá trị mong muốn, kể cả ba trường hợp 5.2, 5.3 và 5.5 có hình cuối sai. Vậy chỉ nhìn khoảng cách trên cạnh thì không biết hình đúng hay sai. Riêng hình 5.6, các đường gần như đi ngang đến khoảng t bằng 300 rồi mới về đích: hệ đã đi qua gần một cân bằng sai rồi thoát ra.

## Slide 11. Ảnh hưởng của hệ số k (1:15)

Thí nghiệm này có 10 tác tử tạo thập giác. Bên trái là đồ thị 18 cạnh, bên phải là trạng thái đầu, dùng chung cho cả ba giá trị k. Bảng dưới so sánh ba giá trị k. Với k bằng 1, mô phỏng hội tụ ở khoảng 63, bài báo ghi khoảng 60. Với k bằng 5, mô phỏng cho 234, bài báo khoảng 200. Tức là k lớn hơn lại chậm hơn. Với k bằng 0, mô phỏng hội tụ ở khoảng 58, sớm hơn nhiều so với mốc 13 nghìn của bài báo; kết quả này phụ thuộc mạnh vào vận tốc đầu mà bài báo không công bố. Tốc độ chung cuối cùng gấp khoảng 2,7 lần trường hợp k bằng 1, đàn bay rất xa; điều này khớp với nhận xét quãng đường quá dài của bài báo.

## Slide 12. So sánh ba giá trị k (0:30)

Đây là kết quả của ba giá trị k. Cả ba đều tạo được thập giác. Với k bằng 0, các khoảng cách dao động lúc đầu vì không có giảm chấn, và tọa độ cuối cỡ 50 nghìn, tức là đàn đã bay rất xa. Với k bằng 5, chuyển động bị cản mạnh nên các đường về đích chậm hơn hẳn; lưu ý trục thời gian của hình này dài gấp đôi.

## Slide 13. Mở rộng: năng lượng và k (1:15)

Phần mở rộng thứ nhất: chúng em dùng năng lượng cơ học làm hàm Lyapunov. Thành phần hướng không sinh công vì vuông góc với vận tốc, nên đạo hàm năng lượng chỉ còn trừ k nhân một dạng toàn phương của Laplace, luôn không dương. Hệ quả quan trọng: khi k bằng 0, năng lượng được bảo toàn, đường k bằng 0 trên hình nằm ngang, nên không suy ra được hội tụ từ năng lượng cho trường hợp này. Phần mở rộng thứ hai: chúng em quét 13 giá trị k với cùng một điều kiện đầu. Khi k từ 1 trở lên, thời gian hội tụ tăng gần tuyến tính, do hệ bị quá cản. Khi k nhỏ, có thể nhanh hơn, k bằng 0,5 nhanh nhất, nhưng dễ kẹt. Đây là đánh đổi giữa tốc độ và khả năng đạt đúng hình. Vì chỉ thử một điều kiện đầu nên chưa thể coi 0,5 là giá trị tối ưu chung; chọn k tối ưu vẫn là hướng phát triển mà bài báo nêu.

## Slide 14. Monte Carlo (1:15)

Thí nghiệm thứ ba: chúng em chạy 200 điều kiện đầu ngẫu nhiên, dùng chung cho cả bốn đồ thị. Hai kết luận. Thứ nhất, đồ thị cứng toàn cục loại bỏ hoàn toàn trường hợp đúng cạnh nhưng sai hình: 0 phần trăm, đúng như lý thuyết. Thứ hai, khoảng 37 phần trăm điều kiện đầu vẫn bị kẹt ở cân bằng sai. Nghĩa là định lý đúng, nhưng miền U không không lớn như ta có thể nghĩ. Ước lượng miền này là vấn đề mở mà chính tác giả cũng thừa nhận.

## Slide 15. Kết luận (0:45)

Tóm lại: bài báo kết hợp cứng toàn cục, hàm thế và đồng thuận để tạo đội hình theo hình mục tiêu cho trước. Chúng em đã tái hiện được kết luận định tính của các mô phỏng trong bài; riêng k bằng 0 khác về thời gian. Chúng em thấy thêm ba điều: khi k bằng 0 năng lượng bảo toàn, khoảng 37 phần trăm điều kiện đầu bị kẹt, và k nhỏ có thể nhanh nhưng dễ kẹt. Hướng phát triển là ước lượng U không, chống kẹt, tránh va chạm, xét trễ truyền thông, nhiễu và đồ thị có hướng. Chúng em xin cảm ơn thầy cô và các bạn đã lắng nghe, và sẵn sàng nhận câu hỏi.

## Nếu bị cắt thời gian

- Còn 14 phút: bỏ slide 10 và 12 (slide 11 đã có bảng số liệu).
- Còn 10 phút: bỏ slide 10 và 12, bỏ slide 8 (nói 1 câu ở slide 9), rút slide 3 và 5 còn 30 giây mỗi slide.
- Thừa thời gian: ở slide 12 nói thêm vì sao k = 0 bay xa (năng lượng không bị tiêu tán, xem slide 13).

## Câu hỏi hay gặp (xem thêm cuối file HUONG_DAN_VA_BAO_CAO.md)

- Sao không nối tất cả tác tử với nhau? Đồ thị đầy đủ cần N(N−1)/2 cạnh, không khả thi khi N lớn; thập giác chỉ cần 18 cạnh thay vì 45.
- Đồ thị (c) đủ 2N−3 cạnh sao vẫn sai hình? Nó chỉ cứng, chưa cứng toàn cục: chỉ 2-liên thông nên đỉnh 5 lật qua đường 1–4 được.
- Cứng toàn cục có luôn hội tụ đúng không? Không, Monte Carlo cho thấy khoảng 37 % kẹt ở cân bằng sai.
