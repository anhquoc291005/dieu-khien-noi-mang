function thi_nghiem_do_thi()
% N = 5, k = 1: sau truong hop ung voi Hinh 5.2 - 5.7 cua bai bao.
% Vi tri dau doc tu hinh cua bai bao; huong van toc uoc luong tu mui ten.
A1 = [10 11; 8 10; 7 9; 9 10; 7 10];
A2 = [7 5; 12 7; 13 10; 10 9; 9 12];
goc56 = [30.8337001717048 85.2517823745959 288.4588074743029 209.5783329831724 ...
         33.8863112065437];
ca = { '5.2','b',[5 5; 10 12; 10 6; 12 9; 6 14],   [60 240 135 60 120],  250
       '5.3','b',A1,                               [160 225 315 30 135], 250
       '5.4','c',A2,                               [150 225 315 45 120], 400
       '5.5','c',[7 5; 13 3; 13 10; 10 9; 10 7],   [160 225 315 45 300], 400
       '5.6','d',A1,                               goc56,               1000
       '5.7','e',A2,                               [135 225 315 45 120], 300 };

fprintf('\n--- N = 5, k = 1: ket luan tai t = 3000 ---\n');
fprintf('%-5s %-7s %11s %11s   %s\n','Hinh','do thi','ss canh','ss hinh','ket luan');
for m = 1:size(ca,1)
    p  = cau_hinh_do_thi(ca{m,2});
    v0 = 0.7*[cosd(ca{m,4}(:)), sind(ca{m,4}(:))];
    [~, X] = mo_phong(p, ca{m,3}, v0, 3000, 3, 1e-8);
    kq = danh_gia(p, X);
    fprintf('%-5s %-7s %11.2e %11.4f   %s\n', ca{m,1}, ca{m,2}, ...
            kq.sai_so_canh, kq.sai_so_hinh, kq.ket_luan);
    [t, X] = mo_phong(p, ca{m,3}, v0, ca{m,5}, 3000, 1e-8);
    ve_ket_qua(p, t, X, ['Hinh ' ca{m,1}]);
end
end
