% CHAY_TAT_CA  Chay toan bo mo phong cua bao cao (MATLAB R2016b tro len).
% Bai bao goc: Y. Xiao, L. Zhou, Appl. Math. Comput. 444 (2023) 127826.
% Khong can toolbox. Dat thu muc lam viec tai thu muc chua file nay.
clear; clc; close all;

bang_tinh_cung();          % Bang phan loai tinh cung cua 5 do thi
thi_nghiem_do_thi();       % N = 5: anh huong cua loai do thi
thi_nghiem_k([1 5 0]);     % N = 10: anh huong cua he so k, nang luong
quet_k([0.1 0.2 0.3 0.5 0.7 1 1.5 2 3 4 5 7 10]);
monte_carlo(1:200);        % 200 dieu kien dau x 4 do thi (chay lau nhat)
