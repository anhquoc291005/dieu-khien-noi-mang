function thi_nghiem_k(ds_k)
% N = 10: anh huong cua he so k (Hinh 5.9 - 5.11) va kiem chung nang luong.
[r0, v0] = dieu_kien_dau_thap_giac();
fprintf('\n--- N = 10: anh huong cua k ---\n');
fprintf('%4s %8s %9s %10s %10s %12s   %s\n', 'k', 'T', 't hoi tu', ...
        'toc do', 'ss hinh', 'max dE', 'ket luan');
for k = ds_k
    p = cau_hinh_do_thi('thap_giac');  p.k = k;
    if k == 0,     T = 15000;  nt = 6000;
    elseif k == 1, T = 200;    nt = 3000;
    else,          T = 400;    nt = 3000;
    end
    [t, X] = mo_phong(p, r0, v0, T, nt, 1e-9);
    if T < 3000                             % ket luan xet tai t >= 3000
        [~, Xd] = mo_phong(p, r0, v0, 3000, 3, 1e-9);
    else
        Xd = X;
    end
    kq = danh_gia(p, Xd);
    E  = nang_luong(p, X);                  % ly thuyet: E khong bao gio tang
    fprintf('%4g %8g %9.1f %10.3f %10.4f %12.2e   %s\n', k, T, ...
            thoi_diem_hoi_tu(p, t, X), kq.toc_do, kq.sai_so_hinh, ...
            max(diff(E)), kq.ket_luan);
    fprintf('     E(0) = %.4f, E(T) = %.4f\n', E(1), E(end));
    ve_ket_qua(p, t, X, sprintf('N = 10, k = %g', k));
end
end
