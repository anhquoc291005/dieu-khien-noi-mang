function tc = quet_k(ds_k)
% Thoi diem hoi tu theo k (N = 10), mo phong den t = 3000.
[r0, v0] = dieu_kien_dau_thap_giac();
fprintf('\n--- QUET HE SO k ---\n');
tc = zeros(size(ds_k));
for m = 1:numel(ds_k)
    p = cau_hinh_do_thi('thap_giac');  p.k = ds_k(m);
    [t, X] = mo_phong(p, r0, v0, 3000, 6000, 1e-8);
    tc(m) = thoi_diem_hoi_tu(p, t, X);
    kq = danh_gia(p, X);
    fprintf('k = %4g   t hoi tu = %6.1f   %s\n', ds_k(m), tc(m), kq.ket_luan);
end
figure('Name', 'Quet k');
loglog(ds_k, tc, 'o-', 'LineWidth', 1.5);  grid on;
xlabel('k');  ylabel('thoi diem hoi tu');
end
