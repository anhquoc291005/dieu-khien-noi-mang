function dem = monte_carlo(mau)
% Ti le dat doi hinh voi cac dieu kien dau ngau nhien (k = 1, t = 2000).
% dieu_kien_dau_mc.csv: moi hang [x1..x5 y1..y5 vx1..vx5 vy1..vy5],
% vi tri deu trong [0,15]^2, van toc chuan N(0, 0.7^2).
D = dlmread('dieu_kien_dau_mc.csv');
loai = {'dat', 'dung canh, sai hinh', 'ket can bang sai', 'chua hoi tu'};
ten  = {'b','c','d','e'};
dem  = zeros(numel(ten), numel(loai));
for g = 1:numel(ten)
    p = cau_hinh_do_thi(ten{g});
    for m = mau
        r0 = reshape(D(m, 1:10), 5, 2);
        v0 = reshape(D(m, 11:20), 5, 2);
        [~, X] = mo_phong(p, r0, v0, 2000, 4, 1e-7);
        kq = danh_gia(p, X);
        c = strcmp(kq.ket_luan, loai);
        dem(g, c) = dem(g, c) + 1;
    end
end
fprintf('\n--- MONTE CARLO (%d dieu kien dau) ---\n', numel(mau));
fprintf('%-7s %6s %22s %18s %13s\n', 'do thi', loai{:});
for g = 1:numel(ten)
    fprintf('%-7s %6d %22d %18d %13d\n', ten{g}, dem(g,:));
end
end
