function kq = danh_gia(p, X)
% Danh gia trang thai cuoi: sai so canh, sai so hinh, ket luan.
nguong = 0.02;  N = p.N;
x = X(end,:).';
r = reshape(x(1:2*N), N, 2);
v = reshape(x(2*N+1:end), N, 2);

kq.sai_so_canh = max(abs(khoang_cach(p, X(end,:)) - do_dai_mong_muon(p)));
kq.sai_so_hinh = min(sai_so_hinh(r, p.Q), sai_so_hinh(r, p.Q*diag([1 -1])));
dv = v - mean(v, 1);
kq.lech_van_toc = max(sqrt(sum(dv.^2, 2)));
kq.toc_do = norm(mean(v, 1));

q = p;  q.k = 0;                        % v = 0, k = 0: chi con luc the
g = dong_luc([r(:); zeros(2*N,1)], q);
kq.luc_the = max(abs(g(2*N+1:end)));

if kq.sai_so_canh < nguong && kq.sai_so_hinh < nguong
    kq.ket_luan = 'dat';
elseif kq.sai_so_canh < nguong
    kq.ket_luan = 'dung canh, sai hinh';
elseif kq.luc_the < 1e-4 && kq.lech_van_toc < 1e-3
    kq.ket_luan = 'ket can bang sai';
else
    kq.ket_luan = 'chua hoi tu';
end
end

function e = sai_so_hinh(P, Q)
% Sai so trung binh binh phuong sau khi bo tinh tien va phep quay (Kabsch)
P = P - mean(P, 1);  Q = Q - mean(Q, 1);
[U, ~, W] = svd(Q.'*P);
S = diag([1, sign(det(U*W.'))]);
e = sqrt(mean(sum((Q*U*S*W.' - P).^2, 2)));
end
