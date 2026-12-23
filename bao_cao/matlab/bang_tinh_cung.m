function bang_tinh_cung()
% Phan loai tinh cung tong quat (vi tri ngau nhien) va hang tai hinh muc tieu.
fprintf('\n--- TINH CUNG CUA DO THI ---\n');
fprintf('%-10s %4s %5s %5s %6s %8s %9s %9s\n', 'do thi', '|E|', ...
        '2N-3', 'cung', 'kappa', 'du thua', 'toan cuc', 'hang R(Q)');
ten = {'b','c','d','e','thap_giac'};
rng(1);
for m = 1:numel(ten)
    p = cau_hinh_do_thi(ten{m});  N = p.N;  E = p.E;  can = 2*N - 3;
    Z = randn(N, 2);                                % vi tri tong quat
    cung = rank(ma_tran_cung(Z, E)) == can;
    du = cung;
    for e = 1:size(E,1)                             % bo tung canh mot
        du = du && rank(ma_tran_cung(Z, E([1:e-1, e+1:end], :))) == can;
    end
    kappa = do_lien_thong(p.A);
    fprintf('%-10s %4d %5d %5d %6d %8d %9d %9d\n', ten{m}, size(E,1), can, ...
            cung, kappa, du, kappa >= 3 && du, rank(ma_tran_cung(p.Q, E)));
end
end

function R = ma_tran_cung(r, E)
% Hang ung voi canh (i,j): (r_i - r_j)' o cot cua i, dau tru o cot cua j.
R = zeros(size(E,1), 2*size(r,1));
for e = 1:size(E,1)
    i = E(e,1);  j = E(e,2);  a = r(i,:) - r(j,:);
    R(e, 2*i-1:2*i) = a;
    R(e, 2*j-1:2*j) = -a;
end
end

function kappa = do_lien_thong(A)
% So dinh it nhat phai xoa de do thi mat lien thong.
N = size(A,1);
for kappa = 0:N-2
    S = nchoosek(1:N, kappa);
    for s = 1:size(S,1)
        giu = setdiff(1:N, S(s,:));
        H = A(giu, giu);
        if rank(diag(sum(H,2)) - H) < numel(giu) - 1, return; end
    end
end
kappa = N - 1;
end
