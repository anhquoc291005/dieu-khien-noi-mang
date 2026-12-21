%% MO_PHONG_DOI_HINH  Mo phong dieu khien doi hinh he da tac tu (ban MATLAB)
% Tai hien thi nghiem ngu giac (muc 5, do thi cung toan cuc) cua bai bao:
%   Y. Xiao, L. Zhou, "Dynamic modelling and numerical simulation of formation
%   control for intelligent multi-agent system with target geometric
%   configuration", Appl. Math. Comput. 444 (2023) 127826.
%
% He tich phan kep (3.4), moi agent i:
%   dr_i/dt = v_i
%   dv_i/dt = - sum_j a_ij P'(d_ij) (r_i - r_j)/d_ij             (luc the)
%             - sum_j a_ij (th_i - th_j) |v_i| / d_ij * n_i      (dong thuan huong)
%             - k sum_j a_ij (v_i - v_j)                         (dong thuan van toc)
% voi P(d) = (d*/d)^2 + ln((d/d*)^2), n_i vuong goc v_i.
%
% Chay:  >> mo_phong_doi_hinh        (MATLAB R2016b tro len; khong can toolbox)

clear; clc; close all;

%% ---------------------------- THAM SO (co the chinh) ----------------------
cfg.k          = 1.0;     % he so dong thuan van toc
cfg.T          = 300;     % thoi gian mo phong
cfg.seed       = 3;       % hat giong ngau nhien cho vi tri/huong ban dau
cfg.maxTry     = 30;      % thu toi da bao nhieu seed lien tiep de tim ca hoi tu
cfg.useDir     = true;    % false: tat thanh phan dong thuan huong
cfg.side       = 5;       % canh ngu giac muc tieu
cfg.tol        = 1e-2;    % nguong sai so hinh dang coi la "dung doi hinh"
cfg.edges      = [1 2; 1 3; 1 4; 1 5; 2 3; 2 5; 3 4; 4 5];  % Bang 5.1(d)

%% ---------------------------- DOI HINH MUC TIEU ---------------------------
N      = 5;
Rcirc  = cfg.side / (2*sin(pi/5));
ang    = pi/2 + 2*pi*(0:N-1)'/N;
target = Rcirc * [cos(ang), sin(ang)];          % N x 2, dinh 1 o tren cung

A = zeros(N); D = zeros(N);
for e = 1:size(cfg.edges,1)
    i = cfg.edges(e,1); j = cfg.edges(e,2);
    A(i,j) = 1; A(j,i) = 1;
    D(i,j) = norm(target(i,:) - target(j,:)); D(j,i) = D(i,j);
end
Lap = diag(sum(A,2)) - A;
par = struct('A',A,'D',D,'L',Lap,'k',cfg.k,'N',N,'useDir',cfg.useDir);

%% ---------------------------- MO PHONG ------------------------------------
opts = odeset('RelTol',1e-8,'AbsTol',1e-10);
tspan = linspace(0, cfg.T, 3000);
ok = false;
for s = cfg.seed : cfg.seed + cfg.maxTry - 1
    rng(s);
    r0 = 15*rand(N,2);                           % vi tri ngau nhien trong [0,15]^2
    th0 = 2*pi*rand(N,1);
    v0 = 0.7*[cos(th0), sin(th0)];               % |v| = 0.7, huong ngau nhien
    X0 = [r0(:); v0(:)];
    [t, X] = ode45(@(t,x) dong_luc(x, par), tspan, X0, opts);
    R = reshape(X(:,1:2*N),     [], N, 2);       % (thoi diem, agent, x/y)
    V = reshape(X(:,2*N+1:end), [], N, 2);
    err = sai_so_hinh(squeeze(R(end,:,:)), target);
    fprintf('seed %2d: sai so hinh dang cuoi = %.3e\n', s, err);
    if err < cfg.tol, ok = true; break; end
end
if ok
    fprintf('==> Hoi tu ve dung doi hinh (seed = %d)\n', s);
else
    fprintf(['==> Khong seed nao hoi tu dung (bai bao cung ghi nhan chi mot phan\n' ...
             '    dieu kien dau hoi tu, vi he co cac cuc tieu khac). Hien thi seed cuoi.\n']);
end

%% ---------------------------- DAI LUONG DO --------------------------------
nT = numel(t);
[I, J] = find(triu(A));
dEdge = zeros(nT, numel(I));
Ep = zeros(nT,1); Ek = zeros(nT,1); vSpread = zeros(nT,1);
for q = 1:nT
    r = squeeze(R(q,:,:)); v = squeeze(V(q,:,:));
    for e = 1:numel(I)
        dEdge(q,e) = norm(r(I(e),:) - r(J(e),:));
        Ep(q) = Ep(q) + the(dEdge(q,e), D(I(e),J(e)));
    end
    Ek(q) = 0.5*sum(v(:).^2);
    vSpread(q) = max(vecnorm(v - mean(v,1), 2, 2));
end

%% ---------------------------- VE HINH -------------------------------------
col = lines(N);
figure('Name','Quy dao & doi hinh','Position',[80 80 1100 450]);
subplot(1,2,1); hold on; axis equal; grid on;
for i = 1:N
    plot(R(:,i,1), R(:,i,2), '-', 'Color', col(i,:), 'LineWidth', 1);
    plot(R(1,i,1), R(1,i,2), 'o', 'Color', col(i,:), 'MarkerSize', 7);
end
title(sprintf('Quy dao (o = ban dau)  k = %.2g', cfg.k)); xlabel('x'); ylabel('y');

subplot(1,2,2); hold on; axis equal; grid on;
rf = squeeze(R(end,:,:)); vf = squeeze(V(end,:,:));
for e = 1:numel(I)
    plot(rf([I(e) J(e)],1), rf([I(e) J(e)],2), '-.', 'Color', [.4 .4 .4]);
end
for i = 1:N
    plot(rf(i,1), rf(i,2), 'o', 'MarkerFaceColor', col(i,:), 'MarkerEdgeColor','w', 'MarkerSize', 10);
    text(rf(i,1), rf(i,2), sprintf('  p%d', i));
end
quiver(rf(:,1), rf(:,2), vf(:,1), vf(:,2), 0.8*Rcirc/max(vecnorm(vf,2,2)+eps), 'k');
title(sprintf('Doi hinh tai t = %g  (sai so = %.2e)', cfg.T, err)); xlabel('x'); ylabel('y');

figure('Name','Khoang cach, nang luong, van toc','Position',[100 60 1100 650]);
subplot(2,2,1); hold on; grid on;
for e = 1:numel(I)
    plot(t, dEdge(:,e), 'LineWidth', 1);
    yline(D(I(e),J(e)), ':', 'Color', [.6 .6 .6]);
end
title('Khoang cach tren cac canh (net dut = d^*)'); xlabel('t'); ylabel('d_{ij}');

subplot(2,2,2); semilogy(t, max(abs(dEdge - D(sub2ind([N N], I, J))'), 1e-16), 'LineWidth', 1);
grid on; title('Sai lech |d_{ij} - d^*_{ij}|'); xlabel('t');

subplot(2,2,3); plot(t, Ep, t, Ek, t, Ep+Ek, 'LineWidth', 1.2); grid on;
legend('E_p','E_k','E_p+E_k','Location','best');
title('Nang luong (E_p+E_k khong tang)'); xlabel('t');

subplot(2,2,4); semilogy(t, max(vSpread,1e-16), 'LineWidth', 1.2); grid on;
title('Do lech van toc so voi trung binh'); xlabel('t'); ylabel('max_i |v_i - v̄|');

%% ---------------------------- HAM CUC BO ----------------------------------
function dX = dong_luc(X, p)
    N = p.N;
    r = reshape(X(1:2*N),     N, 2);
    v = reshape(X(2*N+1:end), N, 2);
    u = zeros(N,2);
    speed = vecnorm(v, 2, 2);
    th = atan2(v(:,2), v(:,1));
    nrm = [-sin(th), cos(th)];                  % phap tuyen n_i
    for i = 1:N
        for j = 1:N
            if p.A(i,j) == 0, continue; end
            df = r(i,:) - r(j,:);
            d  = norm(df);
            u(i,:) = u(i,:) - dthe(d, p.D(i,j)) * df / d;       % luc the
            if p.useDir && speed(i) > 1e-9
                dth = mod(th(i) - th(j) + pi, 2*pi) - pi;       % wrap (-pi,pi]
                u(i,:) = u(i,:) - dth * speed(i) / d * nrm(i,:);
            end
        end
    end
    u = u - p.k * (p.L * v);                                    % dong thuan van toc
    dX = [v(:); u(:)];
end

function P = the(d, ds)      % ham the P(d) = (ds/d)^2 + ln((d/ds)^2)
    s = d/ds;  P = 1/s^2 + log(s^2);
end

function g = dthe(d, ds)     % dP/dd = 2/d - 2 ds^2/d^3
    g = 2/d - 2*ds^2/d^3;
end

function e = sai_so_hinh(P, Q)
    % Sai so hinh dang sau khi bo tinh tien + quay (khong cho phan xa)
    P = P - mean(P,1);  Q = Q - mean(Q,1);
    [U, ~, W] = svd(Q' * P);
    S = eye(2);
    if det(U*W') < 0, S(2,2) = -1; end
    Rm = U * S * W';
    e = sqrt(mean(sum((Q*Rm - P).^2, 2)));
end
