function dX = dong_luc(X, p)
% Ve phai cua he (3.4). X = [x; y; vx; vy], moi khoi dai N.
N = p.N;
x  = X(1:N);        y  = X(N+1:2*N);
vx = X(2*N+1:3*N);  vy = X(3*N+1:4*N);
dx = x - x.';       dy = y - y.';               % r_i - r_j
d  = sqrt(dx.^2 + dy.^2) + eye(N);              % +eye de tranh chia cho 0

% (1) Luc the: P'(d)/d = 2/d^2 - 2 d*^2/d^4, chi tinh tren cac canh
c  = p.A .* (2./d.^2 - 2*p.B.^2./d.^4);
Fx = -sum(c.*dx, 2);
Fy = -sum(c.*dy, 2);

% (2) Dong thuan huong: |v_i| n(i) = (-vy_i, vx_i)
th  = atan2(vy, vx);
dth = mod(th - th.' + pi, 2*pi) - pi;           % dua ve [-pi, pi)
w   = sum(p.A .* dth ./ d, 2);

% (3) Dong thuan van toc: k L v
ux = Fx + w.*vy - p.k*(p.L*vx);
uy = Fy - w.*vx - p.k*(p.L*vy);
dX = [vx; vy; ux; uy];
end
