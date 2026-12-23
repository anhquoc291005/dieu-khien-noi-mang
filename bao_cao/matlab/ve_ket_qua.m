function ve_ket_qua(p, t, X, ten)
% Trai: doi hinh cuoi va vector van toc. Phai: khoang cach tren cac canh.
N = p.N;
x = X(end, 1:N);  y = X(end, N+1:2*N);
figure('Name', ten, 'Position', [100 100 1000 420]);
subplot(1,2,1);  hold on;  grid on;  axis equal;
for e = 1:size(p.E,1)
    plot(x(p.E(e,:)), y(p.E(e,:)), 'k-.');
end
quiver(x, y, X(end, 2*N+1:3*N), X(end, 3*N+1:4*N), 0.3, 'Color', [.4 .4 .4]);
for i = 1:N
    plot(x(i), y(i), 'o', 'MarkerSize', 8, 'LineWidth', 2);
    text(x(i), y(i), sprintf('  %d', i));
end
title(sprintf('%s, t = %g, k = %g', ten, t(end), p.k));  xlabel('x');  ylabel('y');
subplot(1,2,2);  plot(t, khoang_cach(p, X));  grid on;
xlabel('t');  ylabel('khoang cach tren cac canh');
end
