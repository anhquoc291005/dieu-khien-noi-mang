function [t, X] = mo_phong(p, r0, v0, T, nt, tol)
% Tich phan he (3.4) tu r0, v0 (N x 2) den thoi diem T, luu nt moc deu nhau.
opt = odeset('RelTol', tol, 'AbsTol', tol/100);
[t, X] = ode45(@(t,x) dong_luc(x, p), linspace(0, T, nt), [r0(:); v0(:)], opt);
end
