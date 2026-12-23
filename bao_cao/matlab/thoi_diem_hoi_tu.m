function tc = thoi_diem_hoi_tu(p, t, X)
% Moc som nhat ma tu do ve sau moi canh lech < 0.02 va van toc lech < 0.02.
N = p.N;
lech_canh = max(abs(khoang_cach(p, X) - do_dai_mong_muon(p)), [], 2);
vx = X(:, 2*N+1:3*N);  vy = X(:, 3*N+1:4*N);
lech_v = max(sqrt((vx - mean(vx,2)).^2 + (vy - mean(vy,2)).^2), [], 2);
xau = find(lech_canh >= 0.02 | lech_v >= 0.02, 1, 'last');
if isempty(xau),          tc = t(1);
elseif xau == numel(t),   tc = NaN;         % chua hoi tu
else,                     tc = t(xau + 1);
end
end
