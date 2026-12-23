function E = nang_luong(p, X)
% Nang luong co hoc E = tong P(d_ij) tren cac canh + dong nang.
s = khoang_cach(p, X) ./ do_dai_mong_muon(p);
E = sum(1./s.^2 + log(s.^2), 2) + 0.5*sum(X(:, 2*p.N+1:end).^2, 2);
end
