function ds = do_dai_mong_muon(p)
% Hang chua d*_ij cua cac canh, cung thu tu voi p.E.
ds = p.B(sub2ind(size(p.B), p.E(:,1), p.E(:,2))).';
end
