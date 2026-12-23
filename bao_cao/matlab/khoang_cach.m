function d = khoang_cach(p, X)
% Khoang cach tren tung canh (cot) tai tung thoi diem (hang).
i = p.E(:,1);  j = p.E(:,2);  N = p.N;
d = sqrt((X(:,i) - X(:,j)).^2 + (X(:,N+i) - X(:,N+j)).^2);
end
