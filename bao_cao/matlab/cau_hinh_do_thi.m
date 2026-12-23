function p = cau_hinh_do_thi(ten)
% Hinh muc tieu, danh sach canh va cac ma tran A_G, B_G, L.
switch ten
    case 'b', E = [1 2; 1 5; 2 3; 3 4; 4 5];
    case 'c', E = [1 2; 1 3; 1 4; 1 5; 2 3; 3 4; 4 5];
    case 'd', E = [1 2; 1 3; 1 4; 1 5; 2 3; 2 5; 3 4; 4 5];
    case 'e', E = [1 2; 1 4; 1 5; 2 3; 2 5; 3 4; 3 5; 4 5];
    case 'thap_giac'
        E = [(1:10)', [2:10 1]'; 1 4; 1 8; 2 5; 2 7; 5 10; 7 10; 3 6; 6 9];
    otherwise, error('Khong co do thi %s', ten);
end
if strcmp(ten, 'thap_giac')
    N = 10;  Rn = 1;                    % ban kinh duong tron ngoai tiep
else
    N = 5;   Rn = 5/(2*sin(pi/5));      % ngu giac deu canh 5
end
goc = pi/2 + 2*pi*(0:N-1)'/N;           % dinh 1 o tren cung
Q = Rn*[cos(goc), sin(goc)];

A = zeros(N);  B = zeros(N);
for e = 1:size(E,1)
    i = E(e,1);  j = E(e,2);
    A(i,j) = 1;  A(j,i) = 1;
    B(i,j) = norm(Q(i,:) - Q(j,:));  B(j,i) = B(i,j);
end
p = struct('N',N, 'E',E, 'Q',Q, 'A',A, 'B',B, 'L',diag(sum(A,2)) - A, 'k',1);
end
