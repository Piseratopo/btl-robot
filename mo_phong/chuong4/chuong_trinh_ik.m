function chuong_trinh_ik(X)
%CHUONG_TRINH_IK  Nhap vi tri, huong cua mat bich, tinh cac goc khop cua robot MPX2600.
%   chuong_trinh_ik                          nhap tu ban phim, tinh nhieu lan
%   chuong_trinh_ik([1180 0 1501.3 90 0 90]) tinh mot lan
%   X = [x y z Phix Phiy Phiz] (mm, do), huong: Rot(z,Phiz)*Rot(y,Phiy)*Rot(x,Phix)

% thong_so_mpx2600.m va dong_hoc_thuan.m nam o thu muc chuong2
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'chuong2'));
p = thong_so_mpx2600();
if nargin > 0
    if ~hop_le(X)
        error('Can dung 6 so thuc huu han: x y z (mm), Phix Phiy Phiz (do).');
    end
    tinh_va_hien_thi(X(:).', p);
    return
end

fprintf('=== DONG HOC NGUOC ROBOT YASKAWA MPX2600 ===\n');
fprintf('Nhap x y z (mm) va Phix Phiy Phiz (do), cach nhau bang dau cach, dau thap phan la dau cham.\n');
fprintf('q: thoat.\n');
while true
    s = strtrim(input('x y z Phix Phiy Phiz = ', 's'));
    if strcmpi(s, 'q')
        break
    end
    X = str2double(strsplit(strtrim(regexprep(s, '[\[\],;\s]+', ' ')), ' '));
    if hop_le(X)
        tinh_va_hien_thi(X, p);
    else
        fprintf('Du lieu khong hop le: can dung 6 so.\n');
    end
end
end

function ok = hop_le(v)
ok = isnumeric(v) && isreal(v) && numel(v) == 6 && all(isfinite(v(:)));
end

function tinh_va_hien_thi(X, p)
% 1) Ma tran 0T6
g = X(4:6)*pi/180;                             % do -> rad
Rx = [1, 0, 0; 0, cos(g(1)), -sin(g(1)); 0, sin(g(1)), cos(g(1))];
Ry = [cos(g(2)), 0, sin(g(2)); 0, 1, 0; -sin(g(2)), 0, cos(g(2))];
Rz = [cos(g(3)), -sin(g(3)), 0; sin(g(3)), cos(g(3)), 0; 0, 0, 1];
T06 = [Rz*Ry*Rx, X(1:3).'/1000; 0, 0, 0, 1];   % mm -> m
M = T06;
M(1:3, 4) = 1000*M(1:3, 4);
M(abs(M) < 5e-5) = 0;
fprintf('\nMa tran 0T6 (vi tri tinh bang mm):\n');
fprintf('  %9.4f %9.4f %9.4f  %10.3f\n', M.');

% 2) Giai va loc theo gioi han khop
[Q, tS] = dong_hoc_nguoc(T06, p);
if ~isempty(tS)
    fprintf('CANH BAO: co nghiem lam diem P nam tren truc S, theta1 co the co vo so gia tri.\n');
end
if isempty(Q)
    fprintf('KHONG CO NGHIEM: robot khong dat duoc vi tri, huong nay.\n\n');
    return
end
if max(abs([T06(1:2, 3); T06(1:2, 4)])) < 1e-9
    fprintf('CANH BAO: truc T trung truc S, theta1 va theta6 co vo so gia tri, chon theta6 = 0.\n');
end
[q, dat] = chon_nghiem(Q, p.theta0, p);
fprintf('\n%d nghiem (do), sai so la do lech lon nhat khi the lai dong hoc thuan (m):\n', size(Q, 1));
fprintf(' STT   theta1   theta2   theta3   theta4   theta5   theta6  Gioi han  Sai so\n');
kq = {'ngoai', 'dat'};
for i = 1:size(Q, 1)
    e = max(max(abs(dong_hoc_thuan(Q(i, :), p) - T06)));
    fprintf('%3d  %s  %-8s  %.0e\n', i, dong_goc(Q(i, :)), kq{dat(i) + 1}, e);
end

% 3) Nghiem gan tu the tham chieu nhat
if isempty(q)
    fprintf('Khong co nghiem nao trong gioi han khop.\n\n');
else
    fprintf('Chon nghiem gan tu the tham chieu nhat:\n     %s\n\n', dong_goc(q));
end
end

function s = dong_goc(q)
q = q*180/pi;
q(abs(q) < 5e-3) = 0;                          % tranh in -0
s = strtrim(sprintf(' %8.2f', q));
s = [repmat(' ', 1, 53 - numel(s)), s];
end
