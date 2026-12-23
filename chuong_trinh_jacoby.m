function chuong_trinh_jacoby(theta_do)
%CHUONG_TRINH_JACOBY  Nhap goc khop, tinh va hien thi J_H, J, det(J) cua robot MPX2600.
%   chuong_trinh_jacoby                      nhap goc tu ban phim, tinh nhieu lan
%   chuong_trinh_jacoby([30 60 45 30 60 45]) tinh mot tu the (do)

p = thong_so_mpx2600();
if nargin > 0
    if ~hop_le(theta_do)
        error('Can dung 6 goc khop la so thuc huu han (do).');
    end
    tinh_va_hien_thi(theta_do(:).', p);
    return
end

fprintf('=== MA TRAN JACOBY ROBOT YASKAWA MPX2600 ===\n');
fprintf('Nhap 6 goc khop theta1..theta6 (do), cach nhau bang dau cach, dau thap phan la dau cham.\n');
fprintf('Enter: tu the tham chieu [0 90 0 90 0 0].  q: thoat.\n');
while true
    s = strtrim(input('theta (do) = ', 's'));
    if strcmpi(s, 'q')
        break
    end
    if isempty(s)
        theta_do = p.theta0*180/pi;
    else
        theta_do = str2double(strsplit(strtrim(regexprep(s, '[\[\],;\s]+', ' ')), ' '));
    end
    if hop_le(theta_do)
        tinh_va_hien_thi(theta_do, p);
    else
        fprintf('Du lieu khong hop le: can dung 6 so.\n');
    end
end
end

function ok = hop_le(v)
ok = isnumeric(v) && isreal(v) && numel(v) == 6 && all(isfinite(v(:)));
end

function tinh_va_hien_thi(theta_do, p)
theta = theta_do*pi/180;                       % do -> rad
[J, JH] = ma_tran_jacoby(theta, p);

% 1) Gioi han khop
duoi = p.theta_min(theta);
tren = p.theta_max;
ngoai = find(theta < duoi - 1e-9 | theta > tren + 1e-9);
for i = ngoai
    fprintf('CANH BAO: theta%d = %.3f do ngoai gioi han [%.2f; %.2f] do.\n', i, theta_do(i), ...
        duoi(i)*180/pi, tren(i)*180/pi);
end
if isempty(ngoai)
    fprintf('Sau goc khop nam trong gioi han.\n');
end

% 2) Ma tran J_H, J
fprintf('\nMa tran J_H, he {6} (hang 1-3: m/rad, hang 4-6: khong thu nguyen):\n');
in_ma_tran(JH);
fprintf('\nMa tran Jacoby J, he {0} (hang 1-3: m/rad, hang 4-6: khong thu nguyen):\n');
in_ma_tran(J);

% 3) Dinh thuc: bang 0 thi robot o tu the ky di
D = det(J);
if abs(D) < 1e-9
    fprintf('\ndet(J) = 0 (|det| < 1e-9 m^3): TU THE KY DI, hang cua J = %d\n\n', rank(J, 1e-9));
else
    fprintf('\ndet(J) = %.6f m^3: khong ky di\n\n', D);
end
end

function in_ma_tran(M)
M(abs(M) < 5e-5) = 0;                          % bo sai so lam tron, tranh in -0
fprintf('  %9.4f %9.4f %9.4f %9.4f %9.4f %9.4f\n', M.');
end
