function chuong_trinh_dk(theta_do)
%CHUONG_TRINH_DK  Nhap goc khop, tinh va hien thi dong hoc thuan robot MPX2600.
%   chuong_trinh_dk                    nhap goc tu ban phim, tinh nhieu lan
%   chuong_trinh_dk([0 90 0 90 0 0])   tinh mot tu the (do)

p = thong_so_mpx2600();
if nargin > 0
    if ~hop_le(theta_do)
        error('Can dung 6 goc khop la so thuc huu han (do).');
    end
    tinh_va_hien_thi(theta_do(:).', p);
    return
end

fprintf('=== DONG HOC THUAN ROBOT YASKAWA MPX2600 ===\n');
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
[T06, T] = dong_hoc_thuan(theta, p);

% 1) Du lieu nhap va gioi han khop
duoi = p.theta_min(theta);
tren = p.theta_max;
dat = theta >= duoi - 1e-9 & theta <= tren + 1e-9;
ghi_chu = {'NGOAI GIOI HAN', 'dat'};
fprintf('\nKhop   theta (do)   Gioi han (do)         Kiem tra\n');
for i = 1:6
    fprintf('  %d   %10.3f   [%8.2f; %7.2f]   %s\n', i, theta_do(i), ...
        duoi(i)*180/pi, tren(i)*180/pi, ghi_chu{dat(i) + 1});
end
fprintf('Goc theo quy uoc cua hang: S = %.3f, L = %.3f, U = %.3f (do)\n', ...
    theta_do(1), 90 - theta_do(2), theta_do(3));
if ~all(dat)
    fprintf('CANH BAO: robot khong dat duoc tu the nay, ket qua chi co y nghia hinh hoc.\n');
end

% 2) Ket qua (m -> mm khi hien thi)
M = T06;
M(1:3, 4) = 1000*M(1:3, 4);
M(abs(M) < 5e-7) = 0;                          % bo sai so lam tron, tranh in -0
P = 1000*T(1:3, 4, 5);
P(abs(P) < 5e-7) = 0;
fprintf('\nMa tran 0T6 (vi tri tinh bang mm):\n');
fprintf('  %9.4f %9.4f %9.4f %11.3f\n', M.');
fprintf('Diem P (R-B)     : x = %.1f, y = %.1f, z = %.1f mm\n', P);
fprintf('Tam mat bich E   : x = %.1f, y = %.1f, z = %.1f mm\n', M(1:3, 4));
fprintf('Huong truc z6 (a): [%.4f; %.4f; %.4f]\n\n', M(1:3, 3));

ve_robot(T, theta_do);
end

function ve_robot(T, theta_do)
O = 1000*reshape(T(1:3, 4, :), 3, 7);          % goc cac he {0}..{6} (mm)
clf;
plot3(O(1, :), O(2, :), O(3, :), '-o', 'Color', [0.2 0.2 0.2], 'LineWidth', 3, ...
    'MarkerSize', 5, 'MarkerFaceColor', 'w');
hold on; grid on; axis equal;
mau = {'r', [0 0.55 0], 'b'};
for h = [1, 7]                                 % ve truc x, y, z cua he {0} va he {6}
    for k = 1:3
        d = O(:, h) + 300*T(1:3, k, h);
        plot3([O(1, h) d(1)], [O(2, h) d(2)], [O(3, h) d(3)], 'Color', mau{k}, 'LineWidth', 2);
    end
end
text(O(1, 5), O(2, 5), O(3, 5) + 130, 'P');
text(O(1, 7), O(2, 7), O(3, 7) - 130, 'E');
xlabel('x_0 (mm)'); ylabel('y_0 (mm)'); zlabel('z_0 (mm)');
title(sprintf('\\theta = [%g, %g, %g, %g, %g, %g] (do)', theta_do));
view(35, 20);
hold off;
drawnow;
end
