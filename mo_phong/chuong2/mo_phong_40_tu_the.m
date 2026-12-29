function kq = mo_phong_40_tu_the(dau_vao, lap, dt)
%MO_PHONG_40_TU_THE  Kiem tra va mo phong lien tuc N tu the robot MPX2600.
%   Su dung truc tiep thong_so_mpx2600.m va dong_hoc_thuan.m (khong sua code goc).
%   Ben trong dung don vi met, radian; nhap/in va ve dung do, mm.
%
%   Cach dung:
%     mo_phong_40_tu_the                    % 40 tu the mac dinh, chay 1 vong, dt = 0.15 s
%     mo_phong_40_tu_the(40, true)          % lap lien tuc den khi dong cua so hinh
%     mo_phong_40_tu_the(40, true, 0.08)    % lap lien tuc, 0.08 s/tu the
%     mo_phong_40_tu_the(40, false, 0)      % kiem tra nhanh khong cho hoat anh
%     mo_phong_40_tu_the(ds_tu_the, true)   % danh sach M x 6 tu the tu nhap (do)
%
%   Dau ra (tuy chon):
%     kq : struct gom theta_do, P_mm, E_mm, dat_gioi_han, sai_R, sai_E_mm, sai_P_mm

if nargin < 1 || isempty(dau_vao)
    dau_vao = 40;
end
if nargin < 2 || isempty(lap)
    lap = false;
end
if nargin < 3 || isempty(dt)
    dt = 0.15;
end

% Xu ly dau vao: so luong tu the N (>= 2) hoac ma tran M x 6 (do)
if isnumeric(dau_vao) && isreal(dau_vao) && isscalar(dau_vao) && ...
        isfinite(dau_vao) && dau_vao >= 2 && floor(dau_vao) == dau_vao
    ds_do = tao_hanh_trinh(dau_vao);
elseif isnumeric(dau_vao) && isreal(dau_vao) && ismatrix(dau_vao) && ...
        size(dau_vao, 2) == 6 && size(dau_vao, 1) >= 1 && all(isfinite(dau_vao(:)))
    ds_do = dau_vao;
else
    error('dau_vao phai la so nguyen >= 2 hoac ma tran so thuc huu han M x 6 (do).');
end

if ~(islogical(lap) || (isnumeric(lap) && isreal(lap))) || ~isscalar(lap)
    error('lap phai la gia tri logic (true/false).');
end
lap = logical(lap);

if ~isnumeric(dt) || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || dt < 0
    error('dt phai la so thuc huu han >= 0 (giay).');
end

p = thong_so_mpx2600();
N = size(ds_do, 1);

% 1) Tinh toan va kiem chung toan bo N tu the
T_all = zeros(4, 4, 7, N);
P_all = zeros(3, N);
E_all = zeros(3, N);
dat_gh = false(N, 1);
sai_R = 0;
sai_E = 0;
sai_P = 0;

for k = 1:N
    theta = ds_do(k, :)*pi/180;            % do -> rad
    duoi = p.theta_min(theta);
    tren = p.theta_max;
    dat_gh(k) = all(theta >= duoi - 1e-9 & theta <= tren + 1e-9);

    [T06, T] = dong_hoc_thuan(theta, p);
    [R_gt, E_gt, P_gt] = giai_tich(theta, p);

    sai_R = max(sai_R, max(max(abs(R_gt - T06(1:3, 1:3)))));
    sai_E = max(sai_E, 1000*max(abs(E_gt - T06(1:3, 4))));
    sai_P = max(sai_P, 1000*max(abs(P_gt - T(1:3, 4, 5))));

    T_all(:, :, :, k) = T;
    P_all(:, k) = 1000*T(1:3, 4, 5);       % m -> mm
    E_all(:, k) = 1000*T06(1:3, 4);        % m -> mm
end

% In bang tong hop N tu the
fprintf('=== MO PHONG & KIEM TRA %d TU THE ROBOT YASKAWA MPX2600 ===\n', N);
fprintf('%-4s %-38s %-26s %-26s %s\n', ...
    'STT', 'theta1..theta6 (do)', 'P (x, y, z) mm', 'E (x, y, z) mm', 'Gioi han');
nhan_gh = {'NGOAI', 'dat'};
for k = 1:N
    fprintf('%3d  [%5.1f %5.1f %5.1f %5.1f %5.1f %5.1f]  [%7.1f %7.1f %7.1f]  [%7.1f %7.1f %7.1f]  %s\n', ...
        k, ds_do(k, :), P_all(:, k), E_all(:, k), nhan_gh{dat_gh(k) + 1});
end

dat_gt = (sai_R < 1e-12) && (sai_E < 1e-9) && (sai_P < 1e-9);
fprintf('\n--- TOM TAT KIEM CHUNG ---\n');
fprintf('So tu the trong gioi han: %d/%d\n', sum(dat_gh), N);
fprintf('Sai so giai tich vs D-H : max |dR| = %.1e, max |dE| = %.1e mm, max |dP| = %.1e mm\n', ...
    sai_R, sai_E, sai_P);
if dat_gt
    fprintf('[DAT] Tat ca %d tu the khop giua cong thuc giai tich va tich ma tran D-H.\n\n', N);
else
    fprintf('[KHONG DAT] Phat hien sai lech giua giai tich va tich ma tran D-H!\n\n');
    error('Kiem tra giai tich khong dat.');
end

if nargout > 0
    kq = struct( ...
        'theta_do', ds_do, ...
        'P_mm', P_all.', ...
        'E_mm', E_all.', ...
        'dat_gioi_han', dat_gh, ...
        'sai_R', sai_R, ...
        'sai_E_mm', sai_E, ...
        'sai_P_mm', sai_P);
end

% 2) Mo phong 3D muot (cap nhat handle, khong dung clf)
fig = figure('Name', 'Mo phong dong hoc thuan MPX2600', 'NumberTitle', 'off');
ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
xlim(ax, [-2300 2300]);
ylim(ax, [-2300 2300]);
zlim(ax, [-1500 3000]);
axis(ax, 'manual');
view(ax, 35, 20);
xlabel(ax, 'x_0 (mm)');
ylabel(ax, 'y_0 (mm)');
zlabel(ax, 'z_0 (mm)');

% He toa do goc {0} co dinh (dai 300 mm)
mau = {'r', [0 0.55 0], 'b'};
for j = 1:3
    d0 = 300*T_all(1:3, j, 1, 1);
    plot3(ax, [0 d0(1)], [0 d0(2)], [0 d0(3)], 'Color', mau{j}, 'LineWidth', 2);
end

% Khoi tao cac doi tuong do hoa cap nhat dong
O1 = 1000*reshape(T_all(1:3, 4, :, 1), 3, 7);
h_vet_P = plot3(ax, P_all(1, 1), P_all(2, 1), P_all(3, 1), '--', ...
    'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
h_vet_E = plot3(ax, E_all(1, 1), E_all(2, 1), E_all(3, 1), '-', ...
    'Color', [0.85 0.33 0.1], 'LineWidth', 1.5);
h_robot = plot3(ax, O1(1, :), O1(2, :), O1(3, :), '-o', ...
    'Color', [0.2 0.2 0.2], 'LineWidth', 3, 'MarkerSize', 5, 'MarkerFaceColor', 'w');

h_truc6 = gobjects(3, 1);
for j = 1:3
    d6 = O1(:, 7) + 300*T_all(1:3, j, 7, 1);
    h_truc6(j) = plot3(ax, [O1(1, 7) d6(1)], [O1(2, 7) d6(2)], [O1(3, 7) d6(3)], ...
        'Color', mau{j}, 'LineWidth', 2);
end
h_txt_P = text(ax, O1(1, 5), O1(2, 5), O1(3, 5) + 130, 'P');
h_txt_E = text(ax, O1(1, 7), O1(2, 7), O1(3, 7) - 130, 'E');
h_title = title(ax, '');
legend(ax, [h_vet_P, h_vet_E], {'Quy dao P (R-B)', 'Quy dao E (mat bich)'}, ...
    'Location', 'northeast');

% Chay hoat anh lien tuc
while isvalid(fig)
    for k = 1:N
        if ~isvalid(fig)
            return
        end
        Tk = T_all(:, :, :, k);
        O = 1000*reshape(Tk(1:3, 4, :), 3, 7);

        set(h_robot, 'XData', O(1, :), 'YData', O(2, :), 'ZData', O(3, :));
        set(h_vet_P, 'XData', P_all(1, 1:k), 'YData', P_all(2, 1:k), 'ZData', P_all(3, 1:k));
        set(h_vet_E, 'XData', E_all(1, 1:k), 'YData', E_all(2, 1:k), 'ZData', E_all(3, 1:k));
        for j = 1:3
            d6 = O(:, 7) + 300*Tk(1:3, j, 7);
            set(h_truc6(j), 'XData', [O(1, 7) d6(1)], ...
                'YData', [O(2, 7) d6(2)], 'ZData', [O(3, 7) d6(3)]);
        end
        set(h_txt_P, 'Position', [O(1, 5), O(2, 5), O(3, 5) + 130]);
        set(h_txt_E, 'Position', [O(1, 7), O(2, 7), O(3, 7) - 130]);

        tieu_de = sprintf('Tu the %d/%d | \\theta = [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f] (do)', ...
            k, N, ds_do(k, :));
        if ~dat_gh(k)
            tieu_de = [tieu_de, ' (NGOAI GIOI HAN)']; %#ok<AGROW>
        end
        set(h_title, 'String', tieu_de);

        drawnow;
        if dt > 0
            pause(dt);
        end
    end
    if ~lap
        break
    end
end
end

function ds_do = tao_hanh_trinh(N)
% Di qua du 7 tu the trong Bang 2.3 (chapter2.tex) roi quay ve tu the tham chieu
moc = [ ...
    0   90    0  90    0   0;   % 1. Tu the tham chieu
   30   60   45  30   60  45;   % 2. Tu the tong quat
    0    0   90  90    0   0;   % 3. Tam voi ngang cuc dai
    0   90   90  90    0   0;   % 4. Tam voi cao cuc dai
    0  155  115  90    0   0;   % 5. Tam voi lui cuc dai
    0  -40   40  90    0   0;   % 6. Tam voi sau cuc dai
    0   90    0  90  180   0;   % 7. Gap co tay theta5 = 180 do
    0   90    0  90    0   0];  % 8. Quay ve tu the tham chieu

if N == 40
    buoc = [5, 6, 6, 6, 6, 5, 5];   % Tong 39 buoc -> dung 40 tu the; moc o 1, 6, 12, 18, 24, 30, 35, 40
    ds_do = zeros(40, 6);
    idx = 1;
    ds_do(1, :) = moc(1, :);
    for s = 1:numel(buoc)
        m = buoc(s);
        for j = 1:m
            t = j/m;
            idx = idx + 1;
            ds_do(idx, :) = (1 - t)*moc(s, :) + t*moc(s + 1, :);
        end
    end
else
    ds_do = interp1(linspace(0, 1, size(moc, 1)), moc, linspace(0, 1, N));
end
end

function [R, E, P] = giai_tich(q, p)
% Cong thuc giai tich trong Chuong 2 (khong nhan ma tran D-H)
c1 = cos(q(1)); s1 = sin(q(1)); c2 = cos(q(2)); s2 = sin(q(2));
c4 = cos(q(4)); s4 = sin(q(4)); c5 = cos(q(5)); s5 = sin(q(5));
c6 = cos(q(6)); s6 = sin(q(6)); c23 = cos(q(2) + q(3)); s23 = sin(q(2) + q(3));
ca4 = 1/2; sa4 = -sqrt(3)/2; ca5 = 1/2; sa5 = sqrt(3)/2;

% Cac truc x5, y5, z5 trong he {3}
u1 = [c4*c5 - s4*s5*ca4; s4*c5 + c4*s5*ca4; s5*sa4];
k2 = c5*ca4*ca5 - sa4*sa5;
u2 = [-c4*s5*ca5 - s4*k2; -s4*s5*ca5 + c4*k2; c5*sa4*ca5 + ca4*sa5];
k3 = c5*ca4*sa5 + sa4*ca5;
u3 = [c4*s5*sa5 + s4*k3; s4*s5*sa5 - c4*k3; -c5*sa4*sa5 + ca4*ca5];
Rw = [c6*u1 + s6*u2, -s6*u1 + c6*u2, u3];
R = [c1*(Rw(1,:)*c23 + Rw(3,:)*s23) + s1*Rw(2,:);
     s1*(Rw(1,:)*c23 + Rw(3,:)*s23) - c1*Rw(2,:);
     Rw(1,:)*s23 - Rw(3,:)*c23];

Aw = sqrt(3)/2*p.d5 + sqrt(3)/4*p.d6*(1 - c5);
Bw = sqrt(3)/2*p.d6*s5;
Cw = p.d4 + p.d5/2 + p.d6/4*(1 + 3*c5);
r = p.a2*c2 + Cw*s23 + (-s4*Aw + c4*Bw)*c23;
n = c4*Aw + s4*Bw;
E = [c1*r + s1*n; s1*r - c1*n; p.d1 + p.a2*s2 - Cw*c23 + (-s4*Aw + c4*Bw)*s23];
P = [c1*(p.a2*c2 + p.d4*s23); s1*(p.a2*c2 + p.d4*s23); p.d1 + p.a2*s2 - p.d4*c23];
end
