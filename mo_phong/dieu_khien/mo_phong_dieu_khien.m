function KQ = mo_phong_dieu_khien(cac_th)
%MO_PHONG_DIEU_KHIEN  Dieu khien MPX2600 bam quy dao bac 3 tu A den B (2 s) roi giu tai B den 3 s, tai 15 kg
%  Truong hop 1: dieu khien tren co so mo hinh, mo hinh dung, moi khop lech ban dau 1 do
%  Truong hop 2: nhu 1, khong lech ban dau, bo dieu khien dung H, V, G nho hon thuc te 10 %
%  mo_phong_dieu_khien        chay ca hai truong hop, in bang, ve do thi
%  KQ = mo_phong_dieu_khien(n)  chi chay truong hop n;  KQ{n}: [t (s), E (do), M (N.m)], moi hang mot thoi diem
%  Luat dieu khien (E = Qd - Q):
%    M = H*(ddQd + KD*dE + KP*E) + V + G,   KP = w^2,   KD = 2*w  (nghiem kep)
%  Gia dinh: momen dong co khong bi chan, bo qua ma sat, quan tinh roto va thoi gian lay mau;
%  khoi luong, quan tinh la so uoc luong (thong_so_dong_luc.m).

if nargin < 1, cac_th = 1:2; end
goc = fileparts(fileparts(mfilename('fullpath')));
for c = [2 5 6]
    addpath(fullfile(goc, sprintf('chuong%d', c)));
end
p = thong_so_dong_luc(15);
A = [0 90 0 90 0 0]*pi/180;
B = [30 60 45 30 60 45]*pi/180;
tf = 2;  T = 3;  w = 20;  h = 0.005;           % s, s, rad/s, s
lech = [1 0]*pi/180;                           % lech ban dau cua moi khop
k = [1 0.9];                                   % he so mo hinh trong bo dieu khien

KQ = cell(1, 2);
fprintf('TH  Khop  |e|max (do)  |e| tai 3 s (do)  |M|max (N.m)\n');
for n = cac_th
    f = @(t, x) he_kin(t, x, A, B, tf, w, k(n), p);
    N = round(T/h);
    x = [A.' - lech(n); zeros(6, 1)];
    R = zeros(N + 1, 13);
    for i = 0:N                                % Runge-Kutta bac 4
        t = i*h;
        [k1, E, M] = f(t, x);
        R(i + 1, :) = [t, E.'*180/pi, M.'];
        k2 = f(t + h/2, x + h/2*k1);
        k3 = f(t + h/2, x + h/2*k2);
        k4 = f(t + h - 1e-12, x + h*k3);       % gia toc dat nhay ve 0 tai tf
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    KQ{n} = R;
    for j = 1:6
        fprintf('%2d  %4d  %11.4f  %16.4f  %12.2f\n', n, j, max(abs(R(:, 1 + j))), abs(R(end, 1 + j)), max(abs(R(:, 7 + j))));
    end
end
if nargout > 0, return, end

% Ghi so lieu cho kiem_tra_dieu_khien.py: truong hop, t (s), e1..e6 (do), M1..M6 (N.m)
if nargin < 1
    fid = fopen(fullfile(fileparts(goc), 'kiem_tra', 'dieu_khien', 'ket_qua_dieu_khien.csv'), 'w');
    for n = 1:2
        fprintf(fid, ['%d' repmat(',%.10g', 1, 13) '\n'], [n*ones(size(KQ{n}, 1), 1), KQ{n}].');
    end
    fclose(fid);
end

figure(1);  clf;
for n = cac_th
    subplot(2, 1, n);
    plot(KQ{n}(:, 1), KQ{n}(:, 2:7), 'LineWidth', 1.2);
    grid on;
    xlabel('t (s)');  ylabel('e (do)');
    title(sprintf('Truong hop %d', n));
end
legend('1', '2', '3', '4', '5', '6');
clear KQ                                       % khong in KQ ra man hinh
end

function [dx, E, M] = he_kin(t, x, A, B, tf, w, k, p)
[qd, dqd, ddqd] = quy_dao_bac3(min(t, tf), A, B, tf);
if t >= tf, dqd = 0*dqd;  ddqd = 0*ddqd; end
E = qd.' - x(1:6);
dE = dqd.' - x(7:12);
[~, H, V, G] = dong_luc_hoc(x(1:6).', x(7:12).', zeros(1, 6), p);
M = k*(H*(ddqd.' + 2*w*dE + w^2*E) + V + G);
dx = [x(7:12); H\(M - V - G)];                 % dong luc hoc thuan
end
