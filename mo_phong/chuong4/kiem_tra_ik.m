function kiem_tra_ik(so_tu_the)
%KIEM_TRA_IK  Kiem chung dong_hoc_nguoc.m (Chuong 4, robot MPX2600).
%   1) Tu the ngau nhien trong gioi han khop (mac dinh 1000): the moi nghiem vao dong
%      hoc thuan, tu the ban dau phai nam trong tap nghiem, va so nghiem khong duoc it hon
%      so nghiem cua cach giai thu hai (da thuc bac 10 cua tan(theta6/2))
%   2) 100 tu the tay gan duoi thang (theta3 cach 90 do tu 0.001 den 1 do), kiem nhu tren
%   3) Cac tu the dac biet: tham chieu, tay duoi thang, P tren truc S va gan truc S,
%      truc T trung truc S (vo so nghiem)
%   4) Vi tri ngoai tam voi: khong co nghiem
%   Don vi: met, radian.

if nargin < 1
    so_tu_the = 1000;
end
% thong_so_mpx2600.m va dong_hoc_thuan.m nam o thu muc chuong2
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'chuong2'));
p = thong_so_mpx2600();
fprintf('=== KIEM TRA DONG HOC NGUOC ROBOT YASKAWA MPX2600 ===\n');

rng(2600);
n = 0; sai_T = 0; sai_q = 0; dem = zeros(1, 40); chon = 0; thieu = 0;
while n < so_tu_the
    q0 = -p.theta_max + 2*p.theta_max.*rand(1, 6);
    if any(q0 < p.theta_min(q0))
        continue
    end
    n = n + 1;
    [Q, eT, eq, th] = mot_tu_the(q0, p);
    thieu = thieu + th;
    sai_T = max(sai_T, eT);
    sai_q = max(sai_q, eq);
    dem(size(Q, 1)) = dem(size(Q, 1)) + 1;
    chon = max(chon, max(abs(chon_nghiem(Q, q0, p) - q0)));
end
fprintf('%d tu the ngau nhien:\n', n);
bao('0T6 khi the lai moi nghiem', sai_T < 1e-10, sai_T);
bao('Tu the ban dau co trong tap nghiem (rad)', sai_q < 1e-8, sai_q);
bao('So tu the co it nghiem hon cach giai bang da thuc', thieu == 0, thieu);
bao('chon_nghiem tra ve tu the hien tai (rad)', chon < 1e-8, chon);
for k = find(dem)
    fprintf('      %2d nghiem: %d tu the\n', k, dem(k));
end

n = 0; sai_T = 0; sai_q = 0; thieu = 0;
while n < 100
    q0 = -p.theta_max + 2*p.theta_max.*rand(1, 6);
    q0(3) = pi/2 + sign(rand - 0.5)*10^(-3*rand)*pi/180;
    if any(q0 < p.theta_min(q0))
        continue
    end
    n = n + 1;
    [~, eT, eq, th] = mot_tu_the(q0, p);
    sai_T = max(sai_T, eT);
    sai_q = max(sai_q, eq);
    thieu = thieu + th;
end
fprintf('%d tu the tay gan duoi thang:\n', n);
bao('0T6 khi the lai moi nghiem', sai_T < 1e-9, sai_T);
bao('Tu the ban dau co trong tap nghiem (rad)', sai_q < 1e-8, sai_q);
bao('So tu the co it nghiem hon cach giai bang da thuc', thieu == 0, thieu);

fprintf('Tu the dac biet (do):\n');
L = [0,  90,   0,   90,   0,  0;               % tham chieu, nghiem kep
     0,   0,  90,   90,   0,  0;               % tay duoi thang nam ngang
     0,  90,  90,   90,   0,  0;               % tay duoi thang dung, P tren truc S
     0, 155, 115,   90,   0,  0;
     0, -40,  40,   90,   0,  0;
     0,  90,   0,   90, 180,  0;
    20,  60, 150,   40,  50, 60;               % P tren truc S
    20,  60, 149.999, 40, 50, 60;              % P sat truc S
  -146.459457, 40.142757, 90.3, 15.541535, 114.797792, 154.66922];  % hai nghiem sat bien
for i = 1:size(L, 1)
    [Q, eT, eq] = mot_tu_the(L(i, :)*pi/180, p);
    bao(sprintf('%s: %d nghiem', mat2str(L(i, :)), size(Q, 1)), eT < 1e-10 && eq < 1e-6, max(eT, eq));
    kc = inf;
    for j = 2:size(Q, 1)
        d = Q(1:j-1, :) - ones(j-1, 1)*Q(j, :);
        kc = min(kc, min(max(abs(mod(d + pi, 2*pi) - pi), [], 2)));
    end
    if kc < 1e-3
        error('Hai nghiem gan nhu trung nhau: cach %.1e rad', kc);
    end
end

% Truc T trung truc S: theta2 + theta3 = 180 do, theta4 = 270 do, tim theta2 de E tren truc S
q_S = @(t) [0, t, pi - t, 1.5*pi, 0, 0];
t = fzero(@(t) [1, 0, 0, 0]*dong_hoc_thuan(q_S(t), p)*[0; 0; 0; 1], [1.3, 1.55]);
T = dong_hoc_thuan(q_S(t), p);
Q = dong_hoc_nguoc(T, p);
e = 0;
for i = 1:size(Q, 1)
    e = max(e, max(max(abs(dong_hoc_thuan(Q(i, :), p) - T))));
end
bao(sprintf('truc T trung truc S, z = %.3f mm: %d nghiem dai dien', 1000*T(3, 4), size(Q, 1)), ...
    size(Q, 1) == 2 && e < 1e-10, e);

Q = dong_hoc_nguoc([eye(3), [3; 0; 0.6]; 0, 0, 0, 1], p);
bao('x = 3 m, ngoai tam voi: khong co nghiem', isempty(Q), size(Q, 1));
end

function [Q, eT, eq, thieu] = mot_tu_the(q0, p)
T = dong_hoc_thuan(q0, p);
Q = dong_hoc_nguoc(T, p);
eT = 0;
eq = inf;
for i = 1:size(Q, 1)
    eT = max(eT, max(max(abs(dong_hoc_thuan(Q(i, :), p) - T))));
    eq = min(eq, max(abs(mod(Q(i, :) - q0 + pi, 2*pi) - pi)));
end
thieu = size(Q, 1) < 2*so_nghiem_da_thuc(T, p);
end

function k = so_nghiem_da_thuc(T, p)
% So nghiem theta6 theo cach thu hai. Vi a2 = d4 = 1 m, binh phuong f(theta6) = 0 de khu can duoc
%   |C|^2*r2*(z4.P/2 - 1/2)^2 = (1 - r2/4)*(r2*z4z - Pz*(z4.P))^2,  |C|^2 = Px^2 + Py^2, r2 = |P|^2
% (P tinh tu O1), la da thuc luong giac bac 5 cua theta6. He so lay bang fft, w = exp(1i*theta6).
% Nghiem thuc co |w| = 1; moi nghiem ung voi hai bo goc khop (theta1 va theta1 + 180 do).
M = 32;
t = 2*pi*(0:M-1)/M;
z4 = sin(p.alpha(5))*(T(1:3, 1)*sin(t) + T(1:3, 2)*cos(t)) + cos(p.alpha(5))*T(1:3, 3)*ones(1, M);
P = (T(1:3, 4) - p.d6*T(1:3, 3) - [0; 0; p.d1])*ones(1, M) - p.d5*z4;
r2 = sum(P.^2, 1);
Pz4 = sum(P.*z4, 1);
c = fft((Pz4/2 - 0.5).^2.*(r2 - P(3, :).^2).*r2 - (1 - r2/4).*(r2.*z4(3, :) - P(3, :).*Pz4).^2)/M;
w = roots([c(6:-1:1), c(M:-1:M-4)]);
k = sum(abs(abs(w) - 1) < 1e-6);
end

function bao(ten, dat, sai)
kq = {'KHONG DAT', 'DAT'};
fprintf('[%s] %s: lon nhat %.1e\n', kq{dat + 1}, ten, sai);
if ~dat
    error('Kiem tra khong dat: %s', ten);
end
end
