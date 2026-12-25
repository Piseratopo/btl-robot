function kiem_tra_dong_luc()
%KIEM_TRA_DONG_LUC  Kiem chung dong_luc_hoc.m (Chuong 6, robot MPX2600).
%   1) 100 bo (Q, dQ, ddQ) ngau nhien, tai 0..15 kg:
%      momen so voi phuong phap Newton-Euler; H doi xung, xac dinh duong;
%      G so voi dao ham so cua the nang
%   2) Quy dao A -> B: cong cua momen khop so voi do tang the nang (robot dung o hai dau)
%   Don vi: met, radian, kg, N.m.

goc = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(goc, 'chuong2'), fullfile(goc, 'chuong5'));
fprintf('=== KIEM TRA DONG LUC HOC ROBOT YASKAWA MPX2600 ===\n');

rng(2600);
ne = 0; dx = 0; tr = inf; tn = 0;
for n = 1:100
    p = thong_so_dong_luc(15*rand);
    q = -p.theta_max + 2*p.theta_max.*rand(1, 6);
    dq = 4*rand(1, 6) - 2;
    ddq = 6*rand(1, 6) - 3;
    [M, H, ~, G] = dong_luc_hoc(q, dq, ddq, p);
    ne = max(ne, max(abs(M - newton_euler(q, dq, ddq, p))));
    dx = max(dx, max(max(abs(H - H.'))));
    tr = min(tr, min(eig((H + H.')/2)));
    for i = 1:6
        e = zeros(1, 6);
        e(i) = 1e-4;
        tn = max(tn, abs(G(i) - (the_nang(q + e, p) - the_nang(q - e, p))/2e-4));
    end
end
bao('Momen so voi Newton-Euler (N.m)', ne < 1e-5, ne);
bao('H - H^T (kg.m^2)', dx < 1e-12, dx);
bao('Tri rieng nho nhat cua H (kg.m^2) > 0', tr > 0, tr);
bao('G so voi dao ham the nang (N.m)', tn < 1e-5, tn);

p = thong_so_dong_luc(15);
A = [0 90 0 90 0 0]*pi/180;
B = [30 60 45 30 60 45]*pi/180;
tf = 2;
N = 100;                                       % so buoc
t = linspace(0, tf, 2*N + 1);
[q, dq, ddq] = quy_dao_bac3(t, A, B, tf);
M = zeros(2*N + 1, 6);
for k = 1:2*N + 1
    M(k, :) = dong_luc_hoc(q(k, :), dq(k, :), ddq(k, :), p).';
end
% Tich phan Simpson
P = sum(M.*dq, 2);
cong = tf/(6*N)*(P(1) + 4*sum(P(2:2:end)) + 2*sum(P(3:2:end-1)) + P(end));
lech = abs(cong - (the_nang(B, p) - the_nang(A, p)));
bao('Cong cua momen khop so voi do tang the nang (J)', lech < 1e-4, lech);
end

function P = the_nang(q, p)
[~, T] = dong_hoc_thuan(q, p);
P = 0;
for i = 1:6
    c = T(:, :, i+1)*[p.rc(:, i); 1];
    P = P + p.m(i)*p.g*c(3);
end
end

function M = newton_euler(q, dq, ddq, p)
% Truyen van toc, gia toc tu de ra tay; truyen luc, momen tu tay ve de (tat ca trong he {0})
[~, T] = dong_hoc_thuan(q, p);
w = zeros(3, 1);
dw = zeros(3, 1);
ao = [0; 0; p.g];                              % gia toc trong truong dua vao de
F = zeros(3, 6);
N = zeros(3, 6);
C = zeros(3, 6);
for i = 1:6
    z = T(1:3, 3, i);
    dw = dw + z*ddq(i) + cross(w, z*dq(i));
    w = w + z*dq(i);
    r = T(1:3, 4, i+1) - T(1:3, 4, i);
    ao = ao + cross(dw, r) + cross(w, cross(w, r));
    R = T(1:3, 1:3, i+1);
    s = R*p.rc(:, i);
    I = R*p.I(:, :, i)*R.';
    F(:, i) = p.m(i)*(ao + cross(dw, s) + cross(w, cross(w, s)));
    N(:, i) = I*dw + cross(w, I*w);
    C(:, i) = T(1:3, 4, i+1) + s;
end
M = zeros(6, 1);
for i = 1:6
    m = zeros(3, 1);
    for k = i:6
        m = m + N(:, k) + cross(C(:, k) - T(1:3, 4, i), F(:, k));
    end
    M(i) = T(1:3, 3, i).'*m;
end
end

function bao(ten, dat, sai)
kq = {'KHONG DAT', 'DAT'};
fprintf('[%s] %s: %.1e\n', kq{dat + 1}, ten, sai);
if ~dat
    error('Kiem tra khong dat: %s', ten);
end
end
