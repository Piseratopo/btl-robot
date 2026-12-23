function kiem_tra_jacoby()
%KIEM_TRA_JACOBY  Kiem chung ma_tran_jacoby.m (Chuong 3, robot MPX2600).
%   1000 tu the ngau nhien trong gioi han khop:
%   1) J_H tinh theo iT6 so voi cong thuc rut gon cua bao cao
%   2) J so voi dao ham so cua dong hoc thuan (dong_hoc_thuan.m)
%   3) det(J) so voi det(J_H) va cong thuc rut gon
%   Sau do kiem tra tu the tham chieu la tu the ky di.
%   Don vi: met, radian.

p = thong_so_mpx2600();
fprintf('=== KIEM TRA MA TRAN JACOBY ROBOT YASKAWA MPX2600 ===\n');

rng(2600);
n = 0; sai_T = 0; sai_JH = 0; sai_J = 0; sai_D = 0; sai_DH = 0;
while n < 1000
    theta = -p.theta_max + 2*p.theta_max.*rand(1, 6);
    if any(theta < p.theta_min(theta))
        continue
    end
    n = n + 1;
    [J, JH, T06] = ma_tran_jacoby(theta, p);
    [JH_ct, D_ct] = jacoby_giai_tich(theta, p);
    sai_T = max(sai_T, max(max(abs(T06 - dong_hoc_thuan(theta, p)))));
    sai_JH = max(sai_JH, max(max(abs(JH - JH_ct))));
    sai_J = max(sai_J, max(max(abs(J - dao_ham_so(theta, p)))));
    sai_D = max(sai_D, abs(det(J) - D_ct));
    sai_DH = max(sai_DH, abs(det(J) - det(JH)));
end
bao('0T6 so voi dong_hoc_thuan', sai_T < 1e-12, sai_T);
bao('J_H so voi cong thuc rut gon', sai_JH < 1e-12, sai_JH);
bao('J so voi dao ham so', sai_J < 1e-8, sai_J);
bao('det(J) so voi cong thuc rut gon', sai_D < 1e-12, sai_D);
bao('det(J) so voi det(J_H)', sai_DH < 1e-12, sai_DH);

D0 = abs(det(ma_tran_jacoby(p.theta0, p)));
bao('Tu the tham chieu ky di, |det(J)|', D0 < 1e-12, D0);
end

function J = dao_ham_so(theta, p)
% Sai phan trung tam: cot i = [dp/dtheta_i; vecto cua (dR/dtheta_i)*R.']
h = 1e-5;                                      % rad
J = zeros(6, 6);
T = dong_hoc_thuan(theta, p);
for i = 1:6
    dt = zeros(1, 6);
    dt(i) = h;
    dT = (dong_hoc_thuan(theta + dt, p) - dong_hoc_thuan(theta - dt, p))/(2*h);
    W = dT(1:3, 1:3)*T(1:3, 1:3).';
    J(:, i) = [dT(1:3, 4); W(3, 2); W(1, 3); W(2, 1)];
end
end

function bao(ten, dat, sai)
kq = {'KHONG DAT', 'DAT'};
fprintf('[%s] %s: lon nhat %.1e\n', kq{dat + 1}, ten, sai);
if ~dat
    error('Kiem tra khong dat: %s', ten);
end
end
