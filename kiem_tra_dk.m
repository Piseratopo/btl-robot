function kiem_tra_dk()
%KIEM_TRA_DK  Kiem chung dong_hoc_thuan.m (Chuong 2, robot MPX2600).
%   1) Cac tu the trong bang kiem chung cua bao cao
%   2) Cong thuc giai tich cua bao cao so voi tich ma tran D-H, 1000 tu the ngau nhien

p = thong_so_mpx2600();
fprintf('=== KIEM TRA DONG HOC THUAN ROBOT YASKAWA MPX2600 ===\n');

% theta (do)               P (mm)                 E (mm)
bang = [ ...
   0   90   0  90   0  0    1000.0   0.0  1600.0   1180.0   0.0  1501.3
   0    0  90  90   0  0    2000.0   0.0   600.0   2180.0   0.0   501.3
   0   90  90  90   0  0       0.0   0.0  2600.0     98.7   0.0  2780.0
   0  155 115  90   0  0   -1906.3   0.0  1022.6  -2086.3   0.0  1121.3
   0  -40  40  90   0  0     766.0   0.0 -1042.8    667.3   0.0 -1222.8
   0   90   0  90 180  0    1000.0   0.0  1600.0    995.5   0.0  1394.8
  30   60  45  30  60 45    1269.5 733.0  1724.8   1455.0 661.4  1776.1];
sai_bang = 0;
for i = 1:size(bang, 1)
    [T06, T] = dong_hoc_thuan(bang(i, 1:6)*pi/180, p);
    lech = abs([1000*T(1:3, 4, 5); 1000*T06(1:3, 4)] - bang(i, 7:12).');
    sai_bang = max(sai_bang, max(lech));
end
bao('Bang kiem chung (lech <= 0.051 mm do lam tron)', sai_bang <= 0.051, sai_bang, 'mm');

% Tu the ngau nhien trong gioi han khop
rng(2600);
n = 0; sai_R = 0; sai_E = 0; sai_P = 0;
while n < 1000
    theta = -p.theta_max + 2*p.theta_max.*rand(1, 6);
    if any(theta < p.theta_min(theta))
        continue
    end
    n = n + 1;
    [T06, T] = dong_hoc_thuan(theta, p);
    [R, E, P] = giai_tich(theta, p);
    sai_R = max(sai_R, max(max(abs(R - T06(1:3, 1:3)))));
    sai_E = max(sai_E, 1000*max(abs(E - T06(1:3, 4))));
    sai_P = max(sai_P, 1000*max(abs(P - T(1:3, 4, 5))));
end
bao('Ma tran huong, 1000 tu the', sai_R < 1e-12, sai_R, '');
bao('Vi tri mat bich E, 1000 tu the', sai_E < 1e-9, sai_E, 'mm');
bao('Vi tri diem P, 1000 tu the', sai_P < 1e-9, sai_P, 'mm');
end

function bao(ten, dat, sai, don_vi)
kq = {'KHONG DAT', 'DAT'};
fprintf('[%s] %s: sai so lon nhat %.1e %s\n', kq{dat + 1}, ten, sai, don_vi);
if ~dat
    error('Kiem tra khong dat: %s', ten);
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
