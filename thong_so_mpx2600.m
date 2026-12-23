function p = thong_so_mpx2600()
%THONG_SO_MPX2600  Thong so D-H va gioi han khop cua robot Yaskawa MPX2600.
%   Don vi: met, radian. D-H chuan: Rot_z(theta)*Trans_z(d)*Trans_x(a)*Rot_x(alpha)
%   Nguon: [M] = Instructions HW1484370, [D] = datasheet DS-885 (so trang cua file PDF)

p.d1 = 0.600;                    % mat de -> truc L        [M] tr.64, Fig. 5-3
p.a2 = 1.000;                    % truc L -> truc U        [M] tr.64, Fig. 5-3
p.d4 = 1.000;                    % truc U -> diem P (R-B)  [M] tr.64, Fig. 5-3
nghieng = 60*pi/180;             % goc truc B - truc R: do View A, khong co so cua hang
p.d5 = 0.0987/sin(nghieng);      % diem P -> giao B-T;     98,7 mm: [D] tr.2, View A
p.d6 = 0.180 - p.d5*cos(nghieng);% giao B-T -> mat bich;   180 mm:  [M] tr.64, Fig. 5-3

% Bang D-H (theta la bien khop)
p.d     = [p.d1, 0,    0,    p.d4,     p.d5,    p.d6];
p.a     = [0,    p.a2, 0,    0,        0,       0];
p.alpha = [pi/2, 0,    pi/2, -nghieng, nghieng, 0];

p.theta0 = [0, 90, 0, 90, 0, 0]*pi/180;     % tu the tham chieu tren ban ve cua hang

% Gioi han khop: [M] tr.61, Table 5-1; L = 90 do - theta2, U = theta3.
% R, B, T: +-720 do, ap thang cho theta4..theta6 (chua doi chieu diem 0 cua hang).
p.theta_max = [150, 155, 150, 720, 720, 720]*pi/180;
p.theta_min = @(theta) [[-150, -40]*pi/180, u_min(pi/2 - theta(2)), ...
    [-720, -720, -720]*pi/180];
end

function U = u_min(L)
% Gioi han duoi cua truc U theo goc truc L: noi thang ba dinh doc tu [M] tr.64, Fig. 5-3
Lk = [-65,  30, 130]*pi/180;
Uk = [-65, -59,   0]*pi/180;
U = interp1(Lk, Uk, min(max(L, Lk(1)), Lk(3)));
end
