function p = thong_so_dong_luc(m_tai)
%THONG_SO_DONG_LUC  Khoi luong, trong tam,
%  quan tinh cac khau cua MPX2600 (uoc luong)
%  m_tai: tai dat tai tam mat bich (kg)
%  Goc: KUKA KR 20 R3100, quy doi theo ti le

p = thong_so_mpx2600();
p.g = 9.81;                         % m/s^2

% KR 20 R3100: khoi luong (kg), chieu dai (m),
% khoang cach trong tam (m), quan tinh quanh
% truc doc va truc ngang (kg.m^2)
mK = [172.735 131.16 109.122 ...
    8.127 5.671 0.83];
LK = [0.575 1.290 1.635 0.153 0.153 0.153];
lK = [0.1036 0.4824 0.2885 ...
    0.1212 0.0374 0.026];
Id = [6.378 2.129 1.455 0.0153 0.0227 0.00043];
In = [7.631 34.544 21.197 ...
    0.1020 0.0262 0.00039];

% Quy doi theo tong 485 kg, [M] tr.61, va
% chieu dai cua MPX2600
L  = [p.d1, p.a2, p.d4, 0.18, 0.18, 0.18];
km = 485/538.665;
kL = L./LK;
p.m = km*mK;
l  = kL.*lK;
Id = km*kL.^2.*Id;
In = km*kL.^2.*In;

% Truc doc u va trong tam rc trong he {i}
s4 = sin(p.alpha(4));  c4 = cos(p.alpha(4));
s5 = sin(p.alpha(5));  c5 = cos(p.alpha(5));
u = [0 1 0; 1 0 0; 0 0 1; ...
    0 s4 c4; 0 s5 c5; 0 0 1].';
r = [-l(1), l(2) - p.a2, l(3), ...
    -l(4), l(5) - p.d5, -l(6)];
p.rc = zeros(3, 6);
p.I = zeros(3, 3, 6);
for i = 1:6
    p.rc(:,i) = r(i)*u(:,i);
    uu = u(:,i)*u(:,i).';
    p.I(:,:,i) = In(i)*(eye(3) - uu) + Id(i)*uu;
end

% Gop tai (chat diem tai goc he {6}) vao khau 6
m6 = p.m(6);
c = p.rc(:,6);
p.m(6) = m6 + m_tai;
p.rc(:,6) = m6*c/p.m(6);
p.I(:,:,6) = p.I(:,:,6) ...
    + m6*m_tai/p.m(6) ...
    *(c.'*c*eye(3) - c*c.');
end
