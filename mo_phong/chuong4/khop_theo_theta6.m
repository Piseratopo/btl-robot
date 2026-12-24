function [f, q, p1] = ...
    khop_theo_theta6(t6, e, T06, p, t1)
%KHOP_THEO_THETA6  theta1..5 khi biet theta6
%  Dau vao:
%    t6  : cac gia tri theta6 (rad), 1xm
%    e   : dau cua cos(theta3), +1 hoac -1
%    T06 : ma tran 4x4 cho truoc (m)
%    p   : thong so, tu thong_so_mpx2600
%    t1  : theta1 cho truoc (bo trong: tu tinh)
%  Dau ra:
%    f   : ve trai phuong trinh cua theta6,
%          NaN neu diem P ngoai tam voi
%    q   : 6xm, cac goc khop (rad)
%    p1  : khoang cach tu P den truc S (m)

n = T06(1:3, 1);  o = T06(1:3, 2);
a = T06(1:3, 3);  pE = T06(1:3, 4);
ca4 = cos(p.alpha(4));  sa4 = sin(p.alpha(4));
ca5 = cos(p.alpha(5));  sa5 = sin(p.alpha(5));
s6 = sin(t6);  c6 = cos(t6);
m1 = ones(size(t6));

% Truc z4 va diem P theo theta6
z4 = sa5*(n*s6 + o*c6) + ca5*a*m1;
P = (pE - p.d6*a)*m1 - p.d5*z4;

% theta1
p1 = hypot(P(1,:), P(2,:));
if nargin < 5
    t1 = atan2(P(2,:), P(1,:));
end
c1 = cos(t1);  s1 = sin(t1);

% theta3, theta2
p2 = P(3,:) - p.d1;
b = (p1.^2 + p2.^2 - p.a2^2 - p.d4^2) ...
    /(2*p.a2*p.d4);
ngoai = abs(b) > 1 + 1e-12;
b = min(max(b, -1), 1);
c3 = e*sqrt(1 - b.^2);
c3(1 - b.^2 < 1e-14) = 0;      % tay duoi thang
t3 = atan2(b, c3);
A = p.a2 + p.d4*b;
B = p.d4*c3;
t2 = atan2(A.*p2 + B.*p1, A.*p1 - B.*p2);
s23 = sin(t2 + t3);  c23 = cos(t2 + t3);

% Phuong trinh cua theta6: z3.z4 = cos(alpha4)
h = c1.*z4(1,:) + s1.*z4(2,:);
f = s23.*h - c23.*z4(3,:) - ca4;
f(ngoai) = NaN;

% theta4: cot 3 cua A4
t4 = atan2((c23.*h + s23.*z4(3,:))/sa4, ...
    -(s1.*z4(1,:) - c1.*z4(2,:))/sa4);
c4 = cos(t4);  s4 = sin(t4);

% theta5: cot 1 cua A5, x5: truc x he {5}
x5 = n*c6 - o*s6;
h = c1.*x5(1,:) + s1.*x5(2,:);
kx = c23.*h + s23.*x5(3,:);
ky = s1.*x5(1,:) - c1.*x5(2,:);
kz = s23.*h - c23.*x5(3,:);
t5 = atan2(ca4*(c4.*ky - s4.*kx) + sa4*kz, ...
    c4.*kx + s4.*ky);
q = [t1.*m1; t2; t3; t4; t5; t6];
end
