function [J, JH, T06] = ma_tran_jacoby(theta, p)
%MA_TRAN_JACOBY  Ma tran Jacoby thong qua J_H
%  Dau vao:
%    theta : 6 goc khop (rad)
%    p     : thong so (m, rad), lay tu
%            thong_so_mpx2600
%  Dau ra:
%    J     : ma tran Jacoby 6x6, he {0}
%    JH    : ma tran J_H 6x6, he {6}
%    T06   : ma tran cua he {6} so voi he {0}
%  Hang 1-3: m/rad, hang 4-6: khong thu nguyen

JH = zeros(6, 6);
T = eye(4);                    % 6T6

for i = 5:-1:0
    k = i + 1;                 % khop dang xet

    % Ma tran D-H cua he {k} so voi he {i}
    ct = cos(theta(k));
    st = sin(theta(k));
    ca = cos(p.alpha(k));
    sa = sin(p.alpha(k));
    A = [ct, -st*ca,  st*sa, p.a(k)*ct;
         st,  ct*ca, -ct*sa, p.a(k)*st;
         0,   sa,     ca,    p.d(k);
         0,   0,      0,     1];

    % Buoc 1: iT6 = iT(i+1) * (i+1)T6
    T = A*T;

    % Buoc 2: cot i+1 cua J_H
    n = T(1:3, 1);
    o = T(1:3, 2);
    a = T(1:3, 3);
    d = T(1:3, 4);             % vecto p
    JH(:, k) = [n(2)*d(1) - n(1)*d(2);
                o(2)*d(1) - o(1)*d(2);
                a(2)*d(1) - a(1)*d(2);
                n(3);
                o(3);
                a(3)];
end

% Buoc 3: chuyen J_H tu he {6} ve he {0}
T06 = T;
R = T06(1:3, 1:3);
J = [R, zeros(3); zeros(3), R]*JH;
end
