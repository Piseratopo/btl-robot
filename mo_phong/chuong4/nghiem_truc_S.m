function Q = nghiem_truc_S(t6, e, T06, p)
%NGHIEM_TRUC_S  Nghiem khi P nam tren truc S (p1 = 0) tai theta6 = t6.
%  theta2, theta3 xac dinh duoc nhung theta1 khong tinh duoc tu P.
%  theta1 lay tu z3.z4 = cos(alpha4): a*cos(theta1) + b*sin(theta1) = c
%  Neu a = b = c = 0 thi theta1 tuy y, chon theta1 = 0.

[~, q] = khop_theo_theta6(t6, e, T06, p, 0);
t23 = q(2) + q(3);
z4 = sin(p.alpha(5))*(T06(1:3, 1)*sin(t6) + T06(1:3, 2)*cos(t6)) + cos(p.alpha(5))*T06(1:3, 3);
a = sin(t23)*z4(1);
b = sin(t23)*z4(2);
c = cos(p.alpha(4)) + cos(t23)*z4(3);
R = hypot(a, b);
if R < 1e-9
    t1 = 0;
    if abs(c) > 1e-9
        t1 = [];
    end
elseif abs(c) > R*(1 + 1e-12)
    t1 = [];
else
    d = acos(min(max(c/R, -1), 1));
    t1 = atan2(b, a) + [d, -d];
end
Q = zeros(0, 6);
for t = t1
    [~, q] = khop_theo_theta6(t6, e, T06, p, t);
    Q(end+1, :) = q.';
end
end
