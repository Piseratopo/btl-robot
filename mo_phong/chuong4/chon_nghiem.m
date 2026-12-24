function [q, dat] = chon_nghiem(Q, q0, p)
%CHON_NGHIEM  Loc nghiem theo gioi han khop va chon nghiem gan tu the q0 nhat.
%  Q  : kx6 (rad), tu dong_hoc_nguoc;  q0: tu the hien tai, 1x6 (rad)
%  q  : nghiem duoc chon, 1x6 (rad), rong neu khong co nghiem dat
%  dat: kx1, true neu nghiem nam trong gioi han khop
%  theta4..theta6 duoc cong them boi cua 360 do de gan q0 nhat ma van trong +-720 do.

k = size(Q, 1);
dat = false(k, 1);
q = [];
tot = inf;
for i = 1:k
    v = Q(i, :);
    for j = 4:6
        b = v(j) + 2*pi*(-2:2);
        b = b(abs(b) <= p.theta_max(j) + 1e-6);
        [~, m] = min(abs(b - q0(j)));
        v(j) = b(m);
    end
    dat(i) = all(v >= p.theta_min(v) - 1e-6 & v <= p.theta_max + 1e-6);
    if dat(i) && norm(v - q0) < tot
        tot = norm(v - q0);
        q = v;
    end
end
end
