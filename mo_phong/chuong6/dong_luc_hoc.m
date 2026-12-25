function [M, H, V, G] = ...
    dong_luc_hoc(q, dq, ddq, p)
%DONG_LUC_HOC  M = H(Q)*ddQ + V(Q,dQ) + G(Q)
%  q, dq, ddq: 1x6 (rad, rad/s, rad/s^2)
%  p: tu thong_so_dong_luc
%  M, V, G: 6x1 (N.m);  H: 6x6 (kg.m^2)

[H, G] = quan_tinh(q, p);

% V = dH/dt*dQ - (1/2)*[dQ'*(dH/dq_k)*dQ],
% dH/dq_k tinh bang sai phan trung tam
dq = dq(:);
h = 1e-5;
Ht = zeros(6, 6);
v = zeros(6, 1);
for k = 1:6
    e = zeros(1, 6);
    e(k) = h;
    dH = (quan_tinh(q + e, p) ...
        - quan_tinh(q - e, p))/(2*h);
    Ht = Ht + dH*dq(k);
    v(k) = dq.'*dH*dq/2;
end
V = Ht*dq - v;
M = H*ddq(:) + V + G;
end

function [H, G] = quan_tinh(q, p)
[~, T] = dong_hoc_thuan(q, p);
H = zeros(6, 6);
G = zeros(6, 1);
for i = 1:6
    R = T(1:3, 1:3, i+1);
    pc = R*p.rc(:,i) + T(1:3, 4, i+1);
    Jv = zeros(3, 6);
    Jw = zeros(3, 6);
    for j = 1:i
        z = T(1:3, 3, j);
        r = pc - T(1:3, 4, j);
        Jv(:,j) = [z(2)*r(3) - z(3)*r(2);
                   z(3)*r(1) - z(1)*r(3);
                   z(1)*r(2) - z(2)*r(1)];
        Jw(:,j) = z;
    end
    I = R*p.I(:,:,i)*R.';
    H = H + p.m(i)*(Jv.'*Jv) + Jw.'*I*Jw;
    G = G + p.m(i)*p.g*Jv(3,:).';
end
end
