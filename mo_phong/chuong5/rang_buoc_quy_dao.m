function r = rang_buoc_quy_dao(q0, qf, tf, p)
%RANG_BUOC_QUY_DAO  Gioi han goc va toc do cua
%  quy dao bac 3 dung o hai dau
%  Dau vao:
%    q0, qf : goc dau, goc cuoi, 1x6 (rad)
%    tf     : thoi gian chuyen dong (s)
%    p      : thong so, tu thong_so_mpx2600
%  Dau ra: r.w_cp   toc do cho phep (rad/s)
%          r.t_i    thoi gian nho nhat cua khop
%          r.tf_min thoi gian nho nhat (s)
%          r.w_max  toc do lon nhat (rad/s)
%          r.g_max  gia toc lon nhat (rad/s^2)
%          r.goc, r.toc_do  true neu dat

% Toc do cho phep: [M] tr.61, Table 5-1
r.w_cp = [120, 120, 125, ...
    360, 360, 360]*pi/180;

D = abs(qf - q0);
r.t_i = 3*D./(2*r.w_cp);
r.tf_min = max(r.t_i);
r.w_max = 3*D/(2*tf);
r.g_max = 6*D/tf^2;

% Hai dau nam trong gioi han thi ca quy dao
% nam trong gioi han
s = 1e-6;
r.goc = true(1, 6);
for q = [q0; qf].'
    q = q.';
    r.goc = r.goc & q <= p.theta_max + s ...
        & q >= p.theta_min(q) - s;
end
r.toc_do = r.w_max <= r.w_cp*(1 + 1e-9);
end
