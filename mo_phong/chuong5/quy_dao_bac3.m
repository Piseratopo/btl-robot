function [q, dq, ddq, a] = ...
    quy_dao_bac3(t, q0, qf, tf, w0, wf)
%QUY_DAO_BAC3  Quy dao bac 3 giua hai diem
%  Dau vao:
%    t      : cac thoi diem (s), 0 <= t <= tf
%    q0, qf : goc dau, goc cuoi, 1xn (rad)
%    tf     : thoi gian chuyen dong (s)
%    w0, wf : toc do dau, cuoi, 1xn (rad/s),
%             bo trong thi bang 0
%  Dau ra (moi hang mot thoi diem):
%    q, dq, ddq : goc (rad), toc do (rad/s),
%                 gia toc (rad/s^2)
%    a : 4xn, cac hang la a0, a1, a2, a3

if nargin < 5 || isempty(w0), w0 = 0*q0; end
if nargin < 6 || isempty(wf), wf = 0*q0; end
if ~(isfinite(tf) && tf > 0)
    error('Thoi gian tf phai duong.');
end

% He so tu bon dieu kien bien
D = qf - q0;
a = [q0;
     w0;
     3*D/tf^2 - 2*w0/tf - wf/tf;
     -2*D/tf^3 + (wf + w0)/tf^2];

% Gia tri tai cac thoi diem t
t = t(:);
k1 = ones(size(t));
k0 = zeros(size(t));
q   = [k1,  t,   t.^2,  t.^3]*a;
dq  = [k0, k1,    2*t, 3*t.^2]*a;
ddq = [k0, k0,   2*k1,    6*t]*a;
end
