function kiem_tra_quy_dao()
%KIEM_TRA_QUY_DAO  Kiem chung cac ham quy dao bac 3 (Chuong 5, robot MPX2600).
%   1000 cap tu the ngau nhien trong gioi han khop, thoi gian 0.5 den 5 s:
%   1) quy_dao_bac3: bon dieu kien bien (toc do dau, cuoi bat ky); toc do, gia toc so voi
%      dao ham so (sai phan 5 diem, dung chinh xac voi da thuc den bac 4)
%   2) rang_buoc_quy_dao: toc do, gia toc lon nhat so voi gia tri lay mau; voi tf = tf_min
%      thi ti so toc do / cho phep lon nhat bang 1 (khong khop nao vuot)
%   3) Ca quy dao nam trong gioi han khop, ke ca can duoi cua theta3 phu thuoc theta2
%   Don vi: radian, giay.

% Cac ham dung chung nam o thu muc chuong2
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'chuong2'));
p = thong_so_mpx2600();
fprintf('=== KIEM TRA QUY DAO BAC 3 ROBOT YASKAWA MPX2600 ===\n');

rng(2600);
bien = 0; dh = 0; w = 0; g = 0; tm = 0; vuot = -inf;
h = 1e-3;                                      % s
for n = 1:1000
    q0 = tu_the(p);
    qf = tu_the(p);
    tf = 0.5 + 4.5*rand;

    % 1) Toc do dau, cuoi bat ky
    w0 = 4*rand(1, 6) - 2;
    wf = 4*rand(1, 6) - 2;
    [q, dq] = quy_dao_bac3([0, tf], q0, qf, tf, w0, wf);
    bien = max([bien, max(abs(q - [q0; qf])), max(abs(dq - [w0; wf]))]);
    t = 2*h + (tf - 4*h)*rand;
    [q, dq, ddq] = quy_dao_bac3(t + h*(-2:2), q0, qf, tf, w0, wf);
    c = [1, -8, 0, 8, -1]/(12*h);
    dh = max([dh, abs(c*q - dq(3, :)), abs(c*dq - ddq(3, :))]);

    % 2) Dung o hai dau
    r = rang_buoc_quy_dao(q0, qf, tf, p);
    [q, dq, ddq] = quy_dao_bac3(linspace(0, tf, 201), q0, qf, tf);
    w = max([w, abs(max(abs(dq)) - r.w_max)]);
    g = max([g, abs(max(abs(ddq)) - r.g_max)]);
    r = rang_buoc_quy_dao(q0, qf, r.tf_min, p);
    [~, dq] = quy_dao_bac3(linspace(0, r.tf_min, 201), q0, qf, r.tf_min);
    tm = max(tm, abs(max(max(abs(dq))./r.w_cp) - 1));
    if ~(all(r.goc) && all(r.toc_do))
        error('Tu the trong gioi han nhung rang_buoc_quy_dao bao khong dat.');
    end

    % 3) Gioi han goc doc quy dao: so am la con cach gioi han
    for k = 1:10:201
        vuot = max([vuot, p.theta_min(q(k, :)) - q(k, :), q(k, :) - p.theta_max]);
    end
end
bao('Goc va toc do o hai dau', bien < 1e-10, bien);
bao('Toc do, gia toc so voi dao ham so', dh < 1e-6, dh);
bao('Toc do lon nhat so voi lay mau (rad/s)', w < 1e-10, w);
bao('Gia toc lon nhat so voi lay mau (rad/s^2)', g < 1e-10, g);
bao('tf = tf_min: toc do / cho phep lon nhat - 1', tm < 1e-10, tm);
bao('Goc vuot gioi han doc quy dao (rad)', vuot < 1e-9, max(vuot, 0));
end

function q = tu_the(p)
q = inf(1, 6);
while any(q > p.theta_max) || any(q < p.theta_min(q))
    q = -p.theta_max + 2*p.theta_max.*rand(1, 6);
end
end

function bao(ten, dat, sai)
kq = {'KHONG DAT', 'DAT'};
fprintf('[%s] %s: lon nhat %.1e\n', kq{dat + 1}, ten, sai);
if ~dat
    error('Kiem tra khong dat: %s', ten);
end
end
