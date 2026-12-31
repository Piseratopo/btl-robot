function KQ = so_sanh_dieu_khien(cac_th, Mmax)
%SO_SANH_DIEU_KHIEN  So sanh hai bo dieu khien so cua MPX2600 tren quy dao A -> B (2 s), giu tai B den 3 s
%  Phuong phap 1 (truong hop 1..4): tren co so mo hinh, M = H*(ddQd + KD*dE + KP*E) + V + G,  KP = w^2, KD = 2*w
%  Phuong phap 2 (truong hop 5..8): PID tung khop,      M = KP*e + KD*de + I,  I = I + KI*e*Ts
%      KP = 3*w^2*Hjj, KD = 3*w*Hjj, KI = w^3*Hjj, Hjj lay tai A (nghiem boi ba s = -w)
%  Tinh huong: 1, 5 mo hinh dung, tai 15 kg;  2, 6 mo hinh nho hon thuc te 10 %, tai 15 kg;
%              3, 7 bo dieu khien dat cho 15 kg, chay khong tai;  4, 8 dat cho khong tai, chay voi 15 kg
%  so_sanh_dieu_khien            chay ca tam truong hop, in bang, ghi so lieu cho kiem_tra_dieu_khien.py
%  KQ = so_sanh_dieu_khien(n)    chi chay truong hop n;  KQ{n}: [t (s), E (do), M (N.m)], moi hang mot chu ky
%  Mmax (1x6, N.m): momen lon nhat cua dong co, CHUA CO NGUON nen mac dinh khong chan. Khi cham Mmax thi khoa khau I.
%  Trien khai so: chu ky Ts, momen giu khong doi trong chu ky, toc do lay tu hieu hai lan doc goc.
%  Gia dinh: robot dang duoc giu yen tai A nen khau I ban dau bang momen giu;  bo qua ma sat, quan tinh roto, nhieu do;
%  khoi luong, quan tinh la so uoc luong (thong_so_dong_luc.m).

if nargin < 1 || isempty(cac_th), cac_th = 1:8; end
if nargin < 2, Mmax = inf(1, 6); end
Mmax = Mmax(:);
goc = fileparts(fileparts(mfilename('fullpath')));
for c = [2 5 6]
    addpath(fullfile(goc, sprintf('chuong%d', c)));
end
A = [0 90 0 90 0 0]*pi/180;
B = [30 60 45 30 60 45]*pi/180;
tf = 2;  T = 3;  w = 20;  Ts = 0.004;          % s, s, rad/s, s
he_so = [1 0.9 1 1];                           % he so mo hinh trong bo dieu khien
tai_dat = [15 15 15 0];                        % tai dat cho bo dieu khien (kg)
tai_that = [15 15 0 15];                       % tai that (kg)
O = zeros(1, 6);

KQ = cell(1, 8);
fprintf('TH  Khop  |e|max (do)  |e| tai 3 s (do)  |M|max (N.m)\n');
for n = cac_th
    m = mod(n - 1, 4) + 1;
    pid = n > 4;
    k = he_so(m);
    p = thong_so_dong_luc(tai_that(m));        % robot that
    pb = thong_so_dong_luc(tai_dat(m));        % mo hinh trong bo dieu khien
    [~, H] = dong_luc_hoc(A, O, O, pb);
    h = k*diag(H);
    [~, ~, ~, I] = dong_luc_hoc(A, O, O, p);   % momen giu tai A
    x = [A.'; O.'];
    qt = x(1:6);
    N = round(T/Ts);
    R = zeros(N + 1, 13);
    for i = 0:N
        % Bo dieu khien, moi chu ky mot lan
        t = i*Ts;
        [qd, dqd, ddqd] = quy_dao_bac3(min(t, tf), A, B, tf);
        if t >= tf, dqd = 0*dqd;  ddqd = 0*ddqd; end
        q = x(1:6);
        dq = (q - qt)/Ts;
        qt = q;
        E = qd.' - q;
        dE = dqd.' - dq;
        if pid
            I1 = I + w^3*h.*E*Ts;
            M = 3*w^2*h.*E + 3*w*h.*dE + I1;
            mo = abs(M) <= Mmax;               % chi tich phan khi chua cham Mmax
            I(mo) = I1(mo);
        else
            [~, H, V, G] = dong_luc_hoc(q.', dq.', O, pb);
            M = k*(H*(ddqd.' + 2*w*dE + w^2*E) + V + G);
        end
        M = max(min(M, Mmax), -Mmax);
        R(i + 1, :) = [t, E.'*180/pi, M.'];

        % Robot, Runge-Kutta bac 4, momen khong doi trong chu ky
        k1 = robot(x, M, p);
        k2 = robot(x + Ts/2*k1, M, p);
        k3 = robot(x + Ts/2*k2, M, p);
        k4 = robot(x + Ts*k3, M, p);
        x = x + Ts/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    KQ{n} = R;
    for j = 1:6
        fprintf('%2d  %4d  %11.4f  %16.4f  %12.2f\n', n, j, max(abs(R(:, 1 + j))), abs(R(end, 1 + j)), max(abs(R(:, 7 + j))));
    end
end
if nargout > 0, return, end

% Ghi so lieu: truong hop, t (s), e1..e6 (do), M1..M6 (N.m)
if nargin < 1
    fid = fopen(fullfile(fileparts(goc), 'kiem_tra', 'dieu_khien', 'ket_qua_so_sanh.csv'), 'w');
    for n = 1:8
        fprintf(fid, ['%d' repmat(',%.10g', 1, 13) '\n'], [n*ones(size(KQ{n}, 1), 1), KQ{n}].');
    end
    fclose(fid);
end
clear KQ                                       % khong in KQ ra man hinh
end

function dx = robot(x, M, p)
[~, H, V, G] = dong_luc_hoc(x(1:6).', x(7:12).', zeros(1, 6), p);
dx = [x(7:12); H\(M - V - G)];
end
