function mo_hinh_simscape_pid(n)
%MO_HINH_SIMSCAPE_PID  Dieu khien PID so cho robot MPX2600 trong Simscape Multibody
%   Robot chay theo quy dao bac 3 tu A den B trong 2 s, giu tai B den 3 s.
%   Khac mo_hinh_simscape.m (cho truoc chuyen dong, tinh momen): o day bo PID tinh momen,
%   Simscape tinh chuyen dong, goc khop do duoc dua nguoc ve bo PID.
%   mo_hinh_simscape_pid       truong hop 5: he so PID chon o tai 15 kg, robot mang 15 kg
%   mo_hinh_simscape_pid(n)    n = 5..8, danh so nhu so_sanh_dieu_khien.m:
%       6: he so PID nho hon 10 %;  7: chon o tai 15 kg, chay khong tai;
%       8: chon luc khong tai, chay voi 15 kg (mat on dinh, sai lech tang dan)
%   Can: MATLAB, Simulink, Simscape, Simscape Multibody;  cac tep vo_*.stl cung thu muc
%   Tao ra: mpx2600_pid.slx, so_do_simscape_pid.png, so_do_bo_pid.png, ket_qua_simscape_pid.png
%
%   Luat dieu khien moi chu ky Ts (e = goc dat - goc do):
%       M = KP*e + KD*(toc do dat - toc do do) + I,   I = I + KI*Ts*e
%       KP = 3*w^2*Hjj,  KI = w^3*Hjj,  KD = 3*w*Hjj,  Hjj lay tai A
%   Mmax: momen lon nhat cua dong co, CHUA CO NGUON nen de inf (khong chan).
%   Khoi luong, quan tinh la so uoc luong;  bo qua ma sat, quan tinh roto, nhieu do.

if nargin < 1, n = 5; end
if ~ismember(n, 5:8)
    error('n phai la 5, 6, 7 hoac 8.');
end
day = fileparts(mfilename('fullpath'));
goc = fileparts(day);
addpath(day, fullfile(goc, 'chuong2'), fullfile(goc, 'chuong5'), fullfile(goc, 'dieu_khien'));
cu = cd(day);
tro_lai = onCleanup(@() cd(cu));

% 1) Thong so (giong so_sanh_dieu_khien.m)
A = [0 90 0 90 0 0]*pi/180;                    % rad
B = [30 60 45 30 60 45]*pi/180;
tf = 2;  T = 3;  w = 20;  Ts = 0.004;          % s, s, rad/s, s
he_so = [1 0.9 1 1];
tai_dat = [15 15 15 0];                        % tai dung de chon he so (kg)
tai_that = [15 15 0 15];                       % tai that (kg)
m = n - 4;
O = zeros(1, 6);
p = thong_so_dong_luc(tai_that(m));
[~, H] = dong_luc_hoc(A, O, O, thong_so_dong_luc(tai_dat(m)));
[~, ~, ~, G] = dong_luc_hoc(A, O, O, p);
h = he_so(m)*diag(H).';

t = (0:round(T/Ts)).'*Ts;
[qd, dqd] = quy_dao_bac3(min(t, tf), A, B, tf);
dqd(t >= tf, :) = 0;

% 2) Nap URDF: moi khau, moi khop thanh mot khoi Simscape Multibody
mdl = 'mpx2600_pid';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist(fullfile(day, [mdl '.slx']), 'file')
    delete(fullfile(day, [mdl '.slx']));       % tep do chinh chuong trinh nay tao o lan truoc
end
tao_urdf('mpx2600_pid.urdf', p);
smimport('mpx2600_pid.urdf', 'ModelName', mdl);
delete('mpx2600_pid.urdf');                    % chi can luc nap
load_system(mdl);
mc = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'ReferenceBlock', 'Mechanism.Configuration$');
if numel(mc) ~= 1
    error('Khong tim thay khoi Mechanism Configuration.');
end
set_param(mc{1}, 'UniformGravity', 'Constant', 'GravityVector', sprintf('[0 0 %.10g]', -p.g));

ws = get_param(mdl, 'ModelWorkspace');
assignin(ws, 'Ts', Ts);
assignin(ws, 'KP', 3*w^2*h);                   % N.m/rad
assignin(ws, 'KI', w^3*h);                     % N.m/(rad.s)
assignin(ws, 'KD', 3*w*h);                     % N.m.s/rad
assignin(ws, 'Mmax', inf(1, 6));               % N.m
assignin(ws, 'q0', A);                         % rad, goc ban dau
assignin(ws, 'I0', G.');                       % N.m, momen dang giu robot tai A
assignin(ws, 'goc_dat', [t, qd]);
assignin(ws, 'toc_do_dat', [t, dqd]);

% 3) Bo dieu khien PID: 6 khop di chung mot day tin hieu, moi khop mot bo he so rieng
bo = [mdl '/PID'];
add_block('built-in/Subsystem', bo);
them = @(kieu, ten, varargin) add_block(['simulink/' kieu], [bo '/' ten], varargin{:});
noi = @(tu, den) add_line(bo, tu, den);
them('Sources/In1', 'q_dat');
them('Sources/In1', 'dq_dat');
them('Sources/In1', 'q_do');
them('Sinks/Out1', 'M');
them('Sinks/Out1', 'e');
them('Discrete/Zero-Order Hold', 'Lay_mau', 'SampleTime', 'Ts');
them('Discrete/Unit Delay', 'q_truoc', 'InitialCondition', 'q0', 'SampleTime', 'Ts');
them('Math Operations/Sum', 'Tru_e', 'IconShape', 'rectangular', 'Inputs', '+-');
them('Math Operations/Sum', 'Tru_q', 'IconShape', 'rectangular', 'Inputs', '+-');
them('Math Operations/Sum', 'Tru_de', 'IconShape', 'rectangular', 'Inputs', '+-');
them('Math Operations/Sum', 'Cong_I', 'IconShape', 'rectangular', 'Inputs', '++');
them('Math Operations/Sum', 'Cong_M', 'IconShape', 'rectangular', 'Inputs', '+++');
them('Math Operations/Gain', 'Chia_Ts', 'Gain', '1/Ts');
them('Math Operations/Gain', 'Khau_P', 'Gain', 'KP');
them('Math Operations/Gain', 'Khau_I', 'Gain', 'KI*Ts');
them('Math Operations/Gain', 'Khau_D', 'Gain', 'KD');
them('Discrete/Unit Delay', 'I_truoc', 'InitialCondition', 'I0', 'SampleTime', 'Ts');
them('Discontinuities/Saturation', 'Chan_M', 'UpperLimit', 'Mmax', 'LowerLimit', '-Mmax');
them('Logic and Bit Operations/Relational Operator', 'Chua_cham', 'Operator', '==');
them('Signal Routing/Switch', 'Khoa_I', 'Criteria', 'u2 ~= 0');

noi('q_do/1', 'Lay_mau/1');                    % sai lech goc
noi('q_dat/1', 'Tru_e/1');
noi('Lay_mau/1', 'Tru_e/2');
noi('Tru_e/1', 'e/1');
noi('Lay_mau/1', 'q_truoc/1');                 % toc do = hieu hai lan doc goc / Ts
noi('Lay_mau/1', 'Tru_q/1');
noi('q_truoc/1', 'Tru_q/2');
noi('Tru_q/1', 'Chia_Ts/1');
noi('dq_dat/1', 'Tru_de/1');
noi('Chia_Ts/1', 'Tru_de/2');
noi('Tru_e/1', 'Khau_P/1');                    % ba khau P, I, D
noi('Tru_e/1', 'Khau_I/1');
noi('Tru_de/1', 'Khau_D/1');
noi('Khau_I/1', 'Cong_I/1');
noi('I_truoc/1', 'Cong_I/2');
noi('Khau_P/1', 'Cong_M/1');
noi('Khau_D/1', 'Cong_M/2');
noi('Cong_I/1', 'Cong_M/3');
noi('Cong_M/1', 'Chan_M/1');                   % chan momen, cham Mmax thi giu nguyen khau I
noi('Chan_M/1', 'M/1');
noi('Cong_M/1', 'Chua_cham/1');
noi('Chan_M/1', 'Chua_cham/2');
noi('Cong_I/1', 'Khoa_I/1');
noi('Chua_cham/1', 'Khoa_I/2');
noi('I_truoc/1', 'Khoa_I/3');
noi('Khoa_I/1', 'I_truoc/1');

% 4) Noi bo PID voi robot
add_block('simulink/Sources/From Workspace', [mdl '/Goc_dat'], 'VariableName', 'goc_dat', 'SampleTime', 'Ts');
add_block('simulink/Sources/From Workspace', [mdl '/Toc_do_dat'], 'VariableName', 'toc_do_dat', 'SampleTime', 'Ts');
add_block('simulink/Signal Routing/Mux', [mdl '/Gop_goc'], 'Inputs', '6');
add_block('simulink/Signal Routing/Demux', [mdl '/Tach_momen'], 'Outputs', '6');
add_block('simulink/Sinks/To Workspace', [mdl '/Luu_momen'], 'VariableName', 'M_pid', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl '/Luu_sai_lech'], 'VariableName', 'e_pid', 'SaveFormat', 'Timeseries');
add_line(mdl, 'Goc_dat/1', 'PID/1');
add_line(mdl, 'Toc_do_dat/1', 'PID/2');
add_line(mdl, 'Gop_goc/1', 'PID/3');
add_line(mdl, 'PID/1', 'Tach_momen/1');
add_line(mdl, 'PID/1', 'Luu_momen/1');
add_line(mdl, 'PID/2', 'Luu_sai_lech/1');

load_system('nesl_utility');
spsc = tim_khoi('Simulink-PS.Converter');
pssc = tim_khoi('PS-Simulink.Converter');
for i = 1:6
    % Khop: nhan momen, tinh chuyen dong, do goc;  luc dau dung yen tai A
    k = sprintf('%s/khop%d', mdl, i);
    set_param(k, 'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
        'SensePosition', 'on', ...
        'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', ...
        'PositionTargetValue', sprintf('%.15g', A(i)*180/pi), 'PositionTargetValueUnits', 'deg', ...
        'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', 'VelocityTargetValue', '0');

    vao = sprintf('Momen_%d', i);
    ra = sprintf('Goc_%d', i);
    add_block(spsc, [mdl '/' vao], 'Unit', 'N*m');
    add_block(pssc, [mdl '/' ra], 'Unit', 'rad');
    add_line(mdl, sprintf('Tach_momen/%d', i), [vao '/1']);
    add_line(mdl, [ra '/1'], sprintf('Gop_goc/%d', i));

    % Cong vat ly cua khop: LConn(2) nhan momen, RConn(2) xuat goc quay
    c = get_param(k, 'PortHandles');
    c1 = get_param([mdl '/' vao], 'PortHandles');
    c2 = get_param([mdl '/' ra], 'PortHandles');
    add_line(mdl, c1.RConn(1), c.LConn(2));
    add_line(mdl, c.RConn(2), c2.LConn(1));
end

% 5) Chay mo phong (cua so Mechanics Explorer hien robot chuyen dong)
set_param(mdl, 'SolverType', 'Variable-step', 'StopTime', num2str(T, 15), 'MaxStep', 'Ts', 'RelTol', '1e-6');
Simulink.BlockDiagram.arrangeSystem(bo);
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl);
open_system(mdl);
print(['-s' mdl], '-dpng', '-r200', 'so_do_simscape_pid.png');
print(['-s' bo], '-dpng', '-r200', 'so_do_bo_pid.png');
kq = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
ts = kq.e_pid.Time;
E = hang(kq.e_pid.Data, numel(ts))*180/pi;     % do
M = hang(kq.M_pid.Data, numel(ts));            % N.m

% 6) So voi so_sanh_dieu_khien.m (cung bo PID, robot tinh bang Euler-Lagrange)
fprintf('\nChuong trinh so_sanh_dieu_khien.m:\n');
KQ = so_sanh_dieu_khien(n);
R = KQ{n};
if size(R, 1) ~= numel(ts) || max(abs(R(:, 1) - ts)) > 1e-9
    error('Thoi diem lay mau cua hai cach tinh khong trung nhau.');
end
fprintf('\nSimscape Multibody + PID, truong hop %d:\n', n);
fprintf('Khop  |e|max (do)  |e| tai %g s (do)  |M|max (N.m)  Lech goc (do)  Lech momen (N.m)\n', T);
for i = 1:6
    fprintf('%4d  %11.4f  %16.4f  %12.2f  %13.2e  %16.2e\n', i, max(abs(E(:, i))), abs(E(end, i)), ...
        max(abs(M(:, i))), max(abs(E(:, i) - R(:, 1 + i))), max(abs(M(:, i) - R(:, 7 + i))));
end
fprintf('Hai cot cuoi: lech lon nhat giua Simscape va so_sanh_dieu_khien.m.\n');

f = figure(3);
clf;
subplot(2, 1, 1);
plot(ts, E, 'LineWidth', 1.5);
grid on;
ylabel('Sai lech goc (do)');
title(sprintf('PID trong Simscape Multibody, truong hop %d', n));
legend('Khop 1', 'Khop 2', 'Khop 3', 'Khop 4', 'Khop 5', 'Khop 6');
subplot(2, 1, 2);
plot(ts, M, 'LineWidth', 1.5);
grid on;
xlabel('t (s)');
ylabel('Momen khop (N.m)');
print(f, '-dpng', '-r200', 'ket_qua_simscape_pid.png');
end

function X = hang(X, N)
% Moi hang mot thoi diem
X = squeeze(X);
if size(X, 1) ~= N
    X = X.';
end
end

function k = tim_khoi(ten)
% Ten khoi trong thu vien co the chua dau xuong dong
k = find_system('nesl_utility', 'SearchDepth', 1, 'RegExp', 'on', 'Name', ['^' ten '$']);
if numel(k) ~= 1
    error('Khong tim thay khoi %s trong thu vien Simscape.', ten);
end
k = k{1};
end
