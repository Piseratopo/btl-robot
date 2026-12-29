function mo_hinh_simscape(A, B, tf, m_tai)
%MO_HINH_SIMSCAPE  Dung mo hinh Simscape Multibody cua MPX2600, cho chay theo quy dao bac 3,
%   do momen sau khop va so voi dong_luc_hoc.m
%   mo_hinh_simscape                         chay vi du trong bao cao
%   mo_hinh_simscape(A, B, tf, m_tai)        A, B: 6 goc khop (do), tf (s), m_tai (kg)
%   Can: MATLAB, Simulink, Simscape, Simscape Multibody;  cac tep vo_*.stl cung thu muc (vo robot)
%   Tao ra: mpx2600.urdf, mpx2600_simscape.slx, so_do_simscape.png, momen_simscape.png

if nargin == 0
    A = [0 90 0 90 0 0];
    B = [30 60 45 30 60 45];
    tf = 2;
    m_tai = 15;
end
day = fileparts(mfilename('fullpath'));
goc = fileparts(day);
addpath(day, fullfile(goc, 'chuong2'), fullfile(goc, 'chuong5'));
cu = cd(day);
tro_lai = onCleanup(@() cd(cu));

p = thong_so_dong_luc(m_tai);
A = A(:).'*pi/180;                             % do -> rad
B = B(:).'*pi/180;

% 1) Nap URDF: moi khau, moi khop thanh mot khoi Simscape Multibody
mdl = 'mpx2600_simscape';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);                      % tep do chinh chuong trinh nay tao o lan truoc
end
tao_urdf('mpx2600.urdf', p);
smimport('mpx2600.urdf', 'ModelName', mdl);
load_system(mdl);

% 2) Trong truong giong dong_luc_hoc.m
mc = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'ReferenceBlock', 'Mechanism.Configuration$');
if numel(mc) ~= 1
    error('Khong tim thay khoi Mechanism Configuration.');
end
set_param(mc{1}, 'UniformGravity', 'Constant', 'GravityVector', sprintf('[0 0 %.10g]', -p.g));

% 3) Khop: cho truoc chuyen dong, tinh va do momen
load_system('nesl_utility');
spsc = tim_khoi('Simulink-PS.Converter');
pssc = tim_khoi('PS-Simulink.Converter');
add_block('simulink/Signal Routing/Mux', [mdl '/Gop'], 'Inputs', '6');
add_block('simulink/Sinks/To Workspace', [mdl '/Momen'], 'VariableName', 'M_sim', 'SaveFormat', 'Timeseries');
add_line(mdl, 'Gop/1', 'Momen/1');

t = linspace(0, tf, 2001).';
[q, dq, ddq] = quy_dao_bac3(t, A, B, tf);
ws = get_param(mdl, 'ModelWorkspace');
for i = 1:6
    k = sprintf('%s/khop%d', mdl, i);
    set_param(k, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque', ...
        'SenseTorqueForce', 'on');

    vao = sprintf('quy_dao%d', i);
    assignin(ws, vao, [t, q(:, i), dq(:, i), ddq(:, i)]);
    ten = @(s) sprintf('%s%d', s, i);
    add_block('simulink/Sources/From Workspace', [mdl '/' ten('Quy_dao_')], 'VariableName', vao);
    add_block('simulink/Signal Routing/Demux', [mdl '/' ten('Tach_')], 'Outputs', '3');
    add_block(spsc, [mdl '/' ten('Vao_')], 'Unit', 'rad', ...
        'FilteringAndDerivatives', 'provide', 'UdotUserProvided', '2');
    add_block(pssc, [mdl '/' ten('Ra_')], 'Unit', 'N*m');

    % Tin hieu: quy dao (q, dq, ddq) -> bo chuyen doi;  momen -> Mux
    add_line(mdl, [ten('Quy_dao_') '/1'], [ten('Tach_') '/1']);
    for n = 1:3
        add_line(mdl, sprintf('%s/%d', ten('Tach_'), n), sprintf('%s/%d', ten('Vao_'), n));
    end
    add_line(mdl, [ten('Ra_') '/1'], sprintf('Gop/%d', i));

    % Cong vat ly cua khop: LConn(2) nhan goc quay, RConn(2) xuat momen
    c = get_param(k, 'PortHandles');
    c1 = get_param([mdl '/' ten('Vao_')], 'PortHandles');
    c2 = get_param([mdl '/' ten('Ra_')], 'PortHandles');
    add_line(mdl, c1.RConn(1), c.LConn(2));
    add_line(mdl, c.RConn(2), c2.LConn(1));
end

% 4) Chay mo phong
set_param(mdl, 'SolverType', 'Variable-step', 'StopTime', num2str(tf, 15), 'MaxStep', num2str(tf/200, 15), 'RelTol', '1e-6');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl);
open_system(mdl);
print(['-s' mdl], '-dpng', '-r200', 'so_do_simscape.png');
kq = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
ts = kq.M_sim.Time;
Ms = squeeze(kq.M_sim.Data);
if size(Ms, 1) ~= numel(ts)
    Ms = Ms.';
end

% 5) So voi mo hinh M = H*ddQ + V + G
[q, dq, ddq] = quy_dao_bac3(ts, A, B, tf);
M = zeros(numel(ts), 6);
for k = 1:numel(ts)
    M(k, :) = dong_luc_hoc(q(k, :), dq(k, :), ddq(k, :), p).';
end
fprintf('Khop   |M|max Simscape (N.m)   |M|max cong thuc (N.m)   Lech lon nhat (N.m)\n');
for i = 1:6
    fprintf('%3d  %20.3f  %23.3f  %20.2e\n', i, max(abs(Ms(:, i))), max(abs(M(:, i))), max(abs(Ms(:, i) - M(:, i))));
end

h = figure(2);
clf;
for n = 0:1
    subplot(2, 1, n + 1);
    plot(ts, Ms(:, 3*n + (1:3)), 'LineWidth', 1.5);
    hold on;
    plot(ts, M(:, 3*n + (1:3)), 'k--');
    hold off;
    grid on;
    xlabel('t (s)');
    ylabel('Momen khop (N.m)');
    legend(sprintf('M_%d', 3*n + 1), sprintf('M_%d', 3*n + 2), sprintf('M_%d', 3*n + 3), 'Cong thuc');
end
print(h, '-dpng', '-r200', 'momen_simscape.png');
end

function k = tim_khoi(ten)
% Ten khoi trong thu vien co the chua dau xuong dong
k = find_system('nesl_utility', 'SearchDepth', 1, 'RegExp', 'on', 'Name', ['^' ten '$']);
if numel(k) ~= 1
    error('Khong tim thay khoi %s trong thu vien Simscape.', ten);
end
k = k{1};
end
