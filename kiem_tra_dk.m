%% KIEM TRA CONG THUC GIAI TICH DONG HOC THUAN ROBOT MPXL2600
clear; clc;
rng(42); % Co dinh seed ngau nhien de de doi chieu

% Ham tao ma tran D-H chuan tu (theta, d, a, alpha)
dh_mat = @(th, d, a, al) [ ...
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
    0,        sin(al),          cos(al),         d;
    0,        0,                0,               1];

% Tham so hinh hoc kiem thu (cho d4 ~= 0 de kiem tra ca cac so hang d4)
L0 = 757.6;
L1 = 1144.0;
a3 = 1100.0;
d4 = 150.0;
d6 = 469.0;

N = 1000; % So bo goc khop ngau nhien de kiem tra
err_T01 = 0; err_T12 = 0; err_T23 = 0;
err_T34 = 0; err_T45 = 0; err_T56 = 0;
err_T02 = 0; err_T03 = 0; err_T35 = 0; err_T36 = 0;
err_T06 = 0; err_p_th = 0; err_p_q = 0;

for k = 1:N
    % Sinh 6 goc khop ngau nhien trong [-pi, pi]
    q = (2*rand(1, 6) - 1) * pi;

    % --- A. Tinh bang nhan ma tran D-H chuan ---
    T0_1_num = dh_mat(q(1),        L0, 0,  -pi/2);
    T1_2_num = dh_mat(q(2) - pi/2, 0,  L1,  0);
    T2_3_num = dh_mat(q(3),        0,  a3, -pi/2);
    T3_4_num = dh_mat(q(4),        d4, 0,   pi/2);
    T4_5_num = dh_mat(q(5),        0,  0,  -pi/2);
    T5_6_num = dh_mat(q(6),        d6, 0,   0);

    T0_2_num = T0_1_num * T1_2_num;
    T0_3_num = T0_2_num * T2_3_num;
    T3_5_num = T3_4_num * T4_5_num;
    T3_6_num = T3_5_num * T5_6_num;
    T0_6_num = T0_3_num * T3_6_num;

    % --- B. Tinh theo cong thuc giai tich trong bao cao ---
    th1 = q(1); th2 = q(2) - pi/2; th3 = q(3);
    th4 = q(4); th5 = q(5);        th6 = q(6);

    c1 = cos(th1); s1 = sin(th1);
    c2 = cos(th2); s2 = sin(th2);
    c3 = cos(th3); s3 = sin(th3);
    c4 = cos(th4); s4 = sin(th4);
    c5 = cos(th5); s5 = sin(th5);
    c6 = cos(th6); s6 = sin(th6);
    c23 = cos(th2 + th3); s23 = sin(th2 + th3);

    % 6 ma tran thanh phan
    T0_1_ana = [c1, 0, -s1, 0; s1, 0, c1, 0; 0, -1, 0, L0; 0, 0, 0, 1];
    T1_2_ana = [c2, -s2, 0, L1*c2; s2, c2, 0, L1*s2; 0, 0, 1, 0; 0, 0, 0, 1];
    T2_3_ana = [c3, 0, -s3, a3*c3; s3, 0, c3, a3*s3; 0, -1, 0, 0; 0, 0, 0, 1];
    T3_4_ana = [c4, 0, s4, 0; s4, 0, -c4, 0; 0, 1, 0, d4; 0, 0, 0, 1];
    T4_5_ana = [c5, 0, -s5, 0; s5, 0, c5, 0; 0, -1, 0, 0; 0, 0, 0, 1];
    T5_6_ana = [c6, -s6, 0, 0; s6, c6, 0, 0; 0, 0, 1, d6; 0, 0, 0, 1];

    % Cac ma tran trung gian
    T0_2_ana = [ ...
        c1*c2, -c1*s2, -s1, L1*c1*c2;
        s1*c2, -s1*s2,  c1, L1*s1*c2;
       -s2,    -c2,     0,  L0 - L1*s2;
        0,      0,      0,  1];

    T0_3_ana = [ ...
        c1*c23,  s1, -c1*s23, c1*(L1*c2 + a3*c23);
        s1*c23, -c1, -s1*s23, s1*(L1*c2 + a3*c23);
       -s23,     0,  -c23,    L0 - L1*s2 - a3*s23;
        0,       0,   0,      1];

    T3_5_ana = [ ...
        c4*c5, -s4, -c4*s5, 0;
        s4*c5,  c4, -s4*s5, 0;
        s5,     0,   c5,    d4;
        0,      0,   0,     1];

    T3_6_ana = [ ...
        c4*c5*c6 - s4*s6, -c4*c5*s6 - s4*c6, -c4*s5, -d6*c4*s5;
        s4*c5*c6 + c4*s6, -s4*c5*s6 + c4*c6, -s4*s5, -d6*s4*s5;
        s5*c6,            -s5*s6,             c5,     d4 + d6*c5;
        0,                 0,                 0,      1];

    % Ma tran T0_6 giai tich
    r11 =  c1*(c23*(c4*c5*c6 - s4*s6) - s23*s5*c6) + s1*(s4*c5*c6 + c4*s6);
    r21 =  s1*(c23*(c4*c5*c6 - s4*s6) - s23*s5*c6) - c1*(s4*c5*c6 + c4*s6);
    r31 = -s23*(c4*c5*c6 - s4*s6) - c23*s5*c6;

%% 
    r12 = -c1*(c23*(c4*c5*s6 + s4*c6) - s23*s5*s6) + s1*(-s4*c5*s6 + c4*c6);
    r22 = -s1*(c23*(c4*c5*s6 + s4*c6) - s23*s5*s6) - c1*(-s4*c5*s6 + c4*c6);
    r32 =  s23*(c4*c5*s6 + s4*c6) + c23*s5*s6;

    r13 = -c1*(c23*c4*s5 + s23*c5) - s1*s4*s5;
    r23 = -s1*(c23*c4*s5 + s23*c5) + c1*s4*s5;
    r33 =  s23*c4*s5 - c23*c5;

    px  = c1*(L1*c2 + a3*c23 - d4*s23 - d6*(s23*c5 + c23*c4*s5)) - d6*s1*s4*s5;
    py  = s1*(L1*c2 + a3*c23 - d4*s23 - d6*(s23*c5 + c23*c4*s5)) + d6*c1*s4*s5;
    pz  = L0 - L1*s2 - a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5);

    T0_6_ana = [ ...
        r11, r12, r13, px;
        r21, r22, r23, py;
        r31, r32, r33, pz;
        0,   0,   0,   1];

    % Toa do theo theta
    r_th = L1*c2 + a3*c23 - d4*s23 - d6*(s23*c5 + c23*c4*s5);
    p_th = [r_th*c1 - d6*s1*s4*s5;
            r_th*s1 + d6*c1*s4*s5;
            L0 - L1*s2 - a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5)];

    % Toa do truc tiep theo q
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4); q5 = q(5);
    r_q = L1*sin(q2) + a3*sin(q2+q3) + d4*cos(q2+q3) ...
          + d6*(cos(q2+q3)*cos(q5) - sin(q2+q3)*cos(q4)*sin(q5));
    p_q = [r_q*cos(q1) - d6*sin(q1)*sin(q4)*sin(q5);
           r_q*sin(q1) + d6*cos(q1)*sin(q4)*sin(q5);
           L0 + L1*cos(q2) + a3*cos(q2+q3) - d4*sin(q2+q3) ...
           - d6*(cos(q2+q3)*cos(q4)*sin(q5) + sin(q2+q3)*cos(q5))];

    % Cap nhat sai so lon nhat
    err_T01 = max(err_T01, max(abs(T0_1_num(:) - T0_1_ana(:))));
    err_T12 = max(err_T12, max(abs(T1_2_num(:) - T1_2_ana(:))));
    err_T23 = max(err_T23, max(abs(T2_3_num(:) - T2_3_ana(:))));
    err_T34 = max(err_T34, max(abs(T3_4_num(:) - T3_4_ana(:))));
    err_T45 = max(err_T45, max(abs(T4_5_num(:) - T4_5_ana(:))));
    err_T56 = max(err_T56, max(abs(T5_6_num(:) - T5_6_ana(:))));

    err_T02 = max(err_T02, max(abs(T0_2_num(:) - T0_2_ana(:))));
    err_T03 = max(err_T03, max(abs(T0_3_num(:) - T0_3_ana(:))));
    err_T35 = max(err_T35, max(abs(T3_5_num(:) - T3_5_ana(:))));
    err_T36 = max(err_T36, max(abs(T3_6_num(:) - T3_6_ana(:))));
    err_T06 = max(err_T06, max(abs(T0_6_num(:) - T0_6_ana(:))));

    err_p_th = max(err_p_th, max(abs(T0_6_num(1:3,4) - p_th)));
    err_p_q  = max(err_p_q,  max(abs(T0_6_num(1:3,4) - p_q)));
end

fprintf('=== KET QUA KIEM TRA TREN %d BO GOC NGAU NHIEN ===\n', N);
names = {'0T_1','1T_2','2T_3','3T_4','4T_5','5T_6', ...
         '0T_2','0T_3','3T_5','3T_6','0T_6','p(theta)','p(q)'};
errs  = [err_T01, err_T12, err_T23, err_T34, err_T45, err_T56, ...
         err_T02, err_T03, err_T35, err_T36, err_T06, err_p_th, err_p_q];

for i = 1:length(names)
    if errs(i) < 1e-10
        status = 'PASS';
    else
        status = 'FAIL';
    end
    fprintf('%-10s : max error = %.3e  [%s]\n', names{i}, errs(i), status);
end

% In thu nghiem cho bo mac dinh trong bao cao: q = [30 45 -30 0 0 0], d4 = 0
q_test = deg2rad([30, 45, -30, 0, 0, 0]);
T_test = dh_mat(q_test(1), L0, 0, -pi/2) * ...
         dh_mat(q_test(2)-pi/2, 0, L1, 0) * ...
         dh_mat(q_test(3), 0, a3, -pi/2) * ...
         dh_mat(q_test(4), 0, 0, pi/2) * ...
         dh_mat(q_test(5), 0, 0, -pi/2) * ...
         dh_mat(q_test(6), d6, 0, 0);
fprintf('\n=== THU NGHIEM BO MAC DINH q = [30 45 -30 0 0 0], d4 = 0 ===\n');
disp(T_test);
fprintf('Toa do dau cong tac (mm): xE = %.3f, yE = %.3f, zE = %.3f\n', ...
    T_test(1,4), T_test(2,4), T_test(3,4));