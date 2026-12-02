%% KIEM TRA CONG THUC GIAI TICH MA TRAN JACOBY ROBOT MPXL2600
clear; clc;
rng(42);

dh_mat = @(th, d, a, al) [ ...
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
    0,        sin(al),          cos(al),         d;
    0,        0,                0,               1];

% Tham so hinh hoc kiem thu (cho d4 ~= 0 de kiem tra du moi so hang)
L0 = 757.6;
L1 = 1144.0;
a3 = 1100.0;
d4 = 150.0;
d6 = 469.0;

N = 1000;
err_T46 = 0; err_T26 = 0; err_T16 = 0;
err_JH  = 0; err_J_vs_JH = 0; err_J_vs_geo = 0; err_J_vs_fd = 0;

for k = 1:N
    q = (2*rand(1, 6) - 1) * pi;

    % --- A. Tinh bang nhan ma tran D-H ---
    A = cell(1, 6);
    A{1} = dh_mat(q(1),        L0, 0,  -pi/2);
    A{2} = dh_mat(q(2) - pi/2, 0,  L1,  0);
    A{3} = dh_mat(q(3),        0,  a3, -pi/2);
    A{4} = dh_mat(q(4),        d4, 0,   pi/2);
    A{5} = dh_mat(q(5),        0,  0,  -pi/2);
    A{6} = dh_mat(q(6),        d6, 0,   0);

    % Cac ma tran iT_6 (i = 0..5 -> luu o T_to_6{1..6})
    T_to_6 = cell(1, 6);
    T_to_6{6} = A{6};
    for i = 5:-1:1
        T_to_6{i} = A{i} * T_to_6{i + 1};
    end

    % Tinh JH bang cong thuc so tu iT_6
    JH_num = zeros(6, 6);
    for i = 1:6
        T = T_to_6{i};
        nx = T(1,1); ny = T(2,1); nz = T(3,1);
        ox = T(1,2); oy = T(2,2); oz = T(3,2);
        ax = T(1,3); ay = T(2,3); az = T(3,3);
        px = T(1,4); py = T(2,4);

        JH_num(:, i) = [ ...
            ny*px - nx*py;
            oy*px - ox*py;
            ay*px - ax*py;
            nz; oz; az];
    end
    R0_6 = T_to_6{1}(1:3, 1:3);
    J_num = [R0_6, zeros(3); zeros(3), R0_6] * JH_num;

    % Tinh Jacoby hinh hoc J_geo = [z_{i-1} x (p_6 - p_{i-1}); z_{i-1}]
    T0_i = eye(4);
    p0_all = zeros(3, 6);
    z0_all = zeros(3, 6);
    for i = 1:6
        p0_all(:, i) = T0_i(1:3, 4);
        z0_all(:, i) = T0_i(1:3, 3);
        T0_i = T0_i * A{i};
    end
    p6 = T0_i(1:3, 4);
    J_geo = zeros(6, 6);
    for i = 1:6
        J_geo(:, i) = [cross(z0_all(:, i), p6 - p0_all(:, i)); z0_all(:, i)];
    end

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

    T4_6_ana = [ ...
        c5*c6, -c5*s6, -s5, -d6*s5;
        s5*c6, -s5*s6,  c5,  d6*c5;
       -s6,    -c6,     0,   0;
        0,      0,      0,   1];

    T2_6_ana = [ ...
        c3*(c4*c5*c6 - s4*s6) - s3*s5*c6, -c3*(c4*c5*s6 + s4*c6) + s3*s5*s6, -c3*c4*s5 - s3*c5, c3*(a3 - d6*c4*s5) - s3*(d4 + d6*c5);
        s3*(c4*c5*c6 - s4*s6) + c3*s5*c6, -s3*(c4*c5*s6 + s4*c6) - c3*s5*s6, -s3*c4*s5 + c3*c5, s3*(a3 - d6*c4*s5) + c3*(d4 + d6*c5);
       -s4*c5*c6 - c4*s6,                  s4*c5*s6 - c4*c6,                  s4*s5,             d6*s4*s5;
        0,                                 0,                                 0,                 1];

    T1_6_ana = [ ...
        c23*(c4*c5*c6 - s4*s6) - s23*s5*c6, -c23*(c4*c5*s6 + s4*c6) + s23*s5*s6, -c23*c4*s5 - s23*c5, L1*c2 + c23*(a3 - d6*c4*s5) - s23*(d4 + d6*c5);
        s23*(c4*c5*c6 - s4*s6) + c23*s5*c6, -s23*(c4*c5*s6 + s4*c6) - c23*s5*s6, -s23*c4*s5 + c23*c5, L1*s2 + s23*(a3 - d6*c4*s5) + c23*(d4 + d6*c5);
       -s4*c5*c6 - c4*s6,                    s4*c5*s6 - c4*c6,                   s4*s5,              d6*s4*s5;
        0,                                   0,                                  0,                  1];

    % Ma tran JH giai tich
    JH11 = -(s4*c5*c6 + c4*s6)*(L1*c2 + a3*c23 - d4*s23) + d6*(s23*(c4*c5*s6 + s4*c6) + c23*s5*s6);
    JH21 =  (s4*c5*s6 - c4*c6)*(L1*c2 + a3*c23 - d4*s23) + d6*(s23*(c4*c5*c6 - s4*s6) + c23*s5*c6);
    JH31 =  s4*s5*(L1*c2 + a3*c23 - d4*s23);
    JH41 = -s23*(c4*c5*c6 - s4*s6) - c23*s5*c6;
    JH51 =  s23*(c4*c5*s6 + s4*c6) + c23*s5*s6;
    JH61 =  s23*c4*s5 - c23*c5;

    JH12 =  (L1*c3 + a3)*s5*c6 + (L1*s3 - d4)*(c4*c5*c6 - s4*s6) + d6*(s4*c5*s6 - c4*c6);
    JH22 = -(L1*c3 + a3)*s5*s6 - (L1*s3 - d4)*(c4*c5*s6 + s4*c6) + d6*(s4*c5*c6 + c4*s6);
    JH32 =  (L1*c3 + a3)*c5 - (L1*s3 - d4)*c4*s5;
    JH42 = -s4*c5*c6 - c4*s6;
    JH52 =  s4*c5*s6 - c4*c6;
    JH62 =  s4*s5;

    JH13 =  a3*s5*c6 - d4*(c4*c5*c6 - s4*s6) + d6*(s4*c5*s6 - c4*c6);
    JH23 = -a3*s5*s6 + d4*(c4*c5*s6 + s4*c6) + d6*(s4*c5*c6 + c4*s6);
    JH33 =  a3*c5 + d4*c4*s5;
    JH43 = -s4*c5*c6 - c4*s6;
    JH53 =  s4*c5*s6 - c4*c6;
    JH63 =  s4*s5;

    JH_ana = [ ...
        JH11, JH12, JH13, -d6*s5*s6, -d6*c6, 0;
        JH21, JH22, JH23, -d6*s5*c6,  d6*s6, 0;
        JH31, JH32, JH33,  0,         0,     0;
        JH41, JH42, JH43,  s5*c6,    -s6,    0;
        JH51, JH52, JH53, -s5*s6,    -c6,    0;
        JH61, JH62, JH63,  c5,        0,     1];

    % Ma tran J giai tich cuoi cung
    J11 = -s1*(L1*c2 + a3*c23 - d4*s23 - d6*(s23*c5 + c23*c4*s5)) - d6*c1*s4*s5;
    J21 =  c1*(L1*c2 + a3*c23 - d4*s23 - d6*(s23*c5 + c23*c4*s5)) - d6*s1*s4*s5;

    J12 =  c1*(-L1*s2 - a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5));
    J22 =  s1*(-L1*s2 - a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5));
    J32 = -L1*c2 - a3*c23 + d4*s23 + d6*(s23*c5 + c23*c4*s5);

    J13 =  c1*(-a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5));
    J23 =  s1*(-a3*s23 - d4*c23 + d6*(s23*c4*s5 - c23*c5));
    J33 = -a3*c23 + d4*s23 + d6*(s23*c5 + c23*c4*s5);

    J14 =  d6*s5*(c1*c23*s4 - s1*c4);
    J24 =  d6*s5*(s1*c23*s4 + c1*c4);
    J34 = -d6*s23*s4*s5;

    J15 =  d6*(c1*(s23*s5 - c23*c4*c5) - s1*s4*c5);
    J25 =  d6*(s1*(s23*s5 - c23*c4*c5) + c1*s4*c5);
    J35 =  d6*(s23*c4*c5 + c23*s5);
    J45 =  c1*c23*s4 - s1*c4;
    J55 =  s1*c23*s4 + c1*c4;
    J65 = -s23*s4;

    J46 = -c1*(c23*c4*s5 + s23*c5) - s1*s4*s5;
    J56 = -s1*(c23*c4*s5 + s23*c5) + c1*s4*s5;
    J66 =  s23*c4*s5 - c23*c5;

    J_ana = [ ...
        J11, J12, J13, J14,      J15, 0;
        J21, J22, J23, J24,      J25, 0;
        0,   J32, J33, J34,      J35, 0;
        0,  -s1, -s1, -c1*s23,   J45, J46;
        0,   c1,  c1, -s1*s23,   J55, J56;
        1,   0,   0,  -c23,      J65, J66];

    % Kiem tra vi phan so cho 3 hang dau J(1:3, :)
    h = 1e-6;
    J_fd = zeros(3, 6);
    for j = 1:6
        qp = q; qp(j) = qp(j) + h;
        qm = q; qm(j) = qm(j) - h;
        Tp = dh_mat(qp(1),L0,0,-pi/2)*dh_mat(qp(2)-pi/2,0,L1,0)*dh_mat(qp(3),0,a3,-pi/2)* ...
             dh_mat(qp(4),d4,0,pi/2)*dh_mat(qp(5),0,0,-pi/2)*dh_mat(qp(6),d6,0,0);
        Tm = dh_mat(qm(1),L0,0,-pi/2)*dh_mat(qm(2)-pi/2,0,L1,0)*dh_mat(qm(3),0,a3,-pi/2)* ...
             dh_mat(qm(4),d4,0,pi/2)*dh_mat(qm(5),0,0,-pi/2)*dh_mat(qm(6),d6,0,0);
        J_fd(:, j) = (Tp(1:3, 4) - Tm(1:3, 4)) / (2*h);
    end

    % Cap nhat sai so lon nhat
    err_T46     = max(err_T46,     max(abs(T_to_6{5}(:) - T4_6_ana(:))));
    err_T26     = max(err_T26,     max(abs(T_to_6{3}(:) - T2_6_ana(:))));
    err_T16     = max(err_T16,     max(abs(T_to_6{2}(:) - T1_6_ana(:))));
    err_JH      = max(err_JH,      max(abs(JH_num(:) - JH_ana(:))));
    err_J_vs_JH = max(err_J_vs_JH, max(abs(J_num(:)  - J_ana(:))));
    err_J_vs_geo= max(err_J_vs_geo,max(abs(J_geo(:)  - J_ana(:))));
    err_J_vs_fd = max(err_J_vs_fd, max(abs(J_fd(:)   - reshape(J_ana(1:3,:),[],1))));
end

fprintf('=== KET QUA KIEM TRA JACOBY TREN %d BO GOC NGAU NHIEN ===\n', N);
names = {'4T_6', '2T_6', '1T_6', 'JH', 'J vs R*JH', 'J vs Geo', 'J(1:3) vs FD'};
errs  = [err_T46, err_T26, err_T16, err_JH, err_J_vs_JH, err_J_vs_geo, err_J_vs_fd];
tols  = [1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-6];

for i = 1:length(names)
    if errs(i) < tols(i)
        st = 'PASS';
    else
        st = 'FAIL';
    end
    fprintf('%-13s : max error = %.3e  [%s]\n', names{i}, errs(i), st);
end