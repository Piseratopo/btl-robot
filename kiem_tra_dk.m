%% KIEM TRA CONG THUC GIAI TICH DONG HOC THUAN ROBOT YASKAWA MPX2600
clear; clc;

% Ham tao ma tran D-H chuan tu (theta, d, a, alpha)
dh_mat = @(th, d, a, al) [ ...
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
    0,        sin(al),          cos(al),         d;
    0,        0,                0,               1];

% Tham so hinh hoc chuan cua Yaskawa MPX2600 (mm) - co tay rong 3 truc nghieng 60 deg
L0 = 600.0;                  % Tu mat de den truc khop L
L1 = 1000.0;                 % Tu truc khop L den truc khop U (canh tay duoi)
a3 = 0.0;                    % Truc U va truc R cat nhau
d4 = 1000.0;                 % Tu truc khop U den diem P (giao truc R-B)
alpha_wrist = deg2rad(60);   % Goc nghieng giua R-B va B-T
d5 = 98.7 / sin(alpha_wrist); % Doan doc truc B giua giao R-B va giao B-T (~114.0 mm)
d6 = 180.0 - d5 * cos(alpha_wrist); % Tu giao B-T den mat bich dung cu (~123.0 mm)

% TODO: Bo sung kiem tra cong thuc giai tich sau khi chot bang D-H Chuong 2
fprintf('=== KHOI TAO THAM SO HINH HOC ROBOT YASKAWA MPX2600 ===\n');
fprintf('L0 = %.1f, L1 = %.1f, a3 = %.1f, d4 = %.1f, d5 = %.1f, d6 = %.1f (mm)\n', ...
    L0, L1, a3, d4, d5, d6);
