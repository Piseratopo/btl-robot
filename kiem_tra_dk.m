%% KIEM TRA CONG THUC GIAI TICH DONG HOC THUAN ROBOT YASKAWA MPX2600
clear; clc;

% Ham tao ma tran D-H chuan tu (theta, d, a, alpha)
dh_mat = @(th, d, a, al) [ ...
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
    0,        sin(al),          cos(al),         d;
    0,        0,                0,               1];

% Tham so hinh hoc chuan cua Yaskawa MPX2600 (mm)
L0 = 600.0;   % Tu mat de den truc khop L
L1 = 1000.0;  % Tu truc khop L den truc khop U (canh tay duoi)
a3 = 0.0;     % Truc U va truc R cat nhau
d4 = 1000.0;  % Tu truc khop U den tam co tay P-point (O4 = O5)
d6 = 180.0;   % Tu tam co tay P-point den mat bich gan dung cu (O6)

% TODO: Bo sung kiem tra cong thuc giai tich sau khi chot bang D-H Chuong 2
fprintf('=== KHOI TAO THAM SO HINH HOC ROBOT YASKAWA MPX2600 ===\n');
fprintf('L0 = %.1f mm, L1 = %.1f mm, a3 = %.1f mm, d4 = %.1f mm, d6 = %.1f mm\n', ...
    L0, L1, a3, d4, d6);
