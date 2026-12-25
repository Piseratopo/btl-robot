function tao_urdf(tep, p)
%TAO_URDF  Ghi mo hinh MPX2600 ra tep URDF de nap vao Simscape Multibody
%  tep: ten tep .urdf;  p: tu thong_so_dong_luc
%  He cua khau i trong URDF la he {i-1} sau khi quay theta_i quanh z(i-1);
%  he {i} cua bang D-H lech them Trans_z(d)*Trans_x(a)*Rot_x(alpha).
%  Khoi hinh hoc chi de hien thi; khoi luong, quan tinh khai bao rieng.

f = fopen(tep, 'w');
if f < 0
    error('Khong ghi duoc tep %s', tep);
end
fprintf(f, '<?xml version="1.0"?>\n<robot name="mpx2600">\n');
fprintf(f, '  <material name="xam"><color rgba="0.75 0.75 0.78 1"/></material>\n');
fprintf(f, '  <material name="xanh"><color rgba="0.10 0.35 0.70 1"/></material>\n');

% De co dinh
fprintf(f, '  <link name="de">\n%s  </link>\n', hinh([0 0 0], [0 0 0.25], 0.26, 'xam'));

% Hai dau va ban kinh khoi hien thi (m), trong he cua khau i
a = p.a;
d = p.d;
P1 = [0 0 0.25; 0 0 0; 0 0 0; 0 0 -0.25; 0 0 0; 0 0 0];
P2 = [0 0 d(1); a(2) 0 0; 0 0 0; 0 0 0; 0 0 d(5); 0 0 d(6)];
P1(3, :) = [0 0.15 0];                         % khau 3: truc doc la -y cua he URDF
P2(3, :) = [0 -(d(4) - 0.25) 0];
P1(4, 3) = d(4) - 0.25;
P2(4, 3) = d(4);
bk = [0.22, 0.11, 0.10, 0.09, 0.07, 0.05];
mau = {'xanh', 'xam', 'xanh', 'xam', 'xanh', 'xam'};

for i = 1:6
    % Trong tam va quan tinh: he {i} -> he cua khau i
    al = p.alpha(i);
    Rx = [1 0 0; 0 cos(al) -sin(al); 0 sin(al) cos(al)];
    c = [a(i); 0; d(i)] + Rx*p.rc(:, i);
    I = Rx*p.I(:, :, i)*Rx.';
    fprintf(f, '  <link name="khau%d">\n    <inertial>\n', i);
    fprintf(f, '      <origin xyz="%.12g %.12g %.12g" rpy="0 0 0"/>\n', c);
    fprintf(f, '      <mass value="%.12g"/>\n', p.m(i));
    fprintf(f, '      <inertia ixx="%.12g" iyy="%.12g" izz="%.12g" ixy="%.12g" ixz="%.12g" iyz="%.12g"/>\n', ...
        I(1,1), I(2,2), I(3,3), I(1,2), I(1,3), I(2,3));
    fprintf(f, '    </inertial>\n%s  </link>\n', hinh(P1(i, :), P2(i, :), bk(i), mau{i}));

    % Khop i quay quanh z(i-1)
    if i == 1
        cha = 'de';
        o = [0, 0, 0, 0];
    else
        cha = sprintf('khau%d', i - 1);
        o = [a(i-1), 0, d(i-1), p.alpha(i-1)];
    end
    fprintf(f, '  <joint name="khop%d" type="continuous">\n', i);
    fprintf(f, '    <parent link="%s"/>\n    <child link="khau%d"/>\n', cha, i);
    fprintf(f, '    <origin xyz="%.12g %.12g %.12g" rpy="%.12g 0 0"/>\n    <axis xyz="0 0 1"/>\n  </joint>\n', o);
end
fprintf(f, '</robot>\n');
fclose(f);
end

function s = hinh(P1, P2, r, mau)
% Hinh tru ban kinh r noi P1 voi P2 (truc tru cua URDF la z)
v = P2 - P1;
n = norm(v);
nghieng = acos(v(3)/n);                        % goc giua truc tru va z
huong = atan2(v(2), v(1));
s = sprintf(['    <visual>\n      <origin xyz="%.6g %.6g %.6g" rpy="0 %.12g %.12g"/>\n' ...
    '      <geometry><cylinder radius="%.4g" length="%.6g"/></geometry>\n' ...
    '      <material name="%s"/>\n    </visual>\n'], (P1 + P2)/2, nghieng, huong, r, n, mau);
end
