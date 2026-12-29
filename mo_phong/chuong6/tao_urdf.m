function tao_urdf(tep, p)
%TAO_URDF  Ghi mo hinh MPX2600 ra tep URDF de nap vao Simscape Multibody
%  tep: ten tep .urdf;  p: tu thong_so_dong_luc
%  He cua khau i trong URDF la he {i-1} sau khi quay theta_i quanh z(i-1);
%  he {i} cua bang D-H lech them Trans_z(d)*Trans_x(a)*Rot_x(alpha).
%  Vo robot: vo_de.stl, vo_khau1.stl ... vo_khau6.stl (met, do tao_vo_robot.py dung
%  gan dung theo Fig. 5-3 cua hang), goc toa do trung he cua khau. Vo chi de hien thi;
%  khoi luong, quan tinh khai bao rieng.

f = fopen(tep, 'w');
if f < 0
    error('Khong ghi duoc tep %s', tep);
end
fprintf(f, '<?xml version="1.0"?>\n<robot name="mpx2600">\n');

% Hai khau ke nhau khac mau de thay ro mat khop
mau = [0.05 0.36 0.78; 0.66 0.80 0.94; 0.05 0.36 0.78; 0.82 0.83 0.85; 0.95 0.55 0.10; 0.30 0.31 0.34];

% De co dinh
fprintf(f, '  <link name="de">\n%s  </link>\n', vo('de', [0.30 0.31 0.34]));

a = p.a;
d = p.d;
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
    fprintf(f, '    </inertial>\n%s  </link>\n', vo(sprintf('khau%d', i), mau(i, :)));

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

function s = vo(ten, mau)
% Vo hien thi cua mot khau: tep vo_<ten>.stl, mau RGB
s = sprintf(['    <visual>\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n' ...
    '      <geometry><mesh filename="vo_%s.stl"/></geometry>\n' ...
    '      <material name="mau_%s"><color rgba="%.2f %.2f %.2f 1"/></material>\n    </visual>\n'], ten, ten, mau);
end
