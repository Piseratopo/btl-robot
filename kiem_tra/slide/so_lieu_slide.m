function so_lieu_slide()
%SO_LIEU_SLIDE  Tinh lai so lieu va thu cac cong thuc in tren 4 slide bo sung (slide 6, 9, 11, 15)
%  Chay trong MATLAB/Octave: so_lieu_slide.  Dung cac ham cua mo_phong; don vi m, rad, kg.
goc = fileparts(fileparts(fileparts(mfilename('fullpath'))));
for c = [2 3 6]
    addpath(fullfile(goc, 'mo_phong', sprintf('chuong%d', c)));
end
p = thong_so_mpx2600();
A = [0 90 0 90 0 0]*pi/180;
B = [30 60 45 30 60 45]*pi/180;
T06_A = dong_hoc_thuan(A, p)
T06_B = dong_hoc_thuan(B, p)
[J, JH] = ma_tran_jacoby(B, p)
[~, H, ~, G0] = dong_luc_hoc(A, zeros(1, 6), zeros(1, 6), thong_so_dong_luc(0));
[~, ~, ~, G15] = dong_luc_hoc(A, zeros(1, 6), zeros(1, 6), thong_so_dong_luc(15));
fprintf('H (kg.m^2):\n');
fprintf('%10.4f%10.4f%10.4f%10.4f%10.4f%10.4f\n', H.');
fprintf('G 0 kg, 15 kg (N.m):\n');
fprintf('%10.2f%10.2f%10.2f%10.2f%10.2f%10.2f\n', G0, G15);

e = zeros(1, 4);                               % p_E; nghiem goc; cot 5, 6 cua JH; J voi dao ham so
r3 = sqrt(3);
for n = 1:1000
    q = (2*rand(1, 6) - 1)*pi;
    [T, TT] = dong_hoc_thuan(q, p);
    c = cos(q);  s = sin(q);
    c23 = cos(q(2) + q(3));  s23 = sin(q(2) + q(3));
    k1 = p.d5/2 + p.d6*(1 + 3*c(5))/4;
    k2 = r3/2*p.d5 + r3/4*p.d6*(1 - c(5));
    k3 = r3/2*p.d6;
    r = p.a2*c(2) + p.d4*s23;
    E = [c(1)*r + k1*c(1)*s23 + k2*(s(1)*c(4) - c(1)*c23*s(4)) + k3*s(5)*(c(1)*c23*c(4) + s(1)*s(4));
         s(1)*r + k1*s(1)*s23 - k2*(s(1)*c23*s(4) + c(1)*c(4)) + k3*s(5)*(s(1)*c23*c(4) - c(1)*s(4));
         p.d1 + p.a2*s(2) - p.d4*c23 - k1*c23 - k2*s23*s(4) + k3*s23*c(4)*s(5)];
    e(1) = max(e(1), max(abs(E - T(1:3, 4))));

    % Dong hoc dao: biet theta6, chon nhanh theta1 va dau c3 cua q
    z4 = r3/2*(s(6)*T(1:3, 1) + c(6)*T(1:3, 2)) + T(1:3, 3)/2;
    P = T(1:3, 4) - p.d6*T(1:3, 3) - p.d5*z4;
    dau = 1;
    if r < 0
        dau = -1;
    end
    t1 = atan2(dau*P(2), dau*P(1));
    p1 = P(1)*cos(t1) + P(2)*sin(t1);
    p2 = P(3) - p.d1;
    b = (p1^2 + p2^2 - p.a2^2 - p.d4^2)/(2*p.a2*p.d4);
    cc = sign(c(3))*sqrt(max(0, 1 - b^2));
    t3 = atan2(b, cc);
    t2 = atan2((p.a2 + p.d4*b)*p2 + p.d4*cc*p1, (p.a2 + p.d4*b)*p1 - p.d4*cc*p2);
    g = cos(t1)*z4(1) + sin(t1)*z4(2);
    f = sin(t2 + t3)*g - cos(t2 + t3)*z4(3) - 1/2;
    t4 = atan2(-cos(t2 + t3)*g - sin(t2 + t3)*z4(3), sin(t1)*z4(1) - cos(t1)*z4(2));
    Ti = @(i) TT(:, :, i)\TT(:, :, i + 1);     % A_i
    A5 = Ti(4)\(TT(:, :, 4)\(T/Ti(6)));
    d = [t1 t2 t3 t4 atan2(A5(2, 1), A5(1, 1))] - q(1:5);
    if abs(r) > 1e-2 && abs(c(3)) > 1e-2       % bo vung ky di
        e(2) = max([e(2), abs(sin(d/2)), abs(f)]);
    end

    [Jq, JHq] = ma_tran_jacoby(q, p);
    cot = [r3/2*p.d6*c(6), -r3/2*p.d6*s(6), 0, r3/2*s(6), r3/2*c(6), 1/2; 0 0 0 0 0 1].';
    e(3) = max(e(3), max(max(abs(JHq(:, 5:6) - cot))));
    for i = 1:6
        h = zeros(1, 6);
        h(i) = 1e-5;
        D = (dong_hoc_thuan(q + h, p) - dong_hoc_thuan(q - h, p))/2e-5;
        e(4) = max(e(4), max(abs(D(1:3, 4) - Jq(1:3, i))));
    end
end
fprintf('Sai lech lon nhat, 1000 tu the: p_E %.1e m; cong thuc goc %.1e; cot 5-6 cua JH %.1e; J voi dao ham so %.1e\n', e);
if any(e > [1e-12, 1e-8, 1e-12, 1e-8])
    error('KHONG DAT');
end
fprintf('DAT\n');
end
