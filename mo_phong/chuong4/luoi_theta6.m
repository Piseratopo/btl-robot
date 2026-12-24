function [g, tS] = luoi_theta6(T06, p)
%LUOI_THETA6  Cac nut chia khoang theta6 de tim nghiem.
%  g : nut cach deu 1 do, them cac nut dac biet:
%      - nut day dan quanh bien cua mien tam voi (b = +-1, tay duoi thang hoac gap het),
%        vi o do theta3 thay doi theo can bac hai cua khoang cach den bien
%      - nut day dan quanh cho P gan truc S (theta1 thay doi nhanh)
%  tS: cac theta6 ma P nam tren truc S (theta1 khong xac dinh tu P)

h = pi/180;
g = -pi - h : h : pi + h;
day = 10.^(-10:0.2:-1.8);                      % rad, 1e-10 den 0.9 do
day = [-day, 0, day];

% |P - O1|^2 = |C|^2 + r^2 - 2*r*(C.n*sin(theta6) + C.o*cos(theta6)), r = d5*sin(alpha5)
r = p.d5*sin(p.alpha(5));
C = T06(1:3, 4) - (p.d6 + p.d5*cos(p.alpha(5)))*T06(1:3, 3) - [0; 0; p.d1];
x = C.'*T06(1:3, 2);
y = C.'*T06(1:3, 1);
R = hypot(x, y);
dl = atan2(y, x);
them = [dl + day, dl + pi + day];               % P xa nhat va gan nhat
for l = [p.a2 + p.d4, p.a2 - p.d4]
    k = (C.'*C + r^2 - l^2)/(2*r);
    if abs(k) < R
        them = [them, dl + acos(k/R) + day, dl - acos(k/R) + day];
    end
end

% Cho P gan truc S nhat
tS = [];
[~, ~, p1] = khop_theo_theta6(g, 1, T06, p);
tuy = optimset('TolX', eps);
for i = 2:numel(g)-1
    if p1(i) < 0.01 && p1(i) <= min(p1(i-1), p1(i+1))
        D = @(t) khoang_cach(t, T06, p);
        [t, dmin] = fminbnd(D, g(i-1), g(i+1), tuy);
        if D(g(i)) < dmin
            t = g(i);
            dmin = D(t);
        end
        them = [them, t + day];
        if dmin < 1e-9
            tS(end+1) = t;
        end
    end
end
them = pi - mod(pi - them, 2*pi);
g = unique([g, them]);
end

function p1 = khoang_cach(t, T06, p)
[~, ~, p1] = khop_theo_theta6(t, 1, T06, p);
end
