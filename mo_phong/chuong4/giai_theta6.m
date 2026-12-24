function t = giai_theta6(F, g)
%GIAI_THETA6  Tim moi nghiem cua F(theta6) = 0 tren mot nhanh.
%  F: ham f(theta6) cua khop_theo_theta6, NaN khi P ngoai tam voi
%  g: cac nut theta6 (rad), xep tang dan
%  t: cac nghiem (rad), co the trung nhau o hai doan ke nhau
%  Khi truc T trung truc S, F khong phu thuoc theta6: vo so nghiem hoac vo nghiem

tuy = optimset('TolX', eps);
f = F(g);
if max(f) - min(f) < 1e-9                      % f la hang so
    t = zeros(1, max(abs(f)) < 1e-9);          % f = 0: chon theta6 = 0, khac 0: vo nghiem
    return
end

% Nut trung nghiem: |f| gan 0 va nho nhat so voi hai nut ben canh
v = [inf, abs(f), inf];
v(isnan(v)) = inf;
t = g(v(2:end-1) < 1e-11 & v(2:end-1) <= min(v(1:end-2), v(3:end)));

% Nghiem don: f doi dau giua hai nut
for i = find(f(1:end-1).*f(2:end) < 0)
    t(end+1) = fzero(F, g([i, i+1]), tuy);
end

% Hai nghiem sat nhau hoac nghiem kep: |f| co cuc tieu, f khong doi dau
for i = 2:numel(g)-1
    s = sign(f(i));
    v = s*f(i-1:i+1);
    if ~(all(v > 0) && v(2) <= min(v))
        continue
    end
    [tm, vm] = fminbnd(@(x) s*F(x), g(i-1), g(i+1), tuy);
    if vm < -1e-11
        t(end+1) = fzero(F, [g(i-1), tm], tuy);
        t(end+1) = fzero(F, [tm, g(i+1)], tuy);
    elseif vm < 1e-11
        t(end+1) = tm;
    end
end
end
