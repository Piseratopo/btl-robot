function [Q, tS] = dong_hoc_nguoc(T06, p)
%DONG_HOC_NGUOC  Moi nghiem dong hoc nguoc
%  Dau vao:
%    T06 : ma tran 4x4 cho truoc (m)
%    p   : thong so, tu thong_so_mpx2600
%  Dau ra:
%    Q   : kx6 (rad), moi hang mot nghiem,
%          goc trong (-pi, pi], chua xet
%          gioi han khop
%    tS  : cac theta6 lam P nam tren truc S

[g, tS] = luoi_theta6(T06, p);
Q = zeros(0, 6);

% Hai nhanh: dau e cua cos(theta3)
for e = [1, -1]
    F = @(t) khop_theo_theta6(t, e, T06, p);
    t = giai_theta6(F, g);     % F(t) = 0

    % P sat truc S: tinh rieng o duoi
    for ti = tS
        d = mod(t - ti + pi, 2*pi) - pi;
        t(abs(d) < 1e-9) = [];
    end

    % theta1..theta5 theo theta6
    for ti = t
        [~, q] = F(ti);
        Q(end+1, :) = q.';
    end
    for ti = tS
        q = nghiem_truc_S(ti, e, T06, p);
        Q = [Q; q];
    end
end

% Nhanh theta1 + 180 do
Q2 = [Q(:,1) + pi, pi - Q(:,2), ...
      pi - Q(:,3), Q(:,4) + pi, Q(:,5:6)];
Q = [Q; Q2];
Q = pi - mod(pi - Q, 2*pi);    % ve (-pi, pi]

% The lai dong hoc thuan de loai nghiem sai,
% bo cac nghiem trung nhau
giu = zeros(0, 6);
for i = 1:size(Q, 1)
    T = dong_hoc_thuan(Q(i,:), p);
    if max(max(abs(T - T06))) > 1e-7
        continue
    end
    trung = false;
    for j = 1:size(giu, 1)
        d = giu(j,:) - Q(i,:);
        d = abs(mod(d + pi, 2*pi) - pi);
        trung = trung || max(d) < 1e-6;
    end
    if ~trung
        giu(end+1, :) = Q(i,:);
    end
end
Q = giu;
end
