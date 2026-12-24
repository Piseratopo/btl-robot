function h = ve_quy_dao(t, q, dq, ddq, E, r, p)
%VE_QUY_DAO  Do thi goc, toc do, gia toc cua sau khop va duong di cua mat bich.
%  t: thoi gian (s);  q, dq, ddq: tu quy_dao_bac3 (rad, s);  E: tam mat bich (mm)
%  r: tu rang_buoc_quy_dao;  p: tu thong_so_mpx2600;  h: hai hinh ve

r2d = 180/pi;
Y = {q*r2d, dq*r2d, ddq*r2d};
ten = {'Goc (do)', 'Toc do (do/s)', 'Gia toc (do/s^2)'};
nhom = {'Khop 1-3', 'Khop 4-6'};
mau = [0 0.45 0.74; 0.85 0.33 0.1; 0.2 0.55 0.2];

h(1) = figure(1);
set(h(1), 'Position', [40, 60, 900, 700]);
clf;
for k = 1:3
    for n = 0:1
        subplot(3, 2, 2*k - 1 + n);
        hold on;
        for i = 1:3
            plot(t, Y{k}(:, 3*n + i), 'Color', mau(i, :), 'LineWidth', 1.5);
        end
        hold off;
        grid on;
        box on;
        xlim([0, t(end)]);
        ylabel(ten{k});
        if k == 1
            title(nhom{n + 1});
            legend(sprintf('\\theta_%d', 3*n + 1), sprintf('\\theta_%d', 3*n + 2), sprintf('\\theta_%d', 3*n + 3), 'Location', 'best');
        elseif k == 2
            title(sprintf('Cho phep: %s do/s', strtrim(sprintf('%.0f ', r.w_cp(3*n + (1:3))*r2d))));
        else
            xlabel('t (s)');
        end
    end
end

h(2) = figure(2);
set(h(2), 'Position', [500, 60, 800, 640]);
clf;
hold on;
ve_robot(q(1, :), [0.6 0.6 0.6], p);
ve_robot(q(end, :), [0.2 0.2 0.2], p);
plot3(E(:, 1), E(:, 2), E(:, 3), 'r', 'LineWidth', 2);
plot3(E([1, end], 1), E([1, end], 2), E([1, end], 3), 'b--');
text(E(1, 1), E(1, 2), E(1, 3) - 120, 'A');
text(E(end, 1), E(end, 2), E(end, 3) - 120, 'B');
hold off;
grid on;
axis equal;
view(35, 20);
xlabel('x_0 (mm)');
ylabel('y_0 (mm)');
zlabel('z_0 (mm)');
title('Duong di cua tam mat bich E');
drawnow;
end

function ve_robot(q, mau, p)
[~, T] = dong_hoc_thuan(q, p);
O = 1000*reshape(T(1:3, 4, :), 3, 7);          % goc cac he {0}..{6} (mm)
plot3(O(1, :), O(2, :), O(3, :), '-o', 'Color', mau, 'LineWidth', 3, 'MarkerSize', 4);
end
