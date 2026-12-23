function [T06, T] = dong_hoc_thuan(theta, p)
%DONG_HOC_THUAN  Dong hoc thuan robot 6 khop quay theo bang D-H chuan.
%   theta : 6 goc khop (rad);  p : thong so tu thong_so_mpx2600 (m, rad)
%   T06   : ma tran 4x4 cua he {6} so voi he {0} (vi tri tinh bang m)
%   T     : mang 4x4x7, T(:,:,i+1) la ma tran cua he {i} so voi he {0}

T = zeros(4, 4, 7);
T(:,:,1) = eye(4);
for i = 1:6
    ct = cos(theta(i));    st = sin(theta(i));
    ca = cos(p.alpha(i));  sa = sin(p.alpha(i));
    A = [ct, -st*ca,  st*sa, p.a(i)*ct;
         st,  ct*ca, -ct*sa, p.a(i)*st;
         0,   sa,     ca,    p.d(i);
         0,   0,      0,     1];
    T(:,:,i+1) = T(:,:,i)*A;
end
T06 = T(:,:,7);
end
