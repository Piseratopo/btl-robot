function [JH, detJ] = jacoby_giai_tich(q, p)
%JACOBY_GIAI_TICH  J_H va det(J) theo cong thuc
%  rut gon cua bao cao (khong nhan ma tran D-H)
%  q: 6 goc khop (rad), p: thong so (m, rad)

c2 = cos(q(2));  c3 = cos(q(3));
s3 = sin(q(3));  c4 = cos(q(4));
s4 = sin(q(4));  c5 = cos(q(5));
s5 = sin(q(5));  c6 = cos(q(6));
s6 = sin(q(6));  h = sqrt(3)/2;
c23 = cos(q(2) + q(3));
s23 = sin(q(2) + q(3));

% Ma tran huong 3R6 va vecto w cua co tay
k = (c5 + 3)/4;
m = h*(c5 - 1)/2;
u1 = [c4*c5 - s4*s5/2;
      s4*c5 + c4*s5/2;
      -h*s5];
u2 = [-c4*s5/2 - s4*k;
      -s4*s5/2 + c4*k;
      -m];
u3 = [h*c4*s5 + s4*m;
      h*s4*s5 - c4*m;
      (1 + 3*c5)/4];
r = [c6*u1 + s6*u2, -s6*u1 + c6*u2, u3];
w = p.d5*[-h*s4; h*c4; 1/2] ...
    + p.d6*u3 + [0; 0; p.d4];

% Cot 1, 2, 3
m1 = c23*r(1,:) + s23*r(3,:);
ro = p.a2*c2 + c23*w(1) + s23*w(3);
v3 = r(1,:)*w(3) - r(3,:)*w(1);
v2 = v3 + p.a2*(s3*r(1,:) - c3*r(3,:));
J1 = [m1*w(2) - r(2,:)*ro, ...
      s23*r(1,:) - c23*r(3,:)].';
J2 = [v2, r(2,:)].';
J3 = [v3, r(2,:)].';

% Cot 4, 5, 6
g1 = h/2*(p.d6 - (2*p.d5 + p.d6)*c5);
g2 = h/2*(p.d5 + 2*p.d6)*s5;
J4 = [g1*c6 + g2*s6;
      -g1*s6 + g2*c6;
      -3/4*p.d5*s5;
      -h*s5*c6 + h/2*(1 - c5)*s6;
      h*s5*s6 + h/2*(1 - c5)*c6;
      (1 + 3*c5)/4];
J5 = [h*p.d6*c6; -h*p.d6*s6; 0;
      h*s6; h*c6; 1/2];
J6 = [0; 0; 0; 0; 0; 1];
JH = [J1, J2, J3, J4, J5, J6];

% Dinh thuc
rP = p.a2*c2 + p.d4*s23;
b1 = (2*p.d4*c3 + sqrt(3)*p.d5*s3*s4)*rP;
b2 = p.d5*c3*(p.d4*s23 + p.a2*c2*s4^2);
b3 = 2*p.a2*p.d5*c2*c3*s4*c4*c5;
detJ = -3/8*p.a2*(s5*(b1 + b2) - b3);
end
