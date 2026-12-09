function xdot = tp_dynamics(x, F, dist, P)
%#codegen
% TP_DYNAMICS  오프라인판 3자유도 운동방정식. x = [x_n y_n psi u v r], F = [F_L F_R F_B]
%   계수는 tp_params 의 [추측] 값 (실습 문서의 실측 끝속도에 맞춘 것). 가재보판에서는 쓰지 않음.
psi = x(3); u = x(4); v = x(5); r = x(6);
X = F(1) + F(2) + dist(1);
Y = F(3) + dist(2);
N = (F(1) - F(2))*P.lx + F(3)*P.lb + dist(3);
du = (X + P.m22*v*r - P.Xu*u - P.Xuu*abs(u)*u) / P.m11;
dv = (Y - P.m11*u*r - P.Yv*v - P.Yvv*abs(v)*v) / P.m22;
dr = (N - (P.m22 - P.m11)*u*v - P.Nr*r - P.Nrr*abs(r)*r) / P.m33;
dn = u*cos(psi) - v*sin(psi);
de = u*sin(psi) + v*cos(psi);
xdot = [dn, de, r, du, dv, dr];
end
