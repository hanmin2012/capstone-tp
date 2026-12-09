function [cl, who] = tp_clearance(x, W, P)
% TP_CLEARANCE  선체 사각형(4.9 x 2.46)과 가장 가까운 물체 사이 거리 [m]. 0 이하면 접촉.
L = P.hull_L/2; B = P.hull_B/2; psi = x(3);
s = linspace(-1,1,9);
pts = [ L*ones(1,9) -L*ones(1,9) L*s L*s ; B*s B*s B*ones(1,9) -B*ones(1,9)];
Rm = [cos(psi) -sin(psi); sin(psi) cos(psi)];
pw = Rm*pts + [x(1); x(2)];
cl = 1e9; who = 0;
C = W.circ;
for k = 1:size(C,1)
    % 원 중심 → 선체 좌표
    q = Rm' * ([C(k,1); C(k,2)] - [x(1); x(2)]);
    dxq = max(abs(q(1)) - L, 0); dyq = max(abs(q(2)) - B, 0);
    d = sqrt(dxq^2 + dyq^2) - C(k,3);
    if d < cl, cl = d; who = C(k,4); end
end
R = W.rect;
for k = 1:size(R,1)
    dn = max(max(R(k,1) - pw(1,:), 0), pw(1,:) - R(k,2));
    de = max(max(R(k,3) - pw(2,:), 0), pw(2,:) - R(k,4));
    dn = max(dn, 0); de = max(de, 0);
    d = min(sqrt(dn.^2 + de.^2));
    if d < cl, cl = d; who = 10 + R(k,5); end
end
end
