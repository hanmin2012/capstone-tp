function nav = tp_nav(lat, lon, qx, qy, qz, qw, vx, vy, wz, P)
%#codegen
% TP_NAV  GPS 위경도 + 오도메트리 자세·속도 → NED 항법값  nav = [x_n y_n psi u v r]
%   위치 : GPS(안테나) → 원점 기준 북·동 [m] → 선수각만큼 돌린 0.85 m 를 더해 선체 중심으로 (실습 1-2)
%   자세 : 오도메트리 쿼터니언(ENU, 선체 FLU) → ENU yaw → NED psi = pi/2 - yaw
%   속도 : 오도메트리 twist(child frame = 선체 FLU) → u = vx, v = -vy, r = -wz  [추측: twist 가 선체 틀이라고 봄]
yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));
psi = tp_wrap(pi/2 - yaw);
xa = (lat - P.lat0) * pi/180 * P.RM;
ya = (lon - P.lon0) * pi/180 * P.RN * cos(P.lat0*pi/180);
% 안테나는 선체 중심에서 앞쪽 ant_x(-0.85) 에 있음 → 중심 = 안테나 - ant_x*[cos psi, sin psi]
xn = xa - P.ant_x * cos(psi);
yn = ya - P.ant_x * sin(psi);
nav = [xn, yn, psi, vx, -vy, -wz];
end
