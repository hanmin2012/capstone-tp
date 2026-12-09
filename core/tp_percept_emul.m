function [gate, plac, srch, sec] = tp_percept_emul(x, W, P)
% TP_PERCEPT_EMUL  오프라인판에서 ROS 2 인지 노드가 낼 값을 월드 도형으로 흉내냄.
%   가재보판에서는 이 함수 대신 /tp/* 토픽이 들어옴 (ros2_ws/src/tp_perception).
%   gate = [valid brg]   plac = [n c1 s1 b1 c2 s2 b2 c3 s3 b3]   srch = [valid col brg]   sec = 1x72
xn = x(1); yn = x(2); psi = x(3);
fov = 40*pi/180;
% ---- 게이트: 아직 안 지난 첫 게이트의 적·녹 한 쌍
gate = [0 0];
for i = 1:size(P.gate_c,1)
    g = P.gate_c(i,:);
    if g(1) > xn + 3
        br = tp_wrap(atan2(g(2)+4.5-yn, g(1)-xn) - psi);
        bg = tp_wrap(atan2(g(2)-4.5-yn, g(1)-xn) - psi);
        d = norm(g - [xn yn]);
        if abs(br) < fov && abs(bg) < fov && d < 25
            gate = [1, (br+bg)/2];
        end
        break;
    end
end
% ---- 표식
plac = zeros(1,10); n = 0;
for i = 1:3
    pn = P.placard_n; pe = P.bay_e(i);
    b = tp_wrap(atan2(pe-yn, pn-xn) - psi); d = norm([pn pe]-[xn yn]);
    if abs(b) < fov && d < 25
        n = n + 1;
        s = P.placard_shp(i);
        if d > 14 && s == 1, s = 2; end      % 멀리서 삼각형을 원형으로 잘못 보는 것을 흉내 (문서 7-2)
        plac(2+3*(n-1):4+3*(n-1)) = [P.placard_col(i) s b];
    end
end
plac(1) = n;
% ---- 탐색 부표: 화각 안의 가장 큰(가까운) 것
srch = [0 0 0]; best = 1e9;
for i = 1:3
    b = tp_wrap(atan2(P.buoy_c(i,2)-yn, P.buoy_c(i,1)-xn) - psi);
    d = norm(P.buoy_c(i,:) - [xn yn]);
    if abs(b) < fov && d < 40 && d < best
        best = d; srch = [1 P.buoy_col(i) b];
    end
end
% ---- 라이다 섹터 (선수 앞 0.7 m 에서 쏨), 섹터마다 광선 3 개
NS = P.nsec; dth = 2*pi/NS;
lx = xn + 0.7*cos(psi); ly = yn + 0.7*sin(psi);
ang = -pi + ((1:3*NS) - 0.5) * dth/3;
a = psi + ang;
dx = cos(a); dy = sin(a);
rng = P.lidar_max * ones(size(a));
C = W.circ;
for k = 1:size(C,1)
    ox = C(k,1) - lx; oy = C(k,2) - ly; rr = C(k,3);
    tc = ox*dx + oy*dy;
    d2 = ox^2 + oy^2 - tc.^2;
    hit = (tc > 0) & (d2 < rr^2);
    th = tc - sqrt(max(rr^2 - d2, 0));
    if C(k,4) == 4 || C(k,4) == 2 || C(k,4) == 3
        hit = hit & (th > 2.0);         % 라이다가 높아 2 m 안쪽의 낮은 물체는 안 보임 (문서 7-7)
    end
    rng(hit) = min(rng(hit), max(th(hit), 0));
end
R = W.rect;
for k = 1:size(R,1)
    t1 = (R(k,1) - lx) ./ dx; t2 = (R(k,2) - lx) ./ dx;
    t3 = (R(k,3) - ly) ./ dy; t4 = (R(k,4) - ly) ./ dy;
    tmin = max(min(t1,t2), min(t3,t4));
    tmax = min(max(t1,t2), max(t3,t4));
    hit = (tmax >= tmin) & (tmax > 0);
    tt = max(tmin, 0);
    rng(hit) = min(rng(hit), tt(hit));
end
rng(rng < P.lidar_min) = P.lidar_max;
sec = min(reshape(rng, 3, NS), [], 1);
end
