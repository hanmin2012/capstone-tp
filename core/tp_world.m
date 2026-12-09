function W = tp_world(P)
% TP_WORLD  오프라인 인지 흉내·접촉 검사에 쓰는 월드 도형 (NED). 가재보판 제어에는 쓰지 않음.
%   W.circ = [n e r type]   type: 1 게이트부표 2 WP부표 3 탐색부표 4 돔 5 기둥 6 장애물게이트부표
%   W.rect = [n0 n1 e0 e1 type]  type: 1 차단벽 2 도크벽
c = zeros(0,4);
for i = 1:size(P.gate_c,1)
    c(end+1,:) = [P.gate_c(i,1) P.gate_c(i,2)+4.5 P.buoy_r 1]; %#ok<AGROW> % 빨강(동)
    c(end+1,:) = [P.gate_c(i,1) P.gate_c(i,2)-4.5 P.buoy_r 1]; %#ok<AGROW> % 초록(서)
end
c(end+1,:) = [P.wp1 0.5 2];  c(end+1,:) = [P.wp2 0.5 2];        % 주황 부표 반지름 [추측]
for i = 1:3, c(end+1,:) = [P.buoy_c(i,:) P.buoy_r 3]; end %#ok<AGROW>
for i = 1:size(P.dome,1), c(end+1,:) = [P.dome(i,:) P.dome_r 4]; end %#ok<AGROW>
for i = 1:size(P.pillar,1), c(end+1,:) = [P.pillar(i,:) P.pillar_r 5]; end %#ok<AGROW>
c(end+1,:) = [-10 -30 P.buoy_r 6]; c(end+1,:) = [-20 -30 P.buoy_r 6];
c(end+1,:) = [-34 -70 P.buoy_r 6]; c(end+1,:) = [-44 -70 P.buoy_r 6];
W.circ = c;
r = zeros(0,5);
for i = 1:4
    r(end+1,:) = [P.wall_n0(i) P.wall_n1(i) P.wall_e(i)-P.wall_t/2 P.wall_e(i)+P.wall_t/2 1]; %#ok<AGROW>
end
r(end+1,:) = [29.5 30.1 -13.2 13.2 2];
for e = [-12.9 -4.3 4.3 12.9]
    r(end+1,:) = [22.5 30.1 e-0.3 e+0.3 2]; %#ok<AGROW>
end
W.rect = r;
% 가상경계선 (진입구·종료구를 뺀 선분들) [n0 e0 n1 e1]
W.rope = [ -8 -30  -8 -70;     % 북변
          -46 -30 -46 -70;     % 남변
           -8 -30  -9 -30;     % 동변 (진입구 북 -21~-9 를 뺌)
          -21 -30 -46 -30;
           -8 -70 -33 -70;     % 서변 (종료구 북 -45~-33 을 뺌)
          -45 -70 -46 -70];
end
