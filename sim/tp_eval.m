function S = tp_eval(L, P, W, verbose)
% TP_EVAL  주행 기록으로 채점표(요구조건 4장) 항목을 셈. 오프라인 검증·가재보 주행 둘 다 씀.
%   L : tp_ref_sim 결과, 또는 tp_log_from_sim(out) 로 바꾼 Simulink 기록
%   접촉 판정은 오프라인 도형(tp_world)으로 한 것임 — 가재보에서는 /vrx/contacts 로 따로 셈
if nargin < 3 || isempty(W), W = tp_world(P); end
if nargin < 4, verbose = true; end
t = L.t; x = L.x; ms = L.mstate; n = x(:,1); e = x(:,2); psi = x(:,3);
S = struct();
S.finished = any(ms == 17);
% 완료 시간 = 종료(Finish) 상태에 든 시각. 모델을 멈춘 시각(t(end))이 아님 — 가재보판은 StopTime 이 inf 라 손으로 멈춤
if S.finished, S.T_total = t(find(ms == 17, 1)); else, S.T_total = t(end); end

% ---- A1 게이트 6 쌍 (순서대로 중심선 통과)
gp = zeros(1,6); last = 0;
for i = 1:6
    gn = P.gate_c(i,1); gc = P.gate_c(i,2);
    k = find(n(1:end-1) < gn & n(2:end) >= gn, 1);
    if ~isempty(k) && k > last && abs(e(k) - gc) < 4.5 - P.buoy_r
        gp(i) = 1; last = k;
    end
end
S.gates = gp; S.A1 = sum(gp);

% ---- A2·A3 위치유지
S.wp1_ring = any(L.jd(:,1) < P.wp_R & ms == 2);  S.wp1_ok = any(L.jd(:,3) > 0.5);
S.wp2_ring = any(L.jd(:,4) < P.wp_R & ms == 15); S.wp2_ok = any(L.jd(:,6) > 0.5);
S.A2 = 2*S.wp1_ring + 2*S.wp1_ok;  S.A3 = 2*S.wp2_ring + 2*S.wp2_ok;

% ---- A4 도킹 + B3 순수 옆걸음
tc = P.dock_target_col; tsh = P.dock_target_shp;
if isfield(L, 'vin') && isfield(P, 'voice_on') && P.voice_on > 0.5 && any(ms == 5)   % 가산 F3: 음성으로 바꾼 지정 표식
    tc = L.vin(find(ms == 5, 1), 2); tsh = L.vin(find(ms == 5, 1), 3);
end
tb = find(P.placard_col == tc & P.placard_shp == tsh, 1);
if isempty(tb), tb = 0; end
k5 = find(ms == 5, 1);
if isempty(k5), bay_sel = 0; else, bay_sel = L.bay(k5,2); end
S.bay_target = tb; S.bay_sel = bay_sel;
be = 0; if bay_sel > 0, be = P.bay_e(bay_sel); end
inb = abs(e - be) < P.bay_w/2 - P.hull_L/2 + 0.05 & n > P.bay_in_n + P.hull_B/2 & n < 29.5 - P.hull_B/2 & ms == 8;
spd = sqrt(x(:,4).^2 + x(:,5).^2);
S.berth_ok = any(inb & spd < 0.1);
S.A4 = 4*(bay_sel == tb && tb > 0) + 4*S.berth_ok;
cr = ms >= 7 & ms <= 9;
if any(cr)
    S.crab_psi_err_max = max(abs(tp_wrap(psi(cr) - P.dock_psi))) * 180/pi;
    S.crab_u_max = max(abs(x(cr,4)));
    vv = abs(x(cr,5)) > 0.3;
    S.crab_v_gt03_s = longest_run(vv) * P.Ts;
    S.crab_sway_rms = sqrt(mean((L.ref(cr,3) - x(cr,5)).^2));
else
    S.crab_psi_err_max = NaN; S.crab_u_max = NaN; S.crab_v_gt03_s = 0; S.crab_sway_rms = NaN;
end
S.B3 = 2*(S.crab_psi_err_max <= 5) + 2*(S.crab_u_max <= 0.25) + 2*(S.crab_v_gt03_s >= 2);

% ---- A5 탐색 3 색 (1 회전 + 방향)
st = [11 12 13]; S.orbit_turns = zeros(1,3); S.orbit_dir = zeros(1,3); a5 = 0; b2 = 1;
for i = 1:3
    kk = find(ms == st(i));
    if numel(kk) > 2
        b = unwrap(atan2(e(kk) - P.buoy_c(i,2), n(kk) - P.buoy_c(i,1)));
        tot = b(end) - b(1);
        S.orbit_turns(i) = abs(tot)/(2*pi); S.orbit_dir(i) = sign(tot);
        ok1 = abs(tot) >= 2*pi*0.98; ok2 = sign(tot) == P.buoy_dir(i);
        a5 = a5 + 2*ok1 + 1*(ok1 && ok2);
        b2 = b2 && ok1 && ok2;
    else
        b2 = 0;
    end
end
S.A5 = a5; S.B2 = 4*b2;

% ---- A6 장애물회피 (오프라인 도형 기준 접촉) + 가상경계선
ko = find(ms == 16);
cl = L.clear; S.min_clear_all = min(cl(~isnan(cl)));
if ~isempty(ko)
    c6 = cl(ko); c6 = c6(~isnan(c6));
    S.min_clear_obs = min(c6);
    S.contacts_obs = sum(diff([0; c6 < 0]) == 1);
else
    S.min_clear_obs = NaN; S.contacts_obs = NaN;
end
cc = cl(~isnan(cl));
S.contacts_all = sum(diff([0; cc < 0]) == 1);
S.geofence_cross = 0;
for k = 1:numel(n)-1
    for j = 1:size(W.rope,1)
        if seg_x([n(k) e(k)], [n(k+1) e(k+1)], W.rope(j,1:2), W.rope(j,3:4))
            S.geofence_cross = S.geofence_cross + 1;
        end
    end
end
S.A6 = (S.geofence_cross == 0) * max(0, 9 - 3*S.contacts_obs) * ~isempty(ko) * S.finished;

% ---- B
S.A = S.A1 + S.A2 + S.A3 + S.A4 + S.A5 + S.A6;
allok = S.A1 == 6 && S.wp1_ok && S.wp2_ok && S.A4 == 8 && S.B2 == 4 && S.A6 == 9 && S.finished;
S.B1 = 8*allok;
S.B4 = (S.T_total <= 900) + (S.T_total <= 450);
S.B = S.B1 + S.B2 + S.B3 + S.B4;

% ---- D4~D7 성능 (RMS)
% 선수 돌림(6)과 종료 뒤 정지(17)는 뺌 — 종료 뒤 멈춰 있는 시간이 길수록 RMS 가 작아 보이는 것을 막음
steady = tp_steady_mask(t, ms, L.stat(:,6)) & ms ~= 6 & ms ~= 17;
S.rms_psi = sqrt(mean(tp_wrap(L.ref(steady,1) - psi(steady)).^2)) * 180/pi;
mv = ismember(ms, [1 3 10 11 12 13 14 16]);
S.rms_u = sqrt(mean((L.ref(mv,2) - x(mv,4)).^2));
S.rms_v = S.crab_sway_rms;
ph = (ms == 2 & L.jd(:,1) < P.wp_R) | (ms == 15 & L.jd(:,4) < P.wp_R);
S.rms_pos = sqrt(mean((L.ref(ph,5) - n(ph)).^2 + (L.ref(ph,6) - e(ph)).^2));
S.D_perf = (S.rms_psi <= P.rms_psi_ok) + (S.rms_u <= P.rms_u_ok) + (S.rms_v <= P.rms_v_ok) + (S.rms_pos <= P.rms_pos_ok);

% ---- 구간별 시각 (상태 전이 로그)
S.translog = L.translog;
if verbose, print_summary(S, L); end
end

function r = longest_run(b)
r = 0; c = 0;
for i = 1:numel(b)
    if b(i), c = c + 1; r = max(r, c); else, c = 0; end
end
end

function h = seg_x(p1, p2, q1, q2)
d = @(a,b,c) (b(1)-a(1))*(c(2)-a(2)) - (b(2)-a(2))*(c(1)-a(1));
h = (d(p1,p2,q1)*d(p1,p2,q2) < 0) && (d(q1,q2,p1)*d(q1,q2,p2) < 0);
end

function print_summary(S, L)
fprintf('\n===== 주행 요약 (%.1f s, 완주 %d) =====\n', S.T_total, S.finished);
fprintf('상태 전이 로그:\n');
for i = 1:size(S.translog,1)
    j = S.translog(i,2);
    fprintf('  t=%7.1f s  -> %2d %-13s %s\n', S.translog(i,1), j, L.names{j}, L.label_kr{j});
end
fprintf('A1 게이트      : %s  (%d/6)\n', mat2str(S.gates), S.A1);
fprintf('A2 WP1         : 링 %d · 5초 %d  (%d/4)\n', S.wp1_ring, S.wp1_ok, S.A2);
fprintf('A3 WP2         : 링 %d · 5초 %d  (%d/4)\n', S.wp2_ring, S.wp2_ok, S.A3);
fprintf('A4 도킹        : 지정 베이 %d · 고른 베이 %d · 베이 안 정지 %d  (%d/8)\n', S.bay_target, S.bay_sel, S.berth_ok, S.A4);
fprintf('B3 옆걸음      : 자세오차 최대 %.2f deg · |u| 최대 %.3f m/s · |v|>0.3 연속 %.1f s  (%d/6)\n', ...
    S.crab_psi_err_max, S.crab_u_max, S.crab_v_gt03_s, S.B3);
fprintf('A5 탐색        : 회전수 %s · 방향 %s  (%d/9), B2 %d/4\n', mat2str(S.orbit_turns,3), mat2str(S.orbit_dir), S.A5, S.B2);
fprintf('A6 장애물      : 최소여유 %.2f m · 접촉 %d · 경계이탈 %d  (%d/9)\n', S.min_clear_obs, S.contacts_obs, S.geofence_cross, S.A6);
fprintf('   전 구간 최소여유 %.2f m · 접촉 %d\n', S.min_clear_all, S.contacts_all);
fprintf('A 합계 %d/40 · B 합계 %d/20 (B1 %d, B4 %d)\n', S.A, S.B, S.B1, S.B4);
fprintf('RMS: 헤딩 %.2f deg · surge %.3f m/s · sway(옆걸음) %.3f m/s · 위치(위치유지) %.3f m  → 성능 %d/4\n', ...
    S.rms_psi, S.rms_u, S.rms_v, S.rms_pos, S.D_perf);
end
