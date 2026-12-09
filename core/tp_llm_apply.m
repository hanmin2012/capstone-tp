function P = tp_llm_apply(P, f)
% TP_LLM_APPLY  F1 — LLM 이 만든 임무 명령(results/f1_llm/tp_llm_cmd.json)을 P 에 넣음.
%   setup.m 맨 위 TP_USE_LLM = true 일 때만 불림 (기본 false → 본 임무와 똑같음).
%   파일은 ai/f1_llm/tp_llm_mission.py "지시문" 이 만듦. 값은 파이썬 쪽에서 이미 안전 검증(범위·부표 여유)을 거쳤고
%   여기서 한 번 더 범위를 봄. 바뀐 값은 차트 Parameter(P_START · P_WP1H_* · P_DWELL …)로 Stateflow 에 들어감.
if nargin < 2
    f = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'f1_llm', 'tp_llm_cmd.json');
end
if ~exist(f, 'file')
    warning('[F1] %s 가 없음 — python3 ai/f1_llm/tp_llm_mission.py "지시" 를 먼저. 기본 임무로 감', f);
    return;
end
J = jsondecode(fileread(f));
q = J.params;
fprintf('[F1] 지시: "%s"  (%s, %s)\n', J.text, J.source, J.time);
if isfield(q, 'dock_target_col') && any(q.dock_target_col == 1:5), P.dock_target_col = q.dock_target_col; end
if isfield(q, 'dock_target_shp') && any(q.dock_target_shp == 1:3), P.dock_target_shp = q.dock_target_shp; end
if isfield(q, 'start_state') && any(q.start_state == [1 3 10 14 16])
    P.start_state = q.start_state;
    % 오프라인판은 그 상태가 시작하는 자리에 배를 놓음 (가재보판은 tp_init_run 이 1 로 되돌림)
    S0 = [1 P.start; 3 4.0 -2.6 0; 10 16.5 -8.6 -pi/2; 14 7.0 -36.0 pi; 16 -11.5 -23.0 pi];
    P.start = S0(S0(:,1) == P.start_state, 2:4);
end
if isfield(q, 'wp1_hold_off') && norm(q.wp1_hold_off) >= 2.5 && norm(q.wp1_hold_off) <= 4.5
    P.wp1_hold_pt = P.wp1 + reshape(q.wp1_hold_off, 1, 2);
end
if isfield(q, 'wp2_hold_off') && norm(q.wp2_hold_off) >= 2.5 && norm(q.wp2_hold_off) <= 4.5
    P.wp2_hold_pt = P.wp2 + reshape(q.wp2_hold_off, 1, 2);
    P.path(P.path_n(4), :, 4) = P.wp2_hold_pt;     % 경로 4 의 끝점도 같이
    P.path(P.path_n(4)+1:end, 1, 4) = P.wp2_hold_pt(1); P.path(P.path_n(4)+1:end, 2, 4) = P.wp2_hold_pt(2);
end
if isfield(q, 'dock_dwell') && q.dock_dwell >= 3 && q.dock_dwell <= 20, P.dock_dwell = q.dock_dwell; end
if isfield(q, 'speed_scale') && q.speed_scale >= 0.6 && q.speed_scale <= 1.2
    P.seg_U = P.seg_U * q.speed_scale;
    P.orbit_U = P.orbit_U * q.speed_scale;
end
fprintf('[F1] 적용 → 표식 색 %d 모양 %d · 시작 상태 %d · WP1 정지점 (%.1f, %.1f) · WP2 (%.1f, %.1f) · 머묾 %.0f s · 속력 %s\n', ...
    P.dock_target_col, P.dock_target_shp, P.start_state, P.wp1_hold_pt, P.wp2_hold_pt, P.dock_dwell, mat2str(P.seg_U, 3));
end
