function D = tp_mission_def()
% TP_MISSION_DEF  Stateflow 미션 차트의 정의 — 상태·진입 동작·전이 조건을 표 하나로 둠.
%   build_tp.m 이 이 표로 Stateflow 차트를 그리고,
%   sim/tp_fsm_step.m 가 같은 표를 해석해 Octave/MATLAB 만으로 폐루프 검증을 함.
%   → 차트와 검증 코드가 어긋날 수 없음.
%
%   차트 관례 (8주차): Classic · MATLAB 액션 언어 · Discrete · Ts = 0.05 s
%   전이 조건은 "> 0.5" 로 씀. 같은 상태의 전이는 위에 적은 것이 먼저 검사됨.
%   after(T,sec) 는 그 상태에 들어온 뒤 T 초.
%
%   mstate 번호 = 아래 상태 차례 (GCS 의 모드 글자와 로그가 이 번호를 씀)

D.inputs  = {'seg_done','dist_tgt','spd','psi_err','orbit_deg','wp1_t','wp2_t', ...
             'bay_ok','bay_e','xn','yn','psi','v_run'};
D.outputs = {'mstate','gmode','seg','tgt_n','tgt_e','psi_hold','vmax', ...
             'orb_n','orb_e','orb_dir','orb_id','paused'};
D.out_init = [1 1 1 0 0 0 1   0 0 1 0 0];
% 가산 F3 (음성 시작·중단): 차트 맨 위는 두 상태 — Run(아래 17 상태 + 히스토리 분기점) 과 Paused.
%   v_run < 0.5 이면 Run → Paused: 지금 자리·선수각에 정지 유지 (안전), 하던 출력은 sv_* 에 보관
%   v_run > 0.5 이면 Paused → Run 의 히스토리: 멈췄던 상태로 돌아가고 보관한 출력을 되돌림
%   음성을 안 쓰면 v_run 은 늘 1 → Paused 에 들어가지 않음 (본 임무와 똑같음)
D.locals = {'sv_g','sv_n','sv_e','sv_psi','sv_v'};
D.pause_entry = 'paused=1; sv_g=gmode; sv_n=tgt_n; sv_e=tgt_e; sv_psi=psi_hold; sv_v=vmax; gmode=2; tgt_n=xn; tgt_e=yn; psi_hold=psi; vmax=P_VHOLD;';
D.pause_exit  = 'paused=0; gmode=sv_g; tgt_n=sv_n; tgt_e=sv_e; psi_hold=sv_psi; vmax=sv_v;';

% 차트 Parameter (같은 이름의 워크스페이스 변수로 풀림 — setup.m 이 tp_export_chart_params 로 만듦)
D.params = { ...
 'P_WP1H_N','P.wp1_hold_pt(1)';  'P_WP1H_E','P.wp1_hold_pt(2)';  'P_WP1_PSI','P.wp1_psi';
 'P_WP2H_N','P.wp2_hold_pt(1)';  'P_WP2H_E','P.wp2_hold_pt(2)';  'P_WP2_PSI','P.wp2_psi';
 'P_HOLD_T','P.wp_hold + P.hold_extra';  'P_HOLD_TMAX','90';
 'P_VHOLD','P.vmax_hold';
 'P_LOOK_N','P.dock_look_pt(1)'; 'P_LOOK_E','P.dock_look_pt(2)'; 'P_LOOK_T','P.dock_look_T';
 'P_FRONT_N','P.dock_front_n';  'P_BERTH_N','P.dock_berth_n';  'P_EXIT_N','P.dock_exit_n';
 'P_DOCK_PSI','P.dock_psi';  'P_CRAB_V','P.crab_vmax';  'P_DWELL','P.dock_dwell';
 'P_RED_N','P.buoy_c(1,1)';  'P_RED_E','P.buoy_c(1,2)';  'P_RED_DIR','P.buoy_dir(1)';
 'P_GRN_N','P.buoy_c(2,1)';  'P_GRN_E','P.buoy_c(2,2)';  'P_GRN_DIR','P.buoy_dir(2)';
 'P_YLW_N','P.buoy_c(3,1)';  'P_YLW_E','P.buoy_c(3,2)';  'P_YLW_DIR','P.buoy_dir(3)';
 'P_ORB_DONE','P.orbit_deg_done';
 'P_YX_N','(P.path(1,1,4)-P.buoy_c(3,1))/norm(P.path(1,1:2,4)-P.buoy_c(3,:))';   % 노랑 → WP2 첫 점 방향 (단위벡터)
 'P_YX_E','(P.path(1,2,4)-P.buoy_c(3,2))/norm(P.path(1,1:2,4)-P.buoy_c(3,:))';
 'P_FIN_N','P.path(P.path_n(5),1,5)';  'P_FIN_E','P.path(P.path_n(5),2,5)';
 'P_START','P.start_state' };
% 시작 상태 (가산 F1: LLM 이 고를 수 있음). 기본 전이 → 분기점 → [P_START == k] 인 상태, 아니면 GateFollow
D.start_states = [3 10 14 16];

S = {};
%        이름            진입 동작                                                  전이 { 조건 , 다음 상태 }
S(end+1,:) = {'GateFollow', 'gmode=1; seg=1; vmax=1;', ...
    {'seg_done > 0.5', 'HoldWP1'}};
S(end+1,:) = {'HoldWP1', 'gmode=2; tgt_n=P_WP1H_N; tgt_e=P_WP1H_E; psi_hold=P_WP1_PSI; vmax=P_VHOLD;', ...
    {'wp1_t >= P_HOLD_T', 'ToDock'; 'after(P_HOLD_TMAX,sec)', 'ToDock'}};
S(end+1,:) = {'ToDock', 'gmode=1; seg=2; vmax=1;', ...
    {'seg_done > 0.5', 'DockLook'}};
S(end+1,:) = {'DockLook', 'gmode=2; tgt_n=P_LOOK_N; tgt_e=P_LOOK_E; psi_hold=0; vmax=P_VHOLD;', ...
    {'bay_ok > 0.5 && after(2,sec)', 'DockApproach'; 'after(P_LOOK_T,sec)', 'DockApproach'}};
S(end+1,:) = {'DockApproach', 'gmode=2; tgt_n=P_FRONT_N; tgt_e=bay_e; psi_hold=0; vmax=P_VHOLD;', ...
    {'dist_tgt < 0.5 && spd < 0.15', 'DockRotate'}};
S(end+1,:) = {'DockRotate', 'gmode=2; psi_hold=P_DOCK_PSI; vmax=P_VHOLD;', ...
    {'psi_err < 0.06 && spd < 0.12 && dist_tgt < 0.6 && after(3,sec)', 'DockCrabIn'}};
S(end+1,:) = {'DockCrabIn', 'gmode=2; tgt_n=P_BERTH_N; vmax=P_CRAB_V;', ...
    {'dist_tgt < 0.35 && spd < 0.1', 'DockStay'}};
S(end+1,:) = {'DockStay', 'gmode=2; vmax=P_CRAB_V;', ...
    {'after(P_DWELL,sec)', 'DockCrabOut'}};
S(end+1,:) = {'DockCrabOut', 'gmode=2; tgt_n=P_EXIT_N; vmax=P_CRAB_V;', ...
    {'dist_tgt < 0.6', 'ToRed'}};
S(end+1,:) = {'ToRed', 'gmode=1; seg=3; vmax=1;', ...
    {'seg_done > 0.5', 'OrbitRed'}};
S(end+1,:) = {'OrbitRed', 'gmode=3; orb_n=P_RED_N; orb_e=P_RED_E; orb_dir=P_RED_DIR; orb_id=1;', ...
    {'orbit_deg >= P_ORB_DONE', 'OrbitGreen'}};
S(end+1,:) = {'OrbitGreen', 'gmode=3; orb_n=P_GRN_N; orb_e=P_GRN_E; orb_dir=P_GRN_DIR; orb_id=2;', ...
    {'orbit_deg >= P_ORB_DONE', 'OrbitYellow'}};
S(end+1,:) = {'OrbitYellow', 'gmode=3; orb_n=P_YLW_N; orb_e=P_YLW_E; orb_dir=P_YLW_DIR; orb_id=3;', ...
    {'orbit_deg >= P_ORB_DONE && ((xn-P_YLW_N)*P_YX_N + (yn-P_YLW_E)*P_YX_E > 0.5*sqrt((xn-P_YLW_N)^2 + (yn-P_YLW_E)^2) || orbit_deg >= P_ORB_DONE + 300)', 'ToWP2'}};
% ↑ 노랑을 다 돈 뒤에도 WP2 쪽(±60°) 자리에 왔을 때만 빠짐 — 반대쪽에서 빠지면 WP2 로 꺾다 노랑 부표에 걸렸음 (가재보 바람·파도)
S(end+1,:) = {'ToWP2', 'gmode=1; seg=4; vmax=1;', ...
    {'seg_done > 0.5', 'HoldWP2'}};
S(end+1,:) = {'HoldWP2', 'gmode=2; tgt_n=P_WP2H_N; tgt_e=P_WP2H_E; psi_hold=P_WP2_PSI; vmax=P_VHOLD;', ...
    {'wp2_t >= P_HOLD_T', 'Avoid'; 'after(P_HOLD_TMAX,sec)', 'Avoid'}};
S(end+1,:) = {'Avoid', 'gmode=1; seg=5; vmax=1;', ...
    {'seg_done > 0.5', 'Finish'}};
S(end+1,:) = {'Finish', 'gmode=2; tgt_n=P_FIN_N; tgt_e=P_FIN_E; psi_hold=-1.5708; vmax=P_VHOLD;', ...
    cell(0,2)};
% mstate 를 진입 동작 맨 앞에 넣음
for i = 1:size(S,1)
    S{i,2} = sprintf('mstate=%d; %s', i, S{i,2});
end
D.states = S;
D.names  = S(:,1)';
D.label_kr = {'항로추종','위치유지 WP1','도크로','표식 판정','베이 앞으로','선수 돌림', ...
              '옆걸음 진입','베이 안 정지','옆걸음 이탈','빨강으로','빨강 선회(우현)', ...
              '초록 선회(우현)','노랑 선회(좌현)','WP2 로','위치유지 WP2','장애물회피','종료'};
D.segment_of_state = [1 2 3 3 3 3 3 3 3 4 4 4 4 5 5 6 7];   % 임무 사슬 구간 번호 (1~7)
end
