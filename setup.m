% SETUP  텀프로젝트 모델 준비 — 경로·파라미터를 한 번에 올림 (제출물 2)
%   >> setup                 % 경로 + P + 차트 Parameter
%   >> open_system('TP_offline')   % 가재보 없이 (먼저 이것으로 확인) → Run
%   >> open_system('TP_vrx')       % 가재보에 붙여서 (bash run_all.sh 뒤) → Run
%
%   모델(TP_offline.slx · TP_vrx.slx)은 저장소에 같이 들어 있음 → build_tp 를 돌릴 필요 없음.
%   .slx 가 없을 때만 그 모델 하나를 build_tp 로 새로 만듦 (안전장치).
%   build_tp.m · core/tp_mission_def.m(차트 구조)을 고쳤을 때만 손으로 build_tp 를 다시 돌릴 것.
%
%   지정 표식(도킹)은 경기 때 주어짐 → 아래 두 줄을 바꾸거나, setup 뒤에
%   P.dock_target_col = ..; P.dock_target_shp = ..; TP_KEEP_P = true;  로 두고 Run
%   색: 1 빨강 2 초록 3 파랑 4 주황 5 노랑     모양: 1 삼각형 2 원형 3 네모
TP_TARGET_COL = 2;   % ★ 지정 표식 색
TP_TARGET_SHP = 2;   % ★ 지정 표식 모양
% ---- 가산 F (기본 모두 꺼짐. 꺼 두면 본 임무와 똑같음 — README 7 장). 모델은 그대로, 여기 값만 바꾸고 setup 다시
TP_USE_LLM   = false; % F1: true 면 results/f1_llm/tp_llm_cmd.json (LLM 이 자연어 지시로 만든 것)을 적용
TP_USE_RL    = false; % F4: true 면 위치유지 구간을 학습 정책으로 (Simulink RLPolicy 블록)
TP_USE_VOICE = false; % F3: true 면 /tp/voice 음성 명령을 받음 (가재보판, ai/f3_voice)
%   F3 의 "중단"(VoicePause 블록)은 TP_USE_VOICE = true 로 setup 한 뒤 build_tp 를 한 번 다시 돌려야 들어감 (다시 끌 때는 setup 만: v_run 이 늘 1 이라 본 임무와 같음)

tp_root = fileparts(mfilename('fullpath'));
addpath(tp_root, fullfile(tp_root,'core'), fullfile(tp_root,'sim'), fullfile(tp_root,'gcs'), fullfile(tp_root,'tools'));
P = tp_params();
P.dock_target_col = TP_TARGET_COL;
P.dock_target_shp = TP_TARGET_SHP;
P.rl_on = double(TP_USE_RL);
P.voice_on = double(TP_USE_VOICE);
if TP_USE_LLM, P = tp_llm_apply(P); end
TP_KEEP_P = true;          % InitFcn 이 이 P 를 지킴 (tp_params.m 을 고쳤으면 setup 을 다시 칠 것)
setup_params(P);
setenv('ROS_DOMAIN_ID', '7');   % 가재보판 — 세 터미널과 같은 값 (요구조건 0-5)
% 모델이 없을 때만 그 모델을 만듦 (저장소에 .slx 가 있으면 건너뜀)
tp_mdl = {'TP_offline', 'offline'; 'TP_vrx', 'vrx'};
for tp_i = 1:size(tp_mdl, 1)
    if exist(fullfile(tp_root, [tp_mdl{tp_i,1} '.slx']), 'file'), continue; end
    if strcmp(tp_mdl{tp_i,2}, 'vrx') && isempty(ver('ros'))
        warning('[setup] TP_vrx.slx 가 없고 ROS Toolbox 도 없어 만들지 않음 — TP_offline 만 쓸 수 있음');
        continue;
    end
    fprintf('[setup] %s.slx 가 없어서 만듦 — build_tp(''%s'')\n', tp_mdl{tp_i,1}, tp_mdl{tp_i,2});
    try
        build_tp(tp_mdl{tp_i,2});
    catch err
        warning('[setup] %s 를 못 만듦: %s', tp_mdl{tp_i,1}, err.message);
    end
end
% GCS 창·위성지도를 미리 띄움 — Run 하고 나서 받으면 시작에서 20 초쯤 멈춰 가재보 시간과 어긋남
try
    tp_gcs_view('init');
catch err
    warning('[setup] GCS 창을 미리 못 띄움 (%s) — Run 때 뜸', err.message);
end
fprintf(['[setup] 준비 끝. 지정 표식 = 색 %d · 모양 %d\n' ...
         '  가재보 없이 : open_system(''TP_offline'') → Run\n' ...
         '  가재보와    : (WSL) bash run_all.sh → open_system(''TP_vrx'') → Run\n' ...
         '  Simulink 없이 같은 코드를 : L = tp_ref_sim(P);\n'], P.dock_target_col, P.dock_target_shp);
clear TP_TARGET_COL TP_TARGET_SHP TP_USE_LLM TP_USE_RL TP_USE_VOICE tp_mdl tp_i