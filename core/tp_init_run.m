function tp_init_run(mdl)
% TP_INIT_RUN  모델 InitFcn — Run 을 누를 때마다 돎
%   1) 파라미터를 다시 올림 (tp_params.m 을 고치고 저장한 뒤 Run 하면 바로 반영)
%   2) extrinsic 함수의 persistent 를 비움 (인지 흉내 · GCS)
%   3) 가재보판이면 ROS_DOMAIN_ID 와 토픽을 확인함
setup_params();
clear tp_percept_emul_sl
% GCS 는 clear 하지 않고 'init' 으로 항적만 비움 — clear 하면 setup 이 미리 띄운 창을 잃고 새 창이 하나 더 떴음
try
    tp_gcs_view('init');
catch err
    warning('[%s] GCS 창 준비 실패 (%s) — 첫 그림 때 뜸', mdl, err.message);
end
if contains(mdl, 'vrx')
    if evalin('base', 'P_START') ~= 1     % 가산 F1: 가재보 배는 출발선에 있으므로 중간 상태부터는 오프라인판에서만
        assignin('base', 'P_START', 1);
        warning('[%s] LLM 이 고른 시작 상태는 TP_offline 에서만 씀 — 가재보판은 GateFollow 부터', mdl);
    end
    dom = getenv('ROS_DOMAIN_ID');
    if ~strcmp(dom, '7')
        setenv('ROS_DOMAIN_ID', '7');
        fprintf('[%s] ROS_DOMAIN_ID 를 7 로 둠 (원래 "%s"). Simulink 툴스트립 ROS 네트워크 설정도 7 이어야 함\n', mdl, dom);
    end
    try
        tl = ros2('topic','list');
        need = {'/wamv/thrusters/left/thrust','/wamv/thrusters/right/thrust','/wamv/thrusters/bow/thrust', ...
                '/wamv/sensors/gps/gps/fix','/wamv/sensors/position/ground_truth_odometry'};
        miss = need(~ismember(need, tl));
        if ~isempty(miss)
            error('[%s] 토픽이 없음: %s — 가재보(run_all.sh)가 떠 있는지, 배를 풀었는지 볼 것', mdl, strjoin(miss, ', '));
        end
        perc = {'/tp/gate','/tp/placard','/tp/search','/tp/obstacle'};
        pm = perc(~ismember(perc, tl));
        if ~isempty(pm)
            warning('[%s] 인지 토픽이 아직 없음: %s — tp_perception 노드를 띄울 것 (run_all.sh)', mdl, strjoin(pm, ', '));
        end
        fprintf('[%s] OK — 토픽 %d 개\n', mdl, numel(tl));
    catch err
        if contains(err.message, '토픽이 없음'), rethrow(err); end
        warning('[%s] 토픽 확인을 건너뜀: %s', mdl, err.message);
    end
end
fprintf('[%s] 준비 완료 — 지정 표식: 색 %d · 모양 %d (색 1빨 2초 3파 4주 5노 / 모양 1삼 2원 3네)\n', ...
    mdl, evalin('base','P.dock_target_col'), evalin('base','P.dock_target_shp'));
end
