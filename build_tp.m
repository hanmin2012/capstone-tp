function build_tp(which)
% BUILD_TP  Simulink·Stateflow 모델을 처음부터 만듦 (.slx 가 깨졌거나 없을 때 한 줄)
%   build_tp            % 두 모델 모두
%   build_tp('offline') % TP_offline.slx — 가재보 없이 3자유도 운동모델 + 인지 흉내
%   build_tp('vrx')     % TP_vrx.slx     — ROS 2 로 가재보에 붙음
%
%   두 모델은 쌍둥이임. Mission(Stateflow) · Guidance · Control · Allocation · Judge · BaySelect ·
%   Monitor(실시간 플롯·RMS) · GCS · Log 가 글자 하나까지 같고,
%   오프라인판은 Plant(운동모델) + PerceptionEmul, 가재보판은 ROS 2 Subscribe/Publish 로 바뀜.
%
%   ⚠ 이 스크립트는 MATLAB 이 없는 곳에서 작성되었음. 처음 돌릴 때 블록 매개변수 이름이
%     버전마다 다를 수 있는 곳(ROS 2 블록)은 sl_set() 가 여러 이름을 시도하고, 실패하면 그 블록의
%     DialogParameters 를 찍고 멈춤. 그 출력을 보고 이름 하나만 고치면 됨.
if nargin < 1, which = 'both'; end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'core'), fullfile(here,'sim'), fullfile(here,'gcs'), fullfile(here,'tools'));
if evalin('base', 'exist(''P'',''var'')'), setup_params(evalin('base','P')); else, setup_params(); end   % P, W, 차트 Parameter 를 base 에 올림
switch lower(which)
    case 'offline', build_one('TP_offline', false, here);
    case 'vrx',     build_one('TP_vrx', true, here);
    otherwise
        build_one('TP_offline', false, here);
        build_one('TP_vrx', true, here);
end
end

% =====================================================================
function build_one(mdl, isvrx, here)
% 미션 차트 모양을 하나씩 시도하고, 모델이 컴파일(업데이트)되는 첫 모양을 남김
%   vflat : 평평한 차트 + 음성 중단 (가산 F3 — setup 의 TP_USE_VOICE = true 일 때만 시도)
%           모든 전이에 [v_run > 0.5 && ...] 를 붙여 상태를 멈추고, VoicePause 블록이 제자리 정지를 냄
%           (예전 Run/Paused 계층판은 R2024b 에서 "디폴트 천이 '?'" 로 컴파일이 안 돼 쓰지 않음)
%   flat  : 평평한 17 상태 + 시작 분기점 [P_START == k] (가산 F1 시작 상태)
%   plain : 평평한 17 상태 + 기본 전이가 GateFollow 로 바로 (2026-12-07 가재보 완주 때 구조)
P = evalin('base','P');
modes = {'flat', 'plain'};
if isfield(P, 'voice_on') && P.voice_on, modes = [{'vflat'} modes]; end
for k = 1:numel(modes)
    build_one_mode(mdl, isvrx, here, modes{k});
    [ok, msg] = check_model(mdl);
    if ok
        fprintf('[build] %s — 미션 차트 "%s" 로 컴파일 확인\n', mdl, modes{k});
        if ~strcmp(modes{k}, modes{1})
            warning('[build] %s: 앞 모양이 안 돼서 "%s" 로 만듦 (vflat 이 빠지면 F3 음성 중단, plain 이면 F1 시작 상태 고르기가 안 됨)', mdl, modes{k});
        end
        return;
    end
    warning('[build] %s: 미션 차트 "%s" 컴파일 실패 — %s', mdl, modes{k}, msg);
end
warning('[build] %s: 모든 모양이 컴파일에 실패함 — 위 메시지를 볼 것 (모델은 마지막 모양으로 저장됨)', mdl);
end

function [ok, msg] = check_model(mdl)
% 업데이트(Ctrl+D)로 Stateflow 파싱·포트 크기까지 확인. InitFcn(가재보 토픽 확인)은 잠시 끔
ok = true; msg = '';
ini = get_param(mdl, 'InitFcn');
set_param(mdl, 'InitFcn', '');
try
    set_param(mdl, 'SimulationCommand', 'update');
catch err
    ok = false; msg = err.message;
    try
        for c = 1:numel(err.cause), msg = [msg ' | ' err.cause{c}.message]; end %#ok<AGROW>
    catch
    end
end
set_param(mdl, 'InitFcn', ini);
save_system(mdl);
end

function build_one_mode(mdl, isvrx, here, cmode)
P = evalin('base','P');
D = tp_mission_def();
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(here, [mdl '.slx']);
if exist(f, 'file'), delete(f); end
new_system(mdl);
set_param(mdl, 'SolverType','Fixed-step', 'Solver','FixedStepDiscrete', ...
    'FixedStep', num2str(P.Ts), 'SolverMode','SingleTasking', ...
    'AutoInsertRateTranBlk','on', 'ReturnWorkspaceOutputs','on', 'ReturnWorkspaceOutputsName','out');
set_param(mdl, 'InitFcn', 'tp_init_run(bdroot)', 'StopFcn', 'tp_stop_run(bdroot)');
% 모델을 열기만 해도 core/ sim/ gcs/ tools/ 를 경로에 올림 (setup 을 안 치고 .slx 를 더블클릭해도 Run 됨)
set_param(mdl, 'PostLoadFcn', ['tp_d_ = fileparts(get_param(''' mdl ''', ''FileName'')); ' ...
    'addpath(tp_d_, fullfile(tp_d_,''core''), fullfile(tp_d_,''sim''), fullfile(tp_d_,''gcs''), fullfile(tp_d_,''tools'')); ' ...
    'clear tp_d_']);
if isvrx
    set_param(mdl, 'StopTime', 'inf');
    try, set_param(mdl, 'EnablePacing','on', 'PacingRate','1'); catch, end
else
    set_param(mdl, 'StopTime', '900');
    try, set_param(mdl, 'EnablePacing','on', 'PacingRate','8'); catch, end   % 8 배속으로 보여 줌
end

% ---------------- 열 위치 (왼쪽 → 오른쪽)
cx = @(c) 40 + 230*c;

% ================= 1. 센서 / 항법 =================
if isvrx
    add_ros2_sub(mdl, 'Sub_GPS',  '/wamv/sensors/gps/gps/fix', 'sensor_msgs/NavSatFix', [cx(0) 40]);
    add_ros2_sub(mdl, 'Sub_Odom', '/wamv/sensors/position/ground_truth_odometry', 'nav_msgs/Odometry', [cx(0) 140]);
    add_ros2_sub(mdl, 'Sub_Gate', '/tp/gate',     'std_msgs/Float64MultiArray', [cx(0) 240]);
    add_ros2_sub(mdl, 'Sub_Plac', '/tp/placard',  'std_msgs/Float64MultiArray', [cx(0) 340]);
    add_ros2_sub(mdl, 'Sub_Srch', '/tp/search',   'std_msgs/Float64MultiArray', [cx(0) 440]);
    add_ros2_sub(mdl, 'Sub_Obs',  '/tp/obstacle', 'std_msgs/Float64MultiArray', [cx(0) 540]);
    add_bussel(mdl, 'Sel_GPS',  'latitude,longitude', [cx(0)+130 40]);
    add_bussel(mdl, 'Sel_Odom', ['pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,' ...
        'pose.pose.orientation.w,twist.twist.linear.x,twist.twist.linear.y,twist.twist.angular.z'], [cx(0)+130 140]);
    for nm = {'Gate','Plac','Srch','Obs'}
        add_bussel(mdl, ['Sel_' nm{1}], 'data', [cx(0)+130 240 + 100*(find(strcmp(nm{1},{'Gate','Plac','Srch','Obs'}))-1)]);
    end
    add_line(mdl, 'Sub_GPS/2', 'Sel_GPS/1');
    add_line(mdl, 'Sub_Odom/2', 'Sel_Odom/1');
    for nm = {'Gate','Plac','Srch','Obs'}
        add_line(mdl, ['Sub_' nm{1} '/2'], ['Sel_' nm{1} '/1']);
    end
    add_mf(mdl, 'Navigation', [ ...
        'function nav = fcn(lat, lon, qx, qy, qz, qw, vx, vy, wz, P)' newline ...
        '% GPS(안테나) + 오도메트리 → NED 항법값 [x_n y_n psi u v r]' newline ...
        'nav = tp_nav(lat, lon, qx, qy, qz, qw, vx, vy, wz, P);' newline], [cx(1) 60 120 180]);
    add_line(mdl, 'Sel_GPS/1', 'Navigation/1'); add_line(mdl, 'Sel_GPS/2', 'Navigation/2');
    for i = 1:7, add_line(mdl, sprintf('Sel_Odom/%d', i), sprintf('Navigation/%d', i+2)); end
    add_mf(mdl, 'PerceptionIn', [ ...
        'function [gate, plac, srch, sec] = fcn(g, p, s, o, P)' newline ...
        '% ROS 2 인지 노드(파이썬)의 결과를 정해진 길이로 자름. 계산은 하지 않음.' newline ...
        'gate = [g(1) g(2)];' newline ...
        'plac = reshape(p(1:10), 1, 10);' newline ...
        'srch = [s(1) s(2) s(3)];' newline ...
        'sec = reshape(o(1:P.nsec), 1, P.nsec);' newline ...
        'sec(sec <= 0) = P.lidar_max;' newline], [cx(1) 260 120 120]);
    for i = 1:4
        nm = {'Gate','Plac','Srch','Obs'};
        add_line(mdl, ['Sel_' nm{i} '/1'], sprintf('PerceptionIn/%d', i));
    end
    srcNav = 'Navigation/1'; srcPlacNew = 'Sub_Plac/1';
else
    add_mf(mdl, 'Plant', [ ...
        'function x = fcn(F, P)' newline ...
        '% 오프라인 3자유도 운동모델 (가재보 자리). RK4, 상태는 persistent.' newline ...
        'persistent xs dist' newline ...
        'if isempty(xs), xs = [P.start(1) P.start(2) P.start(3) 0 0 0]; dist = [0 0 0]; end' newline ...
        'x = xs;' newline ...
        'Fr = reshape(F, 1, 3);' newline ...
        'if P.dist_on > 0.5' newline ...
        '    dist = 0.995*dist + 0.1*P.dist_F.*randn(1,3);' newline ...
        '    dist = min(max(dist, -P.dist_F), P.dist_F);' newline ...
        'end' newline ...
        'h = P.Ts;' newline ...
        'f1 = tp_dynamics(xs, Fr, dist, P);' newline ...
        'f2 = tp_dynamics(xs + h/2*f1, Fr, dist, P);' newline ...
        'f3 = tp_dynamics(xs + h/2*f2, Fr, dist, P);' newline ...
        'f4 = tp_dynamics(xs + h*f3, Fr, dist, P);' newline ...
        'xs = xs + h/6*(f1 + 2*f2 + 2*f3 + f4);' newline ...
        'xs(3) = tp_wrap(xs(3));' newline], [cx(0) 60 120 80]);
    add_mf(mdl, 'PerceptionEmul', [ ...
        'function [gate, plac, srch, sec] = fcn(x, P)' newline ...
        '% 오프라인판: ROS 2 인지 노드가 낼 값을 월드 도형으로 흉내냄 (MATLAB 쪽에서 extrinsic 으로 돎)' newline ...
        'coder.extrinsic(''tp_percept_emul_sl'');' newline ...
        'gate = zeros(1,2); plac = zeros(1,10); srch = zeros(1,3); sec = P.lidar_max*ones(1,P.nsec);' newline ...
        '[gate, plac, srch, sec] = tp_percept_emul_sl(x);' newline], [cx(1) 260 120 120]);
    add_block('simulink/Sources/Constant', [mdl '/PlacNew'], 'Value', '1', 'Position', pos(cx(0), 360, 40, 30));
    add_line(mdl, 'Plant/1', 'PerceptionEmul/1');
    srcNav = 'Plant/1'; srcPlacNew = 'PlacNew/1';
end

% ================= 2. 미션 (Stateflow) =================
add_mf(mdl, 'ChartIn', [ ...
    'function [seg_done, dist_tgt, spd, psi_err, orbit_deg, wp1_t, wp2_t, bay_ok, bay_e, xn, yn, psi, v_run] = fcn(stat, jd, bay, nav, vin)' newline ...
    '% 유도·판정 결과(한 주기 전)를 차트 입력 이름으로 풀어 줌. v_run = 음성 시작/중단 (가산 F3, 안 쓰면 늘 1)' newline ...
    'seg_done = stat(1); dist_tgt = stat(2); spd = stat(3); psi_err = stat(4); orbit_deg = stat(5);' newline ...
    'wp1_t = jd(2); wp2_t = jd(5); bay_ok = bay(1); bay_e = bay(3); xn = nav(1); yn = nav(2);' newline ...
    'psi = nav(3); v_run = vin(1);' newline], ...
    [cx(2) 40 130 300]);
% ---- 가산 F3: 음성 명령 → VoiceIn (P.voice_on = 0 이면 늘 [1 지정색 지정모양 0])
if isvrx
    add_ros2_sub(mdl, 'Sub_Voice', '/tp/voice', 'std_msgs/Float64MultiArray', [cx(0) 640]);
    add_bussel(mdl, 'Sel_Voice', 'data', [cx(0)+130 640]);
    add_line(mdl, 'Sub_Voice/2', 'Sel_Voice/1');
    add_mf(mdl, 'VoiceIn', [ ...
        'function vin = fcn(t, m, P)' newline ...
        '% 가산 F3 — /tp/voice [seq cmd col shp conf] → [v_run col shp 마지막명령]. 인식·판정은 ai/f3_voice (파이썬, 제어 없음)' newline ...
        'persistent vs' newline ...
        'if isempty(vs), vs = [0 0 0 -1 0 0]; end' newline ...
        'mm = zeros(1,5); n = min(numel(m), 5); mm(1:n) = reshape(m(1:n), 1, n);' newline ...
        '[vin, vs] = tp_voice_step(t, mm, vs, P);' newline], [cx(1) 640 120 60]);
    add_line(mdl, 'Sel_Voice/1', 'VoiceIn/2');
else
    add_mf(mdl, 'VoiceIn', [ ...
        'function vin = fcn(t, P)' newline ...
        '% 가산 F3 — 오프라인판: P.voice_sched 시각표로 음성 명령을 흉내냄 (P.voice_on = 1, P.voice_sim = 1 일 때)' newline ...
        'persistent vs' newline ...
        'if isempty(vs), vs = [0 0 0 -1 0 0]; end' newline ...
        '[vin, vs] = tp_voice_step(t, zeros(1,5), vs, P);' newline], [cx(1) 640 120 60]);
end
add_block('simulink/Sources/Clock', [mdl '/ClockV'], 'Position', pos(cx(1)-60, 650, 30, 30));
add_line(mdl, 'ClockV/1', 'VoiceIn/1');
add_line(mdl, 'VoiceIn/1', 'ChartIn/5', 'autorouting','on');
add_block('simulink/Discrete/Unit Delay', [mdl '/Dstat'], 'InitialCondition','zeros(1,8)', 'SampleTime', num2str(P.Ts), 'Position', pos(cx(2)-90, 60, 40, 30));
add_block('simulink/Discrete/Unit Delay', [mdl '/Djd'],   'InitialCondition','zeros(1,6)', 'SampleTime', num2str(P.Ts), 'Position', pos(cx(2)-90, 120, 40, 30));
add_block('simulink/Discrete/Unit Delay', [mdl '/Dbay'],  'InitialCondition','[0 2 0 0]', 'SampleTime', num2str(P.Ts), 'Position', pos(cx(2)-90, 180, 40, 30));
add_line(mdl, 'Dstat/1', 'ChartIn/1'); add_line(mdl, 'Djd/1', 'ChartIn/2'); add_line(mdl, 'Dbay/1', 'ChartIn/3');
add_line(mdl, srcNav, 'ChartIn/4', 'autorouting','on');

build_chart(mdl, D, P, [cx(3) 40 160 300], cmode);
for i = 1:numel(D.inputs)
    add_line(mdl, sprintf('ChartIn/%d', i), sprintf('Mission/%d', i));
end
add_block('simulink/Signal Routing/Mux', [mdl '/MisMux'], 'Inputs', num2str(numel(D.outputs)), ...
    'Position', pos(cx(4)-40, 40, 8, 300));
for i = 1:numel(D.outputs)
    add_line(mdl, sprintf('Mission/%d', i), sprintf('MisMux/%d', i));
end
srcMis = 'MisMux/1';
if strcmp(cmode, 'vflat')
    % 가산 F3 음성 중단 — 차트 출력 뒤에서 제자리 정지로 바꿈 (차트 전이는 v_run 으로 막혀 있음)
    add_mf(mdl, 'VoicePause', [ ...
        'function mo = fcn(mis, nav, vin, P)' newline ...
        '% 가산 F3 — 음성 "중단" 이면 그 자리·선수각에 정지 유지, "시작" 이면 차트 출력 그대로' newline ...
        'persistent ps' newline ...
        'if isempty(ps), ps = [0 0 0 0]; end' newline ...
        '[mo, ps] = tp_voice_pause(reshape(mis,1,[]), reshape(nav,1,[]), vin(1), ps, P);' newline], ...
        [cx(3) 400 130 60]);
    add_line(mdl, 'MisMux/1', 'VoicePause/1', 'autorouting','on');
    add_line(mdl, srcNav, 'VoicePause/2', 'autorouting','on');
    add_line(mdl, 'VoiceIn/1', 'VoicePause/3', 'autorouting','on');
    srcMis = 'VoicePause/1';
end

% ================= 3. 판단 입력 (베이 선택 · 위치유지 판정) =================
add_mf(mdl, 'BaySelect', [ ...
    'function bay = fcn(nav, plac, isnew, mis, vin, P)' newline ...
    '% 지정 표식(색+모양)의 베이 표 세기 — 결정은 차트가 bay_ok 로 함' newline ...
    '% 가산 F3: 음성으로 바꾼 지정 표식은 표식 판정(상태 4) 전까지만 받음 (tp_bay_target)' newline ...
    'persistent bs tg' newline ...
    'if isempty(bs), bs = [0 0 0]; end' newline ...
    'if isempty(tg), tg = [0 0]; end' newline ...
    '[Pl, tg, rst] = tp_bay_target(reshape(vin,1,[]), mis(1), tg, P);' newline ...
    'if rst > 0.5, bs = [0 0 0]; end' newline ...
    '[bay, bs] = tp_bay_select(reshape(nav,1,[]), reshape(plac,1,[]), double(isnew), mis(1), bs, Pl);' newline], ...
    [cx(4) 360 120 110]);
add_line(mdl, 'VoiceIn/1', 'BaySelect/5', 'autorouting','on');
add_mf(mdl, 'Judge', [ ...
    'function jd = fcn(nav, mis, P)' newline ...
    '% 위치유지 판정기 (5 m · 0.1 m/s · 5 s)' newline ...
    'persistent js' newline ...
    'if isempty(js), js = [0 0 0 0]; end' newline ...
    '[jd, js] = tp_judge(reshape(nav,1,[]), mis(1), js, P);' newline], [cx(4) 480 120 60]);

% ================= 4. 유도 · 제어 · 추력배분 =================
add_mf(mdl, 'Guidance', [ ...
    'function [ref, stat] = fcn(nav, mis, gate, srch, sec, P)' newline ...
    '% 유도 — LOS 항로추종 · 위치유지/옆걸음 · 부표 선회 · VFH 회피' newline ...
    'persistent gs' newline ...
    'if isempty(gs), gs = tp_gs_init(P, nav(3)); end' newline ...
    '[ref, stat, gs] = tp_guidance(reshape(nav,1,[]), reshape(mis,1,[]), reshape(gate,1,[]), ' ...
    'reshape(srch,1,[]), reshape(sec,1,[]), gs, P);' newline], [cx(4) 60 130 200]);
add_mf(mdl, 'Control', [ ...
    'function tau = fcn(ref, nav, P)' newline ...
    '% 안쪽 고리 — 선수각 PID · surge PI · sway PI' newline ...
    'persistent cs' newline ...
    'if isempty(cs), cs = [0 0 0]; end' newline ...
    '[tau, cs] = tp_control(reshape(ref,1,[]), reshape(nav,1,[]), cs, P);' newline], [cx(5) 60 120 80]);
add_mf(mdl, 'RLPolicy', [ ...
    'function tau = fcn(tau_pid, nav, mis, P)' newline ...
    '% 가산 F4 — 위치유지(상태 2·15)에서 학습 정책(MLP)이 요구 힘을 냄. P.rl_on = 0 이면 PID 그대로' newline ...
    'persistent rs' newline ...
    'if isempty(rs), rs = [0 0]; end' newline ...
    '[tau, rs] = tp_rl_tau(reshape(tau_pid,1,[]), reshape(nav,1,[]), reshape(mis,1,[]), rs, P);' newline], [cx(5) 170 120 80]);
add_mf(mdl, 'Allocation', [ ...
    'function [F_L, F_R, F_B, F] = fcn(tau, P)' newline ...
    '% 추력 배분 — 선미 좌·우 + 선수 (실습 1-1 식)' newline ...
    'F = tp_alloc(reshape(tau,1,[]), P);' newline ...
    'F_L = F(1); F_R = F(2); F_B = F(3);' newline], [cx(6) 60 120 100]);

add_line(mdl, srcMis, 'Guidance/2', 'autorouting','on');
add_line(mdl, srcNav, 'Guidance/1', 'autorouting','on');
if isvrx, pin = 'PerceptionIn'; else, pin = 'PerceptionEmul'; end
% 인지 출력 [gate plac srch sec] 중 Guidance 는 gate·srch·sec 만 받음 (plac 은 BaySelect 로)
add_line(mdl, [pin '/1'], 'Guidance/3', 'autorouting','on');   % gate
add_line(mdl, [pin '/3'], 'Guidance/4', 'autorouting','on');   % srch
add_line(mdl, [pin '/4'], 'Guidance/5', 'autorouting','on');   % sec
add_line(mdl, srcNav, 'BaySelect/1', 'autorouting','on');
add_line(mdl, [pin '/2'], 'BaySelect/2', 'autorouting','on');
add_line(mdl, srcPlacNew, 'BaySelect/3', 'autorouting','on');
add_line(mdl, srcMis, 'BaySelect/4', 'autorouting','on');
add_line(mdl, srcNav, 'Judge/1', 'autorouting','on');
add_line(mdl, srcMis, 'Judge/2', 'autorouting','on');
add_line(mdl, 'Guidance/2', 'Dstat/1', 'autorouting','on');
add_line(mdl, 'Judge/1', 'Djd/1', 'autorouting','on');
add_line(mdl, 'BaySelect/1', 'Dbay/1', 'autorouting','on');
add_line(mdl, 'Guidance/1', 'Control/1');
add_line(mdl, srcNav, 'Control/2', 'autorouting','on');
add_line(mdl, 'Control/1', 'RLPolicy/1');
add_line(mdl, srcNav, 'RLPolicy/2', 'autorouting','on');
add_line(mdl, srcMis, 'RLPolicy/3', 'autorouting','on');
add_line(mdl, 'RLPolicy/1', 'Allocation/1');

% ================= 5. 추진기 =================
if isvrx
    tn = {'left','right','bow'};
    for i = 1:3
        y0 = 40 + 90*(i-1);
        bm = sprintf('Msg_%s', tn{i}); ba = sprintf('Asg_%s', tn{i}); bp = sprintf('Pub_%s', tn{i});
        add_ros2_blank(mdl, bm, 'std_msgs/Float64', [cx(7) y0]);
        add_block('simulink/Signal Routing/Bus Assignment', [mdl '/' ba], 'Position', pos(cx(7)+110, y0, 60, 40));
        add_ros2_pub(mdl, bp, sprintf('/wamv/thrusters/%s/thrust', tn{i}), 'std_msgs/Float64', [cx(7)+200 y0]);
        add_line(mdl, [bm '/1'], [ba '/1']);
        add_line(mdl, sprintf('Allocation/%d', i), [ba '/2'], 'autorouting','on');
        add_line(mdl, [ba '/1'], [bp '/1']);
        set_param([mdl '/' ba], 'AssignedSignals', 'data');   % 선을 다 이은 뒤 — std_msgs/Float64 의 필드 이름
    end
else
    add_block('simulink/Discrete/Unit Delay', [mdl '/DF'], 'InitialCondition','zeros(1,3)', ...
        'SampleTime', num2str(P.Ts), 'Position', pos(cx(7), 80, 40, 30));
    add_line(mdl, 'Allocation/4', 'DF/1');
    add_line(mdl, 'DF/1', 'Plant/1', 'autorouting','on');
end

% ================= 6. 실시간 계측 (D4~D7) · GCS · 기록 =================
add_mf(mdl, 'Monitor', [ ...
    'function [hd, su, sw, pn, pe, rms] = fcn(ref, nav, mis, stat, jd, P)' newline ...
    '% 명령 대비 실제 (실시간 플롯용) + 주행 중 RMS (D4 헤딩 · D5 surge · D6 sway · D7 위치)' newline ...
    'persistent R' newline ...
    'if isempty(R), R = zeros(1,12); end' newline ...
    'r = reshape(ref,1,[]); x = reshape(nav,1,[]);' newline ...
    'hd = [r(1) x(3)]*180/pi;  su = [r(2) x(4)];  sw = [r(3) x(5)];  pn = [r(5) x(1)];  pe = [r(6) x(2)];' newline ...
    '[rms, R] = tp_rms_step(r, x, mis(1), stat(6), jd, R, P);' newline], [cx(5) 300 120 140]);
add_line(mdl, 'Guidance/1', 'Monitor/1', 'autorouting','on');
add_line(mdl, srcNav, 'Monitor/2', 'autorouting','on');
add_line(mdl, srcMis, 'Monitor/3', 'autorouting','on');
add_line(mdl, 'Guidance/2', 'Monitor/4', 'autorouting','on');
add_line(mdl, 'Judge/1', 'Monitor/5', 'autorouting','on');
sc = {'Scope_D4_heading','Scope_D5_surge','Scope_D6_sway','Scope_D7_position'};
for i = 1:4
    add_block('simulink/Sinks/Scope', [mdl '/' sc{i}], 'Position', pos(cx(6)+20, 300 + 70*(i-1), 40, 40));
end
set_param([mdl '/Scope_D7_position'], 'NumInputPorts', '2');
add_line(mdl, 'Monitor/1', 'Scope_D4_heading/1');
add_line(mdl, 'Monitor/2', 'Scope_D5_surge/1');
add_line(mdl, 'Monitor/3', 'Scope_D6_sway/1');
add_line(mdl, 'Monitor/4', 'Scope_D7_position/1');
add_line(mdl, 'Monitor/5', 'Scope_D7_position/2');
add_block('simulink/Sinks/Display', [mdl '/RMS_psi_u_v_pos'], 'Position', pos(cx(6)+20, 590, 120, 40));
add_line(mdl, 'Monitor/6', 'RMS_psi_u_v_pos/1');
for i = 1:4
    try
        set_param([mdl '/' sc{i}], 'TimeSpan', '120', 'ShowLegend', 'on');
    catch
    end
end

add_mf(mdl, 'GCS', [ ...
    'function fcn(t, nav, mis, ref, F, jd, rms, stat)' newline ...
    '% 위성지도 GCS — 모니터링 전용 (규정 4.2(12)). 명령을 내보내지 않음.' newline ...
    'coder.extrinsic(''tp_gcs_view'');' newline ...
    'persistent tl; if isempty(tl), tl = -1e9; end' newline ...
    '% P.gcs_every 마다만 MATLAB 을 부름 (표본시간이 상속으로 남아도 느려지지 않게)' newline ...
    'if t < tl || t - tl >= 0.5 - 1e-6' newline ...
    '    tl = t;' newline ...
    '    tp_gcs_view(t, nav, mis, ref, F, jd, rms, stat);' newline ...
    'end' newline], [cx(7) 380 120 140]);
add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', pos(cx(6)+40, 660, 30, 30));
add_line(mdl, 'Clock/1', 'GCS/1', 'autorouting','on');
add_line(mdl, srcNav, 'GCS/2', 'autorouting','on');
add_line(mdl, srcMis, 'GCS/3', 'autorouting','on');
add_line(mdl, 'Guidance/1', 'GCS/4', 'autorouting','on');
add_line(mdl, 'Allocation/4', 'GCS/5', 'autorouting','on');
add_line(mdl, 'Judge/1', 'GCS/6', 'autorouting','on');
add_line(mdl, 'Monitor/6', 'GCS/7', 'autorouting','on');
add_line(mdl, 'Guidance/2', 'GCS/8', 'autorouting','on');
set_mf_sampletime(mdl, 'GCS', 'P.gcs_every');

add_mf(mdl, 'LogPack', [ ...
    'function y = fcn(nav, ref, F, mis, stat, jd, bay, rms)' newline ...
    '% 한 줄 기록 — tp_log_from_sim(out) 이 이 차례로 풂' newline ...
    'y = [reshape(nav,1,6) reshape(ref,1,6) reshape(F,1,3) mis(1) reshape(stat,1,8) reshape(jd,1,6) reshape(bay,1,4) reshape(rms,1,4)];' newline], ...
    [cx(7) 560 120 140]);
add_line(mdl, srcNav, 'LogPack/1', 'autorouting','on');
add_line(mdl, 'Guidance/1', 'LogPack/2', 'autorouting','on');
add_line(mdl, 'Allocation/4', 'LogPack/3', 'autorouting','on');
add_line(mdl, srcMis, 'LogPack/4', 'autorouting','on');
add_line(mdl, 'Guidance/2', 'LogPack/5', 'autorouting','on');
add_line(mdl, 'Judge/1', 'LogPack/6', 'autorouting','on');
add_line(mdl, 'BaySelect/1', 'LogPack/7', 'autorouting','on');
add_line(mdl, 'Monitor/6', 'LogPack/8', 'autorouting','on');
add_block('simulink/Sinks/To Workspace', [mdl '/tp_log'], 'VariableName', 'tp_log', ...
    'SaveFormat', 'Timeseries', 'Position', pos(cx(7)+170, 610, 60, 30));
add_line(mdl, 'LogPack/1', 'tp_log/1');

% 보기 좋게 정리 (가상 서브시스템 묶기·배치·이름·영역 — 동작은 그대로)
try
    tidy_model(mdl, isvrx);
catch err
    warning('[build] %s 정리(배치) 실패 — 동작에는 상관없음: %s', mdl, err.message);
end

% 주석
note_txt = sprintf(['%s — 종합임무 (haeyangnuri)\n' ...
    'Mission(Stateflow) 이 일곱 구간을 한 번에 돌림 → Guidance → Control → Allocation → 추진기 셋\n' ...
    '파이썬(ROS 2)은 인지만 함: /tp/gate · /tp/placard · /tp/search · /tp/obstacle\n' ...
    '실시간 플롯: Monitor, GCS & Log 안의 Scope_D4~D7 + GCS 창. 주행 뒤 tp_report(out) 로 채점표'], mdl);
try
    an = Simulink.Annotation(mdl, note_txt);
    an.Position = [60 700 760 780];
catch
    % 주석은 없어도 됨
end

save_system(mdl, f);
fprintf('[build] %s 저장 — %s\n', mdl, f);
end

% =====================================================================
function tidy_model(mdl, isvrx)
% 보기 좋게 정리 — 동작은 그대로
%   보조 블록들을 가상 서브시스템으로 묶고, 포트 이름·배치·단계 영역만 바꿈. 많이 갈라지는 nav · mis 는 Goto/From.
%   블록 이름·코드·매개변수·연결은 손대지 않음 (가상 서브시스템·Goto/From 은 실행 순서·결과에 영향 없음).
if isvrx
    s1 = 'Sensors & Perception (ROS 2 in)';
    G = { ...
        s1, {'Sub_GPS','Sub_Odom','Sub_Gate','Sub_Plac','Sub_Srch','Sub_Obs', ...
             'Sel_GPS','Sel_Odom','Sel_Gate','Sel_Plac','Sel_Srch','Sel_Obs','Navigation','PerceptionIn'};
        'Voice Command (F3)', {'Sub_Voice','Sel_Voice','ClockV','VoiceIn'};
        'Thrusters (ROS 2 out)', {'Msg_left','Asg_left','Pub_left','Msg_right','Asg_right','Pub_right','Msg_bow','Asg_bow','Pub_bow'}};
else
    s1 = 'Plant & Perception Emulation';
    G = { ...
        s1, {'DF','Plant','PerceptionEmul','PlacNew'};
        'Voice Command (F3)', {'ClockV','VoiceIn'}};
end
G = [G; { ...
    'Mission (Stateflow)', {'Dstat','Djd','Dbay','ChartIn','Mission','MisMux','VoicePause'};
    'Monitor, GCS & Log', {'Monitor','Scope_D4_heading','Scope_D5_surge','Scope_D6_sway','Scope_D7_position', ...
        'RMS_psi_u_v_pos','Clock','GCS','LogPack','tp_log'}}];
subs = {};
for g = 1:size(G,1)
    nm = G{g,2};
    nm = nm(cellfun(@(s) getSimulinkBlockHandle([mdl '/' s]) > 0, nm));
    if isempty(nm), continue; end
    h = cellfun(@(s) get_param([mdl '/' s], 'Handle'), nm);
    before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
    Simulink.BlockDiagram.createSubsystem(h);
    nw = setdiff(find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem'), before);
    set_param(nw{1}, 'Name', G{g,1});
    subs{end+1} = [mdl '/' G{g,1}]; %#ok<AGROW>
end
for g = 1:numel(subs)
    ss = subs{g};
    % 바깥에 안 쓰이는 출력(ROS Subscribe 의 IsNew 등)은 포트를 빼서 원래대로 비워 둠
    ob = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Outport');
    pn = cellfun(@(b) str2double(get_param(b, 'Port')), ob);
    [~, o] = sort(pn, 'descend'); ob = ob(o);
    for k = 1:numel(ob)
        sph = get_param(ss, 'PortHandles');
        n = str2double(get_param(ob{k}, 'Port'));
        if get_param(sph.Outport(n), 'Line') == -1
            ph = get_param(ob{k}, 'PortHandles');
            delete_line(get_param(ph.Inport(1), 'Line'));
            delete_block(ob{k});
        end
    end
    % 같은 바깥 신호가 여러 입력 포트로 들어오면 하나로 합침
    ib = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Inport');
    pn = cellfun(@(b) str2double(get_param(b, 'Port')), ib);
    [~, o] = sort(pn, 'descend'); ib = ib(o);
    sph = get_param(ss, 'PortHandles');
    srcs = zeros(1, numel(ib));
    for k = 1:numel(ib)
        n = str2double(get_param(ib{k}, 'Port'));
        srcs(k) = get_param(get_param(sph.Inport(n), 'Line'), 'SrcPortHandle');
    end
    for k = 1:numel(ib)
        keep = find(srcs == srcs(k), 1, 'last');   % 포트 번호가 가장 작은 것을 남김
        if keep == k, continue; end
        sph = get_param(ss, 'PortHandles');
        n = str2double(get_param(ib{k}, 'Port'));
        ph = get_param(ib{k}, 'PortHandles');
        il = get_param(ph.Outport(1), 'Line');
        dst = get_param(il, 'DstPortHandle');
        delete_line(il);
        delete_line(get_param(sph.Inport(n), 'Line'));
        delete_block(ib{k});
        kp = get_param(ib{keep}, 'PortHandles');
        for d = 1:numel(dst), add_line(ss, kp.Outport(1), dst(d), 'autorouting', 'on'); end
    end
end
drop_dangling(mdl);
% 포트 이름: 출력은 안쪽 원천의 신호 이름, 입력은 바깥 원천의 신호 이름
for g = 1:numel(subs)
    ss = subs{g};
    ob = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Outport');
    for k = 1:numel(ob)
        ph = get_param(ob{k}, 'PortHandles');
        set_param(ob{k}, 'Name', uniq_name(ss, sig_name(get_param(get_param(ph.Inport(1), 'Line'), 'SrcPortHandle')), ob{k}));
    end
end
for g = 1:numel(subs)
    ss = subs{g};
    ib = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Inport');
    sph = get_param(ss, 'PortHandles');
    for k = 1:numel(ib)
        n = str2double(get_param(ib{k}, 'Port'));
        src = get_param(get_param(sph.Inport(n), 'Line'), 'SrcPortHandle');
        set_param(ib{k}, 'Name', uniq_name(ss, sig_name(src), ib{k}));
    end
    try, Simulink.BlockDiagram.arrangeSystem(ss); catch, end
    try, set_param(ss, 'ContentPreviewEnabled', 'off'); catch, end
end
mon = [mdl '/Monitor, GCS & Log'];
if getSimulinkBlockHandle(mon) > 0, tidy_monitor(mon); end
chs = find_system(mdl, 'LookUnderMasks', 'all', 'Name', 'Mission');
for i = 1:numel(chs), try, set_param(chs{i}, 'ContentPreviewEnabled', 'off'); catch, end, end
% 최상위 배치 (왼쪽 → 오른쪽: 입력 → 미션 → 유도·판단 → 제어 → 배분 → 추진기, 아래: 계측)
L = { ...
    s1,                      80, 120, 200, 230;
    'Voice Command (F3)',    80, 470, 200,  60;
    'Mission (Stateflow)',  460, 120, 190, 230;
    'Guidance',             820, 120, 160, 200;
    'BaySelect',            820, 420, 160, 160;
    'Judge',                820, 650, 160,  80;
    'Control',             1130, 145, 140, 100;
    'RLPolicy',            1370, 175, 140, 120;
    'Allocation',          1660, 165, 140, 140;
    'Thrusters (ROS 2 out)', 1900, 165, 190, 105;
    'Monitor, GCS & Log',  1200, 450, 220, 280};
for i = 1:size(L,1)
    b = [mdl '/' L{i,1}];
    if getSimulinkBlockHandle(b) > 0
        set_param(b, 'Position', [L{i,2} L{i,3} L{i,2}+L{i,4} L{i,3}+L{i,5}]);
    end
end
% 많이 갈라지는 nav · mis 는 Goto/From 으로 (선 엉킴 줄이기)
fan_out(mdl, s1, 'nav');
fan_out(mdl, 'Mission (Stateflow)', 'mis');
% 나머지 선은 다시 그음
ln = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
try, Simulink.BlockDiagram.routeLine(ln); catch, end
% 단계 색 (블록 배경만)
col = {s1,'[0.80 0.92 1.00]'; 'Voice Command (F3)','[0.80 0.92 1.00]'; 'Mission (Stateflow)','[1.00 0.95 0.75]'; ...
    'Guidance','[0.85 1.00 0.85]'; 'BaySelect','[0.85 1.00 0.85]'; 'Judge','[0.85 1.00 0.85]'; ...
    'Control','[1.00 0.88 0.80]'; 'RLPolicy','[1.00 0.88 0.80]'; ...
    'Allocation','[0.93 0.85 1.00]'; 'Thrusters (ROS 2 out)','[0.93 0.85 1.00]'; 'Monitor, GCS & Log','[0.92 0.92 0.92]'};
for i = 1:size(col,1)
    b = [mdl '/' col{i,1}];
    if getSimulinkBlockHandle(b) > 0, set_param(b, 'BackgroundColor', col{i,2}); end
end
% 단계 영역 (색 상자 + 제목)
if isvrx, a1 = '① 센서·인지 입력 (ROS 2) · 음성 F3'; else, a1 = '① 운동모델·인지 흉내 (가재보 자리) · 음성 F3'; end
if isvrx, a5 = '⑤ 추력 배분 → 추진기'; else, a5 = '⑤ 추력 배분 (→ 운동모델)'; end
A = { ...
    a1,                              {s1, 'Voice Command (F3)'}, '[0.93 0.97 1.00]';
    '② 미션 (Stateflow)',            {'Mission (Stateflow)'}, '[1.00 0.98 0.90]';
    '③ 유도 · 판단',                 {'Guidance','BaySelect','Judge'}, '[0.94 1.00 0.94]';
    '④ 제어 (PID · RL F4)',          {'Control','RLPolicy'}, '[1.00 0.95 0.92]';
    a5,                              {'Allocation','Thrusters (ROS 2 out)'}, '[0.97 0.94 1.00]';
    '⑥ 실시간 계측 · GCS · 기록',     {'Monitor, GCS & Log'}, '[0.96 0.96 0.96]'};
for i = 1:size(A,1)
    bb = [inf inf -inf -inf];
    for k = 1:numel(A{i,2})
        b = [mdl '/' A{i,2}{k}];
        if getSimulinkBlockHandle(b) <= 0, continue; end
        p = get_param(b, 'Position');
        bb = [min(bb(1),p(1)) min(bb(2),p(2)) max(bb(3),p(3)) max(bb(4),p(4))];
    end
    if ~isfinite(bb(1)), continue; end
    try
        if i <= 5, bb(2) = 120; end   % 윗줄 영역은 위끝을 맞춤
        a = add_block('built-in/Area', [mdl '/' A{i,1}], 'Position', [bb(1)-50 bb(2)-60 bb(3)+50 bb(4)+30]);
        try, set_param(a, 'FontSize', '14', 'FontWeight', 'bold'); catch, end
        try, set_param(a, 'BackgroundColor', A{i,3}); catch, end
    catch err
        warning('[build] 영역 "%s" 못 그림: %s', A{i,1}, err.message);
    end
end
end

function tidy_monitor(ss)
% 계측 묶음: 스코프는 Monitor 출력 옆에 나란히, 기록·GCS 는 아래
pl = { ...
    'Monitor',           250,  40, 130, 420;
    'Scope_D4_heading',  560,  55,  40,  40;
    'Scope_D5_surge',    560, 125,  40,  40;
    'Scope_D6_sway',     560, 195,  40,  40;
    'Scope_D7_position', 560, 250,  40, 140;
    'RMS_psi_u_v_pos',   560, 410, 150,  30;
    'LogPack',           560, 520, 130, 240;
    'tp_log',            760, 625,  80,  30;
    'Clock',             460, 835,  30,  30;
    'GCS',               560, 820, 130, 240};
for i = 1:size(pl,1)
    b = [ss '/' pl{i,1}];
    if getSimulinkBlockHandle(b) > 0
        set_param(b, 'Position', [pl{i,2} pl{i,3} pl{i,2}+pl{i,4} pl{i,3}+pl{i,5}]);
    end
end
ord = {'ref','nav','mis','stat','jd','F','bay'};
ib = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Inport');
for k = 1:numel(ib)
    j = find(strcmp(ord, get_param(ib{k}, 'Name')), 1);
    if isempty(j), j = numel(ord) + k; end
    set_param(ib{k}, 'Position', [40 50+70*(j-1) 70 64+70*(j-1)]);
end
ln = find_system(ss, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
try, Simulink.BlockDiagram.routeLine(ln); catch, end
end

function fan_out(mdl, sub, tag)
% 한 출력에서 여러 곳으로 가는 선을 Goto [tag] 하나 + 받는 곳마다 From [tag] 로 바꿈
b = [mdl '/' sub];
if getSimulinkBlockHandle(b) <= 0, return; end
ob = find_system(b, 'SearchDepth', 1, 'BlockType', 'Outport', 'Name', tag);
if isempty(ob), warning('[build] %s 에 출력 %s 가 없음', sub, tag); return; end
n = str2double(get_param(ob{1}, 'Port'));
ph = get_param(b, 'PortHandles'); sp = ph.Outport(n);
l = get_param(sp, 'Line'); if l == -1, return; end
dst = get_param(l, 'DstPortHandle');
delete_line(l);
p = get_param(sp, 'Position');
g = add_block('simulink/Signal Routing/Goto', [mdl '/Goto_' tag], 'GotoTag', tag, ...
    'TagVisibility', 'local', 'Position', [p(1)+30 p(2)-12 p(1)+100 p(2)+12], 'ShowName', 'off');
gp = get_param(g, 'PortHandles'); add_line(mdl, sp, gp.Inport(1));
for d = 1:numel(dst)
    q = get_param(dst(d), 'Position');
    f = add_block('simulink/Signal Routing/From', [mdl sprintf('/From_%s_%d', tag, d)], 'GotoTag', tag, ...
        'Position', [q(1)-95 q(2)-11 q(1)-30 q(2)+11], 'ShowName', 'off');
    fp = get_param(f, 'PortHandles'); add_line(mdl, fp.Outport(1), dst(d));
end
end

function drop_dangling(mdl)
% 받는 곳이 없어진 선 토막을 지움
ln = find_system(mdl, 'FindAll', 'on', 'Type', 'line');
for i = 1:numel(ln)
    try
        d = get_param(ln(i), 'DstPortHandle');
        if all(d == -1) && isempty(get_param(ln(i), 'LineChildren')), delete_line(ln(i)); end
    catch
    end
end
end

function s = sig_name(sp)
% 출력 포트의 신호 이름: MATLAB Function·Stateflow 는 출력 변수 이름, 서브시스템은 Outport 이름
b = get_param(sp, 'Parent'); n = get_param(sp, 'PortNumber');
s = '';
try
    if strcmp(get_param(b, 'BlockType'), 'SubSystem') && strcmp(get_param(b, 'SFBlockType'), 'NONE') && strcmp(get_param(b, 'Mask'), 'off')
        ob = find_system(b, 'SearchDepth', 1, 'BlockType', 'Outport', 'Port', num2str(n));
        s = get_param(ob{1}, 'Name');
    elseif ~strcmp(get_param(b, 'SFBlockType'), 'NONE')
        rt = sfroot;
        o = rt.find('-isa', 'Stateflow.EMChart', 'Path', getfullname(b));
        if isempty(o), o = rt.find('-isa', 'Stateflow.Chart', 'Path', getfullname(b)); end
        d = o.find('-isa', 'Stateflow.Data', 'Scope', 'Output', 'Port', n);
        s = d(1).Name;
        if strcmp(s, 'mo'), s = 'mis'; end
        if strcmp(s, 'x'), s = 'nav'; end     % 오프라인 Plant 출력 = 항법값   % VoicePause 출력 = 미션 출력
    end
catch
end
if isempty(s)
    nm = get_param(b, 'Name');
    switch nm
        case {'Sub_Plac','PlacNew'}, s = 'plac_new';
        case {'MisMux','VoicePause'}, s = 'mis';
        case 'DF', s = 'F';
        case {'Clock','ClockV'}, s = 't';
        otherwise, s = nm;
    end
end
end

function s = uniq_name(ss, s, self)
% 같은 서브시스템 안에서 이름이 겹치지 않게
k = 1; base = s;
while true
    o = getSimulinkBlockHandle([ss '/' s]);
    if o <= 0 || o == get_param(self, 'Handle'), return; end
    k = k + 1; s = sprintf('%s_%d', base, k);
end
end

% =====================================================================
function build_chart(mdl, D, P, p, cmode)
blk = [mdl '/Mission'];
add_block('sflib/Chart', blk, 'Position', pos(p(1), p(2), p(3), p(4)));
rt = sfroot;
m  = rt.find('-isa','Simulink.BlockDiagram','Name',mdl);
ch = m.find('-isa','Stateflow.Chart','Path',blk);
% 기본으로 생기는 데이터·상태를 지움
delete(ch.find('-isa','Stateflow.State'));
delete(ch.find('-isa','Stateflow.Transition'));
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = num2str(P.Ts);
try, ch.UserSpecifiedStateTransitionExecutionOrder = true; catch, end
for i = 1:numel(D.inputs)
    d = Stateflow.Data(ch); d.Name = D.inputs{i}; d.Scope = 'Input'; d.DataType = 'double';
end
for i = 1:numel(D.outputs)
    d = Stateflow.Data(ch); d.Name = D.outputs{i}; d.Scope = 'Output'; d.DataType = 'double';
    d.Props.InitialValue = num2str(D.out_init(i));
end
for i = 1:size(D.params,1)
    d = Stateflow.Data(ch); d.Name = D.params{i,1}; d.Scope = 'Parameter'; d.DataType = 'double';
end
for i = 1:numel(D.locals)
    d = Stateflow.Data(ch); d.Name = D.locals{i}; d.Scope = 'Local'; d.DataType = 'double';
    d.Props.InitialValue = '0';
end
if strcmp(cmode, 'hier')
    try
        chart_states(ch, D, 'hier');
        return;
    catch err
        warning('[build] Run/Paused 계층을 못 그림 (%s) — 평평한 차트로', err.message);
        delete(ch.find('-isa','Stateflow.Transition'));
        delete(ch.find('-isa','Stateflow.Junction'));
        delete(ch.find('-isa','Stateflow.State'));
        cmode = 'flat';
    end
end
chart_states(ch, D, cmode);
end

function chart_states(ch, D, cmode)
hier = strcmp(cmode, 'hier');
S = D.states; n = size(S,1);
W = 230; H = 90; gx = 70; gy = 50; x0 = 40; y0 = 60;
par = ch;
if hier
    x0 = 70; y0 = 110;
    run = Stateflow.State(ch);
    run.LabelString = 'Run';
    run.Position = [30 30 3*W + 2*gx + 80, 6*(H+gy) + 120];
    par = run;
    hj = Stateflow.Junction(run);
    hj.Type = 'HISTORY';
    hj.Position.Center = [run.Position(1) + run.Position(3) - 40, 60];
    ps = Stateflow.State(ch);
    ps.LabelString = sprintf('Paused\nen: %s\nex: %s', strrep(D.pause_entry, '; ', sprintf(';\n')), strrep(D.pause_exit, '; ', sprintf(';\n')));
    ps.Position = [run.Position(1) + run.Position(3) + 80, 60, 260, 300];
    td = Stateflow.Transition(ch);
    td.Destination = run;
    td.SourceEndpoint = [run.Position(1) + 120, 10];
    t1 = Stateflow.Transition(ch);
    t1.Source = run; t1.Destination = ps; t1.LabelString = '[v_run < 0.5]';
    t2 = Stateflow.Transition(ch);
    t2.Source = ps; t2.Destination = run; t2.LabelString = '[v_run > 0.5]';
    try, t2.SourceOClock = 8; t2.DestinationOClock = 4; catch, end
end
% 상태 — 3 열 지그재그 배치
st = cell(1,n);
for i = 1:n
    row = floor((i-1)/3); col = mod(i-1,3);
    if mod(row,2) == 1, col = 2 - col; end
    s = Stateflow.State(par);
    s.LabelString = sprintf('%s\nen: %s', S{i,1}, strrep(S{i,2}, '; ', sprintf(';\n')));
    s.Position = [x0 + col*(W+gx), y0 + row*(H+gy), W, H];
    st{i} = s;
end
if strcmp(cmode, 'plain')
    % 기본 전이 → GateFollow 바로 (F1 시작 상태 고르기는 안 됨)
    dt = Stateflow.Transition(par);
    dt.Destination = st{1};
    dt.SourceEndpoint = [x0 + 30, y0 - 25];
else
    % 기본 전이 → 분기점 → 시작 상태 (가산 F1: P_START. 기본 1 = GateFollow)
    jn = Stateflow.Junction(par);
    jn.Position.Center = [x0 - 20, y0 - 30];
    jn.Position.Radius = 7;
    dt = Stateflow.Transition(par);
    dt.Destination = jn;
    dt.SourceEndpoint = [x0 - 20, y0 - 55];
    for k = 1:numel(D.start_states)
        t = Stateflow.Transition(par);
        t.Source = jn; t.Destination = st{D.start_states(k)};
        t.LabelString = sprintf('[P_START == %d]', D.start_states(k));
        try, t.ExecutionOrder = k; catch, end
    end
    t = Stateflow.Transition(par);
    t.Source = jn; t.Destination = st{1};
    try, t.ExecutionOrder = numel(D.start_states) + 1; catch, end
end
% 전이 (표의 차례 = 실행 차례)
for i = 1:n
    tr = S{i,3};
    for k = 1:size(tr,1)
        j = find(strcmp(D.names, tr{k,2}));
        t = Stateflow.Transition(par);
        t.Source = st{i}; t.Destination = st{j};
        if strcmp(cmode, 'vflat')
            t.LabelString = ['[v_run > 0.5 && (' tr{k,1} ')]'];   % 음성 중단이면 상태를 멈춤
        else
            t.LabelString = ['[' tr{k,1} ']'];
        end
        try, t.ExecutionOrder = k; catch, end
        if k > 1   % 두 번째 전이(시간 초과)는 휘어지게
            try, t.SourceOClock = 4; t.DestinationOClock = 8; catch, end
        end
    end
end
if ~hier && n == 17
    try, tidy_chart(par, st, D); catch err, warning('[build] 차트 배치 정리 실패 — 동작에는 상관없음: %s', err.message); end
end
end

function tidy_chart(par, st, D)
% 차트 그림만 다시 배치 (상태·전이·조건·실행 차례는 그대로)
%   네 열 뱀 모양: 1열 ↓ (출발~베이 앞), 2열 ↑ (도킹), 3열 ↓ (부표 선회), 4열 ↑ (WP2~종료)
%   전이 조건은 선 오른쪽에, 두 번째 전이(시간 초과)는 오른쪽으로 휘게
cr = [1 1; 1 2; 1 3; 1 4; 1 5; 2 5; 2 4; 2 3; 2 2; 3 2; 3 3; 3 4; 3 5; 4 5; 4 4; 4 3; 4 2];
W = 240; H = 120; PX = 620; PY = 200; x0 = 60; y0 = 60;
xy = @(i) [x0 + (cr(i,1)-1)*PX, y0 + (cr(i,2)-1)*PY];
for i = 1:numel(st)
    p = xy(i);
    st{i}.Position = [p(1) p(2) W H];
end
% 시작 분기점: GateFollow 오른쪽
jx = x0 + W + 200; jy = y0 + H/2;
jn = par.find('-isa', 'Stateflow.Junction', '-depth', 1);
for k = 1:numel(jn), jn(k).Position.Center = [jx jy]; end
tr = par.find('-isa', 'Stateflow.Transition', '-depth', 1);
for k = 1:numel(tr)
    t = tr(k);
    s = t.Source; d = t.Destination;
    if isempty(s)   % 기본 전이
        if isa(d, 'Stateflow.Junction')
            t.SourceEndpoint = [jx, jy - 45];
        else
            t.SourceEndpoint = [x0 + W/2, y0 - 35];
        end
        continue;
    end
    if isa(s, 'Stateflow.Junction')
        i = find(cellfun(@(q) q == d, st), 1);
        if isempty(i), continue; end
        p = xy(i);
        switch i
            case 1      % GateFollow: 왼쪽으로 곧게
                t.DestinationOClock = 3;
                setlab(t, [x0 + W + 25, y0 + H/2 - 22]);
            case 3      % ToDock: 아래 왼쪽으로
                t.DestinationOClock = 2;
                setlab(t, [x0 + W + 110, y0 + PY + H + 25]);
            case 10     % ToRed: 오른쪽 아래로
                t.DestinationOClock = 10;
                setlab(t, [p(1) - 190, p(2) - 25]);
            otherwise   % 4열 (ToWP2 · Avoid): 오른쪽 바깥으로 돌아서
                t.DestinationOClock = 3;
                q = xy(17);   % 4열 맨 위 (Finish)
                t.MidPoint = [p(1) + W + 70 + 50*(i == 14), q(2) + H/2 + PY*(i == 14)];
                setlab(t, [p(1) + W + 15, p(2) + H/2 + 4]);
        end
        continue;
    end
    i = find(cellfun(@(q) q == s, st), 1);
    j = find(cellfun(@(q) q == d, st), 1);
    if isempty(i) || isempty(j), continue; end
    a = xy(i); b = xy(j);
    second = t.ExecutionOrder > 1;
    if cr(i,1) == cr(j,1)                       % 같은 열 (위↓ 아래↑)
        down = b(2) > a(2);
        my = (max(a(2), b(2)) + min(a(2), b(2)) + H) / 2;   % 두 상태 사이 틈 가운데
        if ~second
            if down, t.SourceOClock = 6; t.DestinationOClock = 12;
            else,    t.SourceOClock = 12; t.DestinationOClock = 6; end
            setlab(t, [a(1) + W/2 + 8, my - 9]);
        else
            if down, t.SourceOClock = 4; t.DestinationOClock = 2;
            else,    t.SourceOClock = 2; t.DestinationOClock = 4; end
            t.MidPoint = [a(1) + W + 45, my];
            setlab(t, [a(1) + W + 52, my + 6]);
        end
    else                                         % 옆 열로 (같은 줄)
        t.SourceOClock = 3; t.DestinationOClock = 9;
        setlab(t, [a(1) + W + 15, a(2) + H/2 - 22]);
    end
end
end

function setlab(t, xy)
try
    lp = t.LabelPosition; lp(1:2) = xy; t.LabelPosition = lp;
catch
end
end

% =====================================================================
function add_mf(mdl, name, code, p)
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos(p(1), p(2), p(3), p(4)));
rt = sfroot;
m  = rt.find('-isa','Simulink.BlockDiagram','Name',mdl);
ch = m.find('-isa','Stateflow.EMChart','Path',blk);
ch.Script = code;
d = ch.find('-isa','Stateflow.Data','Name','P');
if ~isempty(d)
    d.Scope = 'Parameter';
    try, d.Tunable = false; catch, end
end
end

function set_mf_sampletime(mdl, name, ts)
% 찾지 못하면 빈 객체에 넣어도 오류가 안 나서 조용히 -1(상속)로 남았음 → 찾았는지·들어갔는지 꼭 확인
rt = sfroot;
ch = rt.find('-isa','Stateflow.EMChart','Path',[mdl '/' name]);
if isempty(ch)
    warning('[build] %s/%s MATLAB Function 을 못 찾음 — 표본시간을 %s 로 손으로 둘 것', mdl, name, ts);
    return
end
ch.SampleTime = ts;
if ~strcmp(ch.SampleTime, ts)
    warning('[build] %s 의 표본시간이 %s 로 안 들어감 (지금 %s)', name, ts, ch.SampleTime);
end
end

function add_bussel(mdl, name, sigs, xy)
blk = [mdl '/' name];
add_block('simulink/Signal Routing/Bus Selector', blk, 'Position', pos(xy(1), xy(2), 10, 70));
set_param(blk, 'OutputSignals', sigs);
end

function add_ros2_sub(mdl, name, topic, mtype, xy)
blk = [mdl '/' name];
add_block('ros2lib/Subscribe', blk, 'Position', pos(xy(1), xy(2), 100, 50));
sl_set(blk, {'topicSource','TopicSource'}, 'specify your own');
sl_set(blk, {'topic','Topic'}, topic);
tp_ros_set_type(blk, mtype);
sl_set(blk, {'sampleTime','SampleTime'}, num2str(evalin('base','P.Ts')));
end

function add_ros2_pub(mdl, name, topic, mtype, xy)
blk = [mdl '/' name];
add_block('ros2lib/Publish', blk, 'Position', pos(xy(1), xy(2), 100, 40));
sl_set(blk, {'topicSource','TopicSource'}, 'specify your own');
sl_set(blk, {'topic','Topic'}, topic);
tp_ros_set_type(blk, mtype);
end

function add_ros2_blank(mdl, name, mtype, xy)
blk = [mdl '/' name];
add_block('ros2lib/Blank Message', blk, 'Position', pos(xy(1), xy(2), 80, 40));
tp_ros_set_type(blk, mtype);
sl_set(blk, {'sampleTime','SampleTime'}, num2str(evalin('base','P.Ts')));
end

function sl_set(blk, names, val)
% 블록 매개변수 이름이 버전마다 달라도 되게 — 대소문자 무시로 맞는 것을 찾아 넣음
dp = fieldnames(get_param(blk, 'DialogParameters'));
for i = 1:numel(names)
    k = find(strcmpi(dp, names{i}), 1);
    if ~isempty(k)
        try
            set_param(blk, dp{k}, val);
            return;
        catch err
            if i == numel(names), rethrow(err); end
        end
    end
end
fprintf(2, '[build] %s 에서 %s 를 못 찾음. 이 블록의 매개변수:\n', blk, strjoin(names, '/'));
disp(dp');
error('build_tp:param', '블록 매개변수 이름을 sl_set 호출에 더할 것');
end

function p = pos(x, y, w, h)
p = [x y x+w y+h];
end
