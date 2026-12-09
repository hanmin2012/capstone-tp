function tp_stop_run(mdl)
% TP_STOP_RUN  모델 StopFcn — 가재보 추진기는 명령이 끊기면 마지막 값을 붙잡으므로 0 을 한 번 더 보냄
if contains(mdl, 'vrx')
    try
        nd = ros2node('/tp_stop_once');
        tn = {'left','right','bow'};
        for i = 1:3
            pb = ros2publisher(nd, sprintf('/wamv/thrusters/%s/thrust', tn{i}), 'std_msgs/Float64');
            m = ros2message(pb); m.data = 0;
            for k = 1:3, send(pb, m); pause(0.05); end
        end
        clear nd
        fprintf('[%s] 추력 0 을 보냄\n', mdl);
    catch err
        warning('[%s] 추력 0 보내기 실패: %s', mdl, err.message);
    end
end
try
    out = evalin('base', 'out');
    L = tp_log_from_sim(out);
    assignin('base', 'tp_L', L);
    fprintf('[%s] 기록을 tp_L 로 남김 — tp_report(tp_L) 로 채점표를 봄\n', mdl);
catch
end
end
