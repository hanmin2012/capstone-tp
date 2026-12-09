function [vin, vs_next] = tp_voice_step(t, msg, vs, P)
%#codegen
% TP_VOICE_STEP  F3 — 음성 명령을 차트 입력으로 (VoiceIn 블록). P.voice_on = 0 (기본) 이면 늘 [1 지정색 지정모양 0]
%   msg = /tp/voice [seq cmd col shp conf]  (가재보판, ai/f3_voice/tp_voice_node.py 가 냄)
%         오프라인판은 msg 대신 P.voice_sched 행 [시각 명령 색 모양] 을 시각 순서대로 씀 (시각 < 0 은 빈 줄)
%   명령: 1 시작 · 2 중단 · 3 목표(지정 표식) 변경 · 9 인식 실패(노드가 거부함 — 아무것도 안 바꿈)
%   vs  = [v_run col shp 마지막seq 마지막명령 처리한sched수]
%   vin = [v_run col shp 마지막명령]  → v_run 은 Stateflow (Run/Paused), col·shp 는 BaySelect 로
%   안전: 음성을 켜면 "시작" 을 들을 때까지 Paused(제자리 정지)에서 기다림. 모르는 명령·범위 밖 값은 버림.
vs_next = vs;
if P.voice_on < 0.5
    vin = [1, P.dock_target_col, P.dock_target_shp, 0];
    return;
end
if vs(4) < -0.5                       % 처음 한 번
    vs_next = [0, P.dock_target_col, P.dock_target_shp, 0, 0, 0];
end
cmd = 0; a1 = 0; a2 = 0;
if P.voice_sim > 0.5                  % 오프라인 시험: 시각표
    k = round(vs_next(6)) + 1;
    if k <= size(P.voice_sched, 1)
        if P.voice_sched(k,1) >= 0 && t >= P.voice_sched(k,1)
            cmd = P.voice_sched(k,2); a1 = P.voice_sched(k,3); a2 = P.voice_sched(k,4);
            vs_next(6) = k;
        end
    end
else                                  % 가재보: 새 seq 일 때만
    if msg(1) > 0 && abs(msg(1) - vs_next(4)) > 0.5
        vs_next(4) = msg(1);
        cmd = msg(2); a1 = msg(3); a2 = msg(4);
    end
end
c = round(cmd);
if c == 1
    vs_next(1) = 1; vs_next(5) = 1;
elseif c == 2
    vs_next(1) = 0; vs_next(5) = 2;
elseif c == 3
    if any(round(a1) == 1:5) && any(round(a2) == 1:3)
        vs_next(2) = round(a1); vs_next(3) = round(a2); vs_next(5) = 3;
    end
elseif c ~= 0
    vs_next(5) = 9;                   % 인식 실패 — 상태 그대로
end
vin = [vs_next(1), vs_next(2), vs_next(3), vs_next(5)];
end
