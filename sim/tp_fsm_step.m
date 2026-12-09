function F = tp_fsm_step(F, in, D, Pc)
% TP_FSM_STEP  tp_mission_def 의 표를 Stateflow 와 같은 뜻으로 한 주기 해석함 (검증용).
%   F.state (0 = 아직 기본 전이 전), F.tin (상태 안 경과 [s]), F.out (출력 구조체), F.log
%   in : 입력 구조체,  Pc : 차트 Parameter 구조체
%   맨 위 Run / Paused (가산 F3) — Paused 는 F.paused = 1, 하위 상태 F.state 는 히스토리로 남음
if ~isfield(F, 'paused')
    F.paused = 0;
    F.sv = cell2struct(num2cell(zeros(1, numel(D.locals))), D.locals, 2);
end
vr = 1; if isfield(in, 'v_run'), vr = in.v_run; end
% ---- 맨 위: Run ↔ Paused (하위 상태 전이보다 먼저 검사 — Stateflow 의 바깥 전이 우선과 같음)
if F.paused
    if vr > 0.5
        [F.out, F.sv] = exec_pause(D.pause_exit, in, Pc, F);
        F.paused = 0;
        if F.state == 0                       % 아직 Run 에 들어간 적 없음 → 기본 전이
            F = enter(F, start_state(D, Pc), in, D, Pc);
        else                                  % 히스토리: 멈췄던 상태로 다시 들어감 (진입 동작 다시)
            F = enter(F, F.state, in, D, Pc);
        end
    end
    return;
end
if vr < 0.5
    [F.out, F.sv] = exec_pause(D.pause_entry, in, Pc, F);
    F.paused = 1;
    F.log(end+1,:) = [F.t, -1];
    return;
end
if F.state == 0
    F = enter(F, start_state(D, Pc), in, D, Pc);
    return;
end
F.tin = F.tin + F.Ts;
tr = D.states{F.state, 3};
for k = 1:size(tr,1)
    cond = regexprep(tr{k,1}, 'after\(([^,]+),\s*sec\)', '(tin_ >= ($1) - 1e-9)');
    if evalin_struct(cond, in, Pc, F.out, F.tin)
        j = find(strcmp(D.names, tr{k,2}));
        F = enter(F, j, in, D, Pc);
        break;
    end
end
end

function j0 = start_state(D, Pc)
j0 = 1;   % 기본 전이 → 분기점: [P_START == k] (차트와 같은 차례)
if isfield(Pc, 'P_START') && any(D.start_states == Pc.P_START), j0 = Pc.P_START; end
end

function F = enter(F, j, in, D, Pc)
F.state = j; F.tin = 0;
F.out = exec_struct(D.states{j,2}, in, Pc, F.out, {});
F.log(end+1,:) = [F.t, j];
end

function [out, sv] = exec_pause(code_, in, Pc, F)
% 보관 변수 sv_* (차트의 Local 데이터) 를 넣고 Paused 의 진입/탈출 동작을 실행
sv = F.sv; ln = fieldnames(sv);
in2 = in; for i = 1:numel(ln), in2.(ln{i}) = sv.(ln{i}); end
[out, loc] = exec_struct(code_, in2, Pc, F.out, ln);
for i = 1:numel(ln), sv.(ln{i}) = loc.(ln{i}); end
end

function v = evalin_struct(expr_, in, Pc, out, tin_) %#ok<INUSD>
f_ = fieldnames(in);  for i_ = 1:numel(f_), eval([f_{i_} ' = in.(f_{i_});']); end
f_ = fieldnames(Pc);  for i_ = 1:numel(f_), eval([f_{i_} ' = Pc.(f_{i_});']); end
f_ = fieldnames(out); for i_ = 1:numel(f_), eval([f_{i_} ' = out.(f_{i_});']); end
v = eval(expr_);
end

function [out, loc] = exec_struct(code_, in, Pc, out, locnames)
f_ = fieldnames(in);  for i_ = 1:numel(f_), eval([f_{i_} ' = in.(f_{i_});']); end
f_ = fieldnames(Pc);  for i_ = 1:numel(f_), eval([f_{i_} ' = Pc.(f_{i_});']); end
f_ = fieldnames(out); for i_ = 1:numel(f_), eval([f_{i_} ' = out.(f_{i_});']); end
eval(code_);
for i_ = 1:numel(f_), out.(f_{i_}) = eval(f_{i_}); end
loc = struct();
for i_ = 1:numel(locnames), loc.(locnames{i_}) = eval(locnames{i_}); end
end
