function P = setup_params(P)
% SETUP_PARAMS  P · W · 차트 Parameter(P_*) 를 base 워크스페이스에 올림.
%   setup.m 과 모델의 InitFcn(tp_init_run) 이 부름. P 를 직접 고쳐 넘길 수도 있음.
if nargin < 1 || isempty(P)
    if evalin('base', 'exist(''P'',''var'')') && evalin('base', 'exist(''TP_KEEP_P'',''var'') && TP_KEEP_P')
        P = evalin('base', 'P');           % 사용자가 고친 P 를 지킴 (TP_KEEP_P = true)
    else
        P = tp_params();
    end
end
assignin('base', 'P', P);
assignin('base', 'W', tp_world(P));
D  = tp_mission_def();
Pc = tp_chart_params(P, D);
f = fieldnames(Pc);
for i = 1:numel(f), assignin('base', f{i}, Pc.(f{i})); end
end
