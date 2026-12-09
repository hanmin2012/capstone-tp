function T = tp_verify_bonus()
% TP_VERIFY_BONUS  가산 F 기능을 Simulink 없이(같은 함수로) 전 구간 돌려 본 임무를 망치지 않는지 확인
%   >> addpath core sim tools; T = tp_verify_bonus();     (MATLAB 또는 Octave, 한 번에 약 2 분 × 5)
%   결과: results/tp_bonus_offline.csv  — README 7 장의 표
%   1 기본(가산 모두 끔)  2 F4 학습 정책  3 F1 LLM 명령(results/f1_llm/tp_llm_cmd.json)
%   4 F3 음성 시각표(3 s 시작 · 20 s 파랑네모로 변경 · 100 s 중단 · 110 s 인식실패 · 130 s 재개)
%   5 F1 시작 상태 ToDock (중간부터 연습)
root = fileparts(fileparts(mfilename('fullpath')));
S = {};
P = tp_params();                                   S(end+1,:) = {'기본 (가산 모두 끔)', P};
P = tp_params(); P.rl_on = 1;                      S(end+1,:) = {'F4 학습 정책 (위치유지 2·15)', P};
P = tp_params(); P = tp_llm_apply(P);              S(end+1,:) = {'F1 LLM 명령 적용', P};
P = tp_params(); P.voice_on = 1; P.voice_sim = 1;
P.voice_sched(1:5,:) = [3 1 0 0; 20 3 3 3; 100 2 0 0; 110 9 0 0; 130 1 0 0];
                                                   S(end+1,:) = {'F3 음성 (시작·변경·중단·실패·재개)', P};
P = tp_params(); P.start_state = 3; P.start = [4.0 -2.6 0];
                                                   S(end+1,:) = {'F1 시작 상태 ToDock', P};
fid = fopen(fullfile(root, 'results', 'tp_bonus_offline.csv'), 'w');
fprintf(fid, 'case,finished,T_total_s,A,B,bay_target,bay_sel,min_clear_m,contacts,rms_psi_deg,rms_pos_m,wp1_judge_s,wp2_judge_s,paused_s,rl_frac_hold\n');
T = cell(size(S,1), 1);
for i = 1:size(S,1)
    L = tp_ref_sim(S{i,2}, struct('Fdelay', true, 'verbose', false));
    s = L.summary;
    jt = [NaN NaN]; st = [2 15];
    for q = 1:2
        k = find(L.mstate == st(q));
        if ~isempty(k)
            kk = find(L.jd(k, 3*(q-1)+3) > 0.5, 1);
            if ~isempty(kk), jt(q) = L.t(k(kk)) - L.t(k(1)); end
        end
    end
    hk = L.mstate == 2 | L.mstate == 15;
    fprintf(fid, '"%s",%d,%.1f,%d,%d,%d,%d,%.2f,%d,%.2f,%.3f,%.1f,%.1f,%.1f,%.2f\n', S{i,1}, s.finished, s.T_total, ...
        s.A, s.B, s.bay_target, s.bay_sel, s.min_clear_all, s.contacts_all, s.rms_psi, s.rms_pos, jt(1), jt(2), ...
        sum(L.paused) * S{i,2}.Ts, mean(L.rl(hk)));
    fprintf('[bonus] %-32s 완주 %d  %.1f s  A %d  B %d  최소여유 %.2f m\n', S{i,1}, s.finished, s.T_total, s.A, s.B, s.min_clear_all);
    T{i} = s;
end
fclose(fid);
end
