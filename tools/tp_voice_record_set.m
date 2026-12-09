function tp_voice_record_set(nrep)
% TP_VOICE_RECORD_SET  F3 비교표용 시험 녹음 — 화면에 나온 말을 차례로 읽으면 data/f3_voice/clean/ 에 정답 이름으로 저장
%   >> tp_voice_record_set        % 문장 12 개 × 2 번 = 24 개, 개당 2.5 초 (약 3 분)
%   그다음 WSL:  python3 ai/f3_voice/tp_voice_eval.py
if nargin < 1, nrep = 2; end
root = fileparts(fileparts(mfilename('fullpath')));
out = fullfile(root, 'data', 'f3_voice', 'clean');
if ~exist(out, 'dir'), mkdir(out); end
S = { 'start',                    '시작';
      'start',                    '출발해';
      'stop',                     '정지';
      'stop',                     '멈춰';
      'stop',                     '중단해';
      'change_blue_square',       '목표 변경 파랑 네모';
      'change_red_triangle',      '빨간 삼각형으로 바꿔';
      'change_green_circle',      '초록 동그라미로 변경';
      'change_yellow_triangle',   '목표 노랑 세모';
      'other',                    '오늘 날씨 좋다';
      'other',                    '음… 그러니까';
      'other',                    '파랑' };          % 모양이 빠진 반쪽 명령 → 거부가 정답
k = 0;
for r = 1:nrep
    for i = 1:size(S,1)
        k = k + 1;
        fprintf('\n[%d/%d] 엔터를 누르고 바로 읽으세요:   "%s"\n', k, nrep*size(S,1), S{i,2});
        input('', 's');
        a = audiorecorder(16000, 16, 1);
        fprintf('   … 녹음 중 (2.5 s)\n');
        recordblocking(a, 2.5);
        fn = fullfile(out, sprintf('%s_%02d.wav', S{i,1}, k));
        audiowrite(fn, getaudiodata(a), 16000);
        fprintf('   저장 %s\n', fn);
    end
end
fprintf('\n끝. WSL 에서:  python3 ai/f3_voice/tp_voice_eval.py\n');
end
