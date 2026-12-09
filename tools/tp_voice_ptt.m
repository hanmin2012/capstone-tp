function tp_voice_ptt(folder)
% TP_VOICE_PTT  F3 — 버튼 하나짜리 음성 명령 창 (Windows 마이크). 누르면 2.5 초 녹음해 voice_in/ 에 wav 로 둠.
%   WSL 의 tp_voice_node.py 가 그 폴더를 지켜보다 인식해 /tp/voice 로 냄 → Simulink VoiceIn → Stateflow.
%   >> tp_voice_ptt                 % 저장소의 voice_in/ (WSL 에서 같은 폴더가 보여야 함)
%   >> tp_voice_ptt('D:\다른\폴더')
%   말할 것: "시작" · "정지" · "목표 변경 파랑 네모" 처럼 색과 모양을 같이
if nargin < 1
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'voice_in');
end
if ~exist(folder, 'dir'), mkdir(folder); end
f = figure('Name', 'TP 음성 명령 (F3)', 'NumberTitle', 'off', 'MenuBar', 'none', 'Position', [100 100 360 170]);
uicontrol(f, 'Style', 'text', 'Position', [10 120 340 40], 'FontSize', 10, ...
    'String', sprintf('누르고 2.5 초 안에 말하기\n"시작" · "정지" · "목표 변경 빨강 삼각형"'));
st = uicontrol(f, 'Style', 'text', 'Position', [10 10 340 30], 'String', ['폴더: ' folder]);
uicontrol(f, 'Style', 'pushbutton', 'Position', [80 50 200 60], 'FontSize', 14, 'String', '말하기 (2.5 s)', ...
    'Callback', @(b, ~) rec(b, st, folder));
end

function rec(b, st, folder)
set(b, 'Enable', 'off', 'String', '듣는 중…'); drawnow;
r = audiorecorder(16000, 16, 1);
recordblocking(r, 2.5);
x = getaudiodata(r);
fn = fullfile(folder, sprintf('cmd_%s.wav', datestr(now, 'HHMMSS_FFF')));
tmp = [fn '.part'];
audiowrite([tmp '.wav'], x, 16000);
movefile([tmp '.wav'], fn);          % 다 쓴 뒤에 이름을 바꿔 노드가 반쯤 쓴 파일을 읽지 않게
set(st, 'String', sprintf('보냄: %s', fn));
set(b, 'Enable', 'on', 'String', '말하기 (2.5 s)');
end
