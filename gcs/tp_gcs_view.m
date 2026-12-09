function tp_gcs_view(t, nav, mis, ref, F, jd, rms, stat)
% TP_GCS_VIEW  위성지도 GCS — 모니터링 전용 (규정 4.2(12): 명령을 내보내지 않음)
%   D1 위성지도 위 실시간 항적 · D2 선수방향(선체 도형·화살표) · D3 현재 모드 글자(Stateflow 상태)
%   D4~D7 명령 대비 실제 그래프 넷(헤딩·surge·sway·위치) + 주행 중 RMS
%   Simulink 의 GCS 블록이 P.gcs_every 마다 extrinsic 으로 부름. 그리기는 선의 값만 바꿈(빠르게).
persistent H buf nb P D tlast
if ischar(t) && strcmp(t, 'init')
    % tp_gcs_view('init') — 창과 위성지도를 미리 만듦 (처음 받는 데 20 초쯤 걸려 Run 직후 멈추는 것을 막음)
    P = evalin('base','P'); D = tp_mission_def();
    if isempty(H) || ~isfield(H,'fig') || ~isvalid(H.fig), H = make_window(P); drawnow; end
    nb = 0; buf = nan(4000, 13); tlast = [];
    return
end
t = double(t);
% GCS 블록 표본시간이 모델에서 -1(상속 = 제어주기 0.05 s)로 남아 1 초에 20 번 다시 그려
% Simulink 가 실시간의 0.25 배로 느려졌음 → 여기서 P.gcs_every 마다만 그림
if ~isempty(tlast) && ~isempty(P) && t >= tlast && t - tlast < P.gcs_every - 1e-6
    return
end
if isempty(H) || ~isfield(H,'fig') || ~isvalid(H.fig)
    P = evalin('base','P'); D = tp_mission_def();
    H = make_window(P);
    nb = 0; buf = nan(4000, 13);
end
if ~isempty(tlast) && t < tlast, nb = 0; buf(:) = nan; end   % 새 시행 → 항적 지움
tlast = t;
nav = double(reshape(nav,1,[])); mis = double(reshape(mis,1,[])); ref = double(reshape(ref,1,[]));
F = double(reshape(F,1,[])); jd = double(reshape(jd,1,[])); rms = double(reshape(rms,1,[]));
stat = double(reshape(stat,1,[])); t = double(t);
[la, lo] = ned2ll(nav(1), nav(2), P);
nb = nb + 1;
if nb > size(buf,1), buf = [buf(2:end,:); nan(1,13)]; nb = size(buf,1); end
buf(nb,:) = [t la lo ref(1)*180/pi nav(3)*180/pi ref(2) nav(4) ref(3) nav(5) ref(5) nav(1) ref(6) nav(2)];
B = buf(1:nb,:);
% ---- 지도: 항적 · 선체 · 선수방향
set_ll(H.track, B(:,2), B(:,3), H.geo);
s = 3;                                   % 보기 쉽게 3 배 (실습 boat_scale)
hx = s*[2.45 -2.45 -2.45 2.45 3.2 2.45]; hy = s*[1.23 1.23 -1.23 -1.23 0 1.23];
ps = nav(3);
pn = nav(1) + hx*cos(ps) - hy*sin(ps); pe = nav(2) + hx*sin(ps) + hy*cos(ps);
[hla, hlo] = ned2ll(pn, pe, P);
set_ll(H.hull, hla, hlo, H.geo);
[ala, alo] = ned2ll(nav(1) + [0 12]*cos(ps), nav(2) + [0 12]*sin(ps), P);
set_ll(H.head, ala, alo, H.geo);
[tla, tlo] = ned2ll(ref(5), ref(6), P);
set_ll(H.tgt, tla, tlo, H.geo);
% WP 링 색: 들어가면 노랑, 판정 받으면 초록
cr = {[1 0.5 0], [1 1 0], [0 0.85 0]};
set(H.ring1, 'Color', cr{1 + (jd(1) < P.wp_R) + (jd(3) > 0.5)*(1 + (jd(1) >= P.wp_R))});
set(H.ring2, 'Color', cr{1 + (jd(4) < P.wp_R) + (jd(6) > 0.5)*(1 + (jd(4) >= P.wp_R))});
% ---- 그래프 넷 (최근 120 초) — 축 배치·범례 다시 계산이 무거워 2 초마다만 (지도는 매번)
if mod(nb, 4) == 1 || nb <= 1
w = B(:,1) > t - 120;
set(H.l(1), 'XData', B(w,1), 'YData', B(w,4));  set(H.l(2), 'XData', B(w,1), 'YData', B(w,5));
set(H.l(3), 'XData', B(w,1), 'YData', B(w,6));  set(H.l(4), 'XData', B(w,1), 'YData', B(w,7));
set(H.l(5), 'XData', B(w,1), 'YData', B(w,8));  set(H.l(6), 'XData', B(w,1), 'YData', B(w,9));
set(H.l(7), 'XData', B(w,1), 'YData', B(w,10)); set(H.l(8), 'XData', B(w,1), 'YData', B(w,11));
set(H.l(9), 'XData', B(w,1), 'YData', B(w,12)); set(H.l(10),'XData', B(w,1), 'YData', B(w,13));
for i = 1:4, set(H.ax(i), 'XLim', [max(0, t-120) max(t, 10)]); end
end
% ---- 글자 (D3 현재 모드 = Stateflow 상태 이름)
ms = max(1, min(round(mis(1)), numel(D.names)));
seg = D.segment_of_state(ms);
ext = '';
if numel(mis) >= 12 && mis(12) > 0.5, ext = '   ■ 음성 중단 — 제자리 정지 (Paused)'; end   % 가산 F3
if P.rl_on > 0.5 && (ms == 2 || ms == 15), ext = [ext '   ◆ 학습 정책(RL)']; end            % 가산 F4
set(H.mode, 'String', sprintf('구간 %d/7 · %s  [%s]%s', seg, D.label_kr{ms}, D.names{ms}, ext));
set(H.info, 'String', sprintf(['t = %6.1f s   위도 %.7f  경도 %.7f   북 %7.2f  동 %7.2f m   선수 %6.1f°   u %5.2f  v %5.2f m/s\n' ...
    '추력 L %5.0f  R %5.0f  B %5.0f N    WP1 %5.1f m (%3.1f s%s)   WP2 %5.1f m (%3.1f s%s)\n' ...
    'RMS  헤딩 %.2f°%s   surge %.3f%s   sway(옆걸음) %.3f%s   위치 %.2f m%s'], ...
    t, la, lo, nav(1), nav(2), nav(3)*180/pi, nav(4), nav(5), F(1), F(2), F(3), ...
    jd(1), jd(2), okmark(jd(3)), jd(4), jd(5), okmark(jd(6)), ...
    rms(1), okc(rms(1) <= P.rms_psi_ok), rms(2), okc(rms(2) <= P.rms_u_ok), ...
    rms(3), okc(rms(3) <= P.rms_v_ok), rms(4), okc(rms(4) <= P.rms_pos_ok)));
drawnow limitrate nocallbacks
end

% =====================================================================
function H = make_window(P)
delete(findall(0, 'Type', 'figure', 'Name', 'TP GCS (모니터링 전용)'));   % 남은 옛 창은 닫음 → 늘 한 개
H.fig = figure('Name','TP GCS (모니터링 전용)','NumberTitle','off','Color','w', ...
    'Position',[60 60 1500 820]);
H.geo = false;
try
    H.map = geoaxes('Parent', H.fig, 'Position', [0.03 0.22 0.47 0.74]);
    try, geobasemap(H.map, 'satellite'); catch, end
    H.geo = true;
catch
    H.map = axes('Parent', H.fig, 'Position', [0.05 0.22 0.45 0.74]); axis(H.map, 'equal'); grid(H.map, 'on');
    xlabel(H.map, '동 [m]'); ylabel(H.map, '북 [m]');
end
hold(H.map, 'on');
% 코스 그림 — 게이트 · WP 링 · 도크 · 탐색 부표 · 가상경계선
W = tp_world(P);
C = W.circ;
col = {[1 0 0],[1 0.5 0],[0 0 0],[1 1 1],[1 0.5 0],[0 0.6 0]};
for k = 1:size(C,1)
    [a, b] = ned2ll(C(k,1), C(k,2), P);
    c = col{C(k,4)};
    if C(k,4) == 1 || C(k,4) == 6, if mod(k,2)==0, c = [0 0.7 0]; end, end
    if C(k,4) == 3, cc = {[1 0 0],[0 0.8 0],[1 1 0]}; c = cc{find(P.buoy_c(:,1)==C(k,1),1)}; end
    pl(H, a, b, 'o', c, 6);
end
th = linspace(0, 2*pi, 60);
[a, b] = ned2ll(P.wp1(1) + P.wp_R*cos(th), P.wp1(2) + P.wp_R*sin(th), P); H.ring1 = pl(H, a, b, '-', [1 0.5 0], 1.5);
[a, b] = ned2ll(P.wp2(1) + P.wp_R*cos(th), P.wp2(2) + P.wp_R*sin(th), P); H.ring2 = pl(H, a, b, '-', [1 0.5 0], 1.5);
for k = 1:size(W.rect,1)
    r = W.rect(k,:);
    [a, b] = ned2ll(r([1 2 2 1 1]), r([3 3 4 4 3]), P);
    pl(H, a, b, '-', [1 0.9 0.2], 1.5);
end
for k = 1:size(W.rope,1)
    [a, b] = ned2ll(W.rope(k,[1 3]), W.rope(k,[2 4]), P);
    pl(H, a, b, '-', [1 0 0], 2);
end
for s = 1:P.NSEG
    n = P.path_n(s);
    [a, b] = ned2ll(P.path(1:n,1,s), P.path(1:n,2,s), P);
    pl(H, a, b, ':', [0.7 0.9 1], 1);
end
H.track = pl(H, nan, nan, '-', [1 1 0], 2);
H.hull  = pl(H, nan, nan, '-', [0.3 0.9 1], 2);
H.head  = pl(H, nan, nan, '-', [1 0 0], 2);
H.tgt   = pl(H, nan, nan, '+', [1 0 1], 10);
if H.geo
    [a1, b1] = ned2ll(-50, -80, P); [a2, b2] = ned2ll(36, 18, P);
    geolimits(H.map, [a1 a2], [b1 b2]);
else
    axis(H.map, [-80 18 -50 36]);
end
title(H.map, 'TP — 위성지도 GCS (모니터링 전용)');
% 그래프 넷
yl = {'헤딩 [deg]','surge u [m/s]','sway v [m/s]','위치 [m]'};
for i = 1:4
    H.ax(i) = axes('Parent', H.fig, 'Position', [0.56 0.78 - 0.185*(i-1) 0.41 0.15]);
    hold(H.ax(i), 'on'); grid(H.ax(i), 'on'); ylabel(H.ax(i), yl{i});
end
H.l(1) = plot(H.ax(1), nan, nan, 'r--'); H.l(2) = plot(H.ax(1), nan, nan, 'b-');
H.l(3) = plot(H.ax(2), nan, nan, 'r--'); H.l(4) = plot(H.ax(2), nan, nan, 'b-');
H.l(5) = plot(H.ax(3), nan, nan, 'r--'); H.l(6) = plot(H.ax(3), nan, nan, 'b-');
H.l(7) = plot(H.ax(4), nan, nan, 'r--'); H.l(8) = plot(H.ax(4), nan, nan, 'b-');
H.l(9) = plot(H.ax(4), nan, nan, 'm--'); H.l(10) = plot(H.ax(4), nan, nan, 'm-');
% AutoUpdate off — 켜 두면 선 값을 바꿀 때마다 범례를 다시 계산해 느려짐
legend(H.ax(1), {'\psi_{ref}','\psi'}, 'Location','northwest', 'AutoUpdate','off');
legend(H.ax(2), {'u_{ref}','u'}, 'Location','northwest', 'AutoUpdate','off');
legend(H.ax(3), {'v_{ref}','v'}, 'Location','northwest', 'AutoUpdate','off');
legend(H.ax(4), {'x_{n,ref}','x_n','y_{n,ref}','y_n'}, 'Location','northwest', 'AutoUpdate','off');
set(H.ax(1), 'YLim', [-200 200]);
xlabel(H.ax(4), 't [s]');
H.mode = uicontrol(H.fig, 'Style','text', 'Units','normalized', 'Position',[0.03 0.15 0.47 0.05], ...
    'FontSize', 16, 'FontWeight','bold', 'BackgroundColor','w', 'ForegroundColor',[0 0.3 0.7], ...
    'HorizontalAlignment','left', 'String','');
H.info = uicontrol(H.fig, 'Style','text', 'Units','normalized', 'Position',[0.03 0.01 0.94 0.13], ...
    'FontSize', 11, 'FontName','Consolas', 'BackgroundColor','w', 'HorizontalAlignment','left', 'String','');
end

function h = pl(H, a, b, ls, c, w)
if H.geo
    if strcmp(ls,'o') || strcmp(ls,'+')
        h = geoplot(H.map, a, b, ls, 'Color', c, 'MarkerFaceColor', c, 'MarkerSize', w);
    else
        h = geoplot(H.map, a, b, ls, 'Color', c, 'LineWidth', w);
    end
else
    [n, e] = ll2ned(a, b, evalin('base','P'));
    if strcmp(ls,'o') || strcmp(ls,'+')
        h = plot(H.map, e, n, ls, 'Color', c, 'MarkerFaceColor', c, 'MarkerSize', w);
    else
        h = plot(H.map, e, n, ls, 'Color', c, 'LineWidth', w);
    end
end
end

function set_ll(h, a, b, geo)
if geo
    set(h, 'LatitudeData', a, 'LongitudeData', b);
else
    [n, e] = ll2ned(a, b, evalin('base','P'));
    set(h, 'XData', e, 'YData', n);
end
end

function [la, lo] = ned2ll(n, e, P)
la = P.lat0 + n / P.RM * 180/pi;
lo = P.lon0 + e / (P.RN * cos(P.lat0*pi/180)) * 180/pi;
end

function [n, e] = ll2ned(la, lo, P)
n = (la - P.lat0) * pi/180 * P.RM;
e = (lo - P.lon0) * pi/180 * P.RN * cos(P.lat0*pi/180);
end

function s = okmark(v)
if v > 0.5, s = ' 성공'; else, s = ''; end
end

function s = okc(b)
if b, s = '(OK)'; else, s = '(--)'; end
end
