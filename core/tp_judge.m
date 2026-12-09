function [jd, js_next] = tp_judge(nav, mstate, js, P)
%#codegen
% TP_JUDGE  위치유지 판정기 (문서 3-2: 부표 중심 5 m 안, 대지속력 0.1 m/s 이하로 5 s)
%   js = [t1 ok1 t2 ok2]   jd = [d1 t1 ok1 d2 t2 ok2]
%   WP1 은 mstate 2, WP2 는 mstate 15 동안만 셈
xn = nav(1); yn = nav(2); spd = sqrt(nav(4)^2 + nav(5)^2);
js_next = js;
d1 = norm([xn yn] - P.wp1); d2 = norm([xn yn] - P.wp2);
if round(mstate) == 2
    if d1 < P.wp_R && spd <= P.wp_vstop
        js_next(1) = js(1) + P.Ts;
    else
        js_next(1) = 0;
    end
    if js_next(1) >= P.wp_hold, js_next(2) = 1; end
end
if round(mstate) == 15
    if d2 < P.wp_R && spd <= P.wp_vstop
        js_next(3) = js(3) + P.Ts;
    else
        js_next(3) = 0;
    end
    if js_next(3) >= P.wp_hold, js_next(4) = 1; end
end
jd = [d1, js_next(1), js_next(2), d2, js_next(3), js_next(4)];
end
