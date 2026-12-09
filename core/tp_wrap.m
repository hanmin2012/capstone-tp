function a = tp_wrap(a)
% TP_WRAP  각을 -pi ~ +pi 로 접음 (헤딩 오차는 반드시 접어서 씀 — 실습 2-2)
a = mod(a + pi, 2*pi) - pi;
end
