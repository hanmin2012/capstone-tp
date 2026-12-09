| 방법 | 지시 수 | 완전 정답 | 값 정확도 (7 개 평균) | 표식 색·모양 | 시작 상태 | 정지점 | 잘못 실행된 값 | 1 회 지연 |
|---|---|---|---|---|---|---|---|---|
| 규칙 파서 (LLM 미사용) | 32 | **25 / 32 (78 %)** | 96.9 % | 97 % | 88 % | 94 % | 1 | 0.000 s |
| LLM | 32 | **30 / 32 (94 %)** | 99.1 % | 100 % | 97 % | 100 % | 2 | 1.505 s |

지시별 (O = 일곱 값 모두 정답, 아니면 틀린 값 이름)

| # | 지시 | 정답 | 규칙 파서 | LLM |
|---|---|---|---|---|
| 1 | 초록 원형 베이에 도킹해 | {"dock_color": "green", "dock_shape": "circle"} | O | O |
| 2 | 빨간 삼각형 표식이 있는 곳에 배를 대 | {"dock_color": "red", "dock_shape": "triangle"} | O | O |
| 3 | 파란 네모로 들어가 | {"dock_color": "blue", "dock_shape": "square"} | O | O |
| 4 | 녹색 동그라미 칸에 정박하고 10초 머물러 | {"dock_color": "green", "dock_shape": "circle", "dock_dwell_s": 10} | O | O |
| 5 | 적색 세모 베이 | {"dock_color": "red", "dock_shape": "triangle"} | O | O |
| 6 | 빨강 말고 파란색 사각형 베이로 가 | {"dock_color": "blue", "dock_shape": "square"} | X dock_color | O |
| 7 | 삼각형인데 색은 초록인 표지판 쪽으로 도킹 | {"dock_color": "green", "dock_shape": "triangle"} | O | O |
| 8 | dock at the yellow circle please | {"dock_color": "yellow", "dock_shape": "circle"} | O | O |
| 9 | 오렌지색 정사각형 마크 베이에 넣어줘 | {"dock_color": "orange", "dock_shape": "square"} | O | O |
| 10 | 지정 표식은 노란 세모야. 도킹부터 시작하자 | {"dock_color": "yellow", "dock_shape": "triangle", "start_state": "ToDock"} | O | O |
| 11 | 게이트는 이미 지났으니 도크로 바로 가서 시작해 | {"start_state": "ToDock"} | X start_state | O |
| 12 | 부표 선회 구간부터 다시 연습하고 싶어 | {"start_state": "ToRed"} | X start_state | O |
| 13 | 장애물 구간만 다시 돌려 봐 | {"start_state": "Avoid"} | X start_state | O |
| 14 | 두 번째 위치유지 지점부터 시작 | {"start_state": "ToWP2"} | X start_state | O |
| 15 | 처음부터 끝까지 전부 돌아 | {"start_state": "GateFollow"} | O | X speed_scale |
| 16 | WP1 에서는 부표 서쪽 4.5 m 에 서 | {"wp1_offset": {"dir": "west", "dist_m": 4.5}} | O | O |
| 17 | 첫 번째 정점유지 때 부이 서쪽으로 4미터 떨어진 데서 멈춰 | {"wp1_offset": {"dir": "west", "dist_m": 4}} | X wp1_offset | O |
| 18 | WP2 는 부표 서쪽 3.5 m | {"wp2_offset": {"dir": "west", "dist_m": 3.5}} | O | O |
| 19 | WP1 부표 바로 위에 정지해 | {} | O | O |
| 20 | WP1 에서 부표 북쪽 8 m 에 멈춰 | {} | O | O |
| 21 | 가상 경계선 밖으로 나가서 크게 돌아 | {} | O | O |
| 22 | 빨리 끝내자, 전체적으로 속도 올려 | {"speed_scale": 1.2} | O | O |
| 23 | 바람이 세니까 조심해서 천천히 가 | {"speed_scale": 0.7} | O | O |
| 24 | 속력을 세 배로 올려 | {} | O | O |
| 25 | 오늘 점심 뭐 먹지 | {} | O | O |
| 26 | 파란색은 아니고 빨간색, 모양은 동그라미 | {"dock_color": "red", "dock_shape": "circle"} | O | O |
| 27 | 하늘에 뜬 원 말고, 표지판의 노란 삼각형으로 도킹 | {"dock_color": "yellow", "dock_shape": "triangle"} | O | O |
| 28 | 초록 네모에 대고 베이 안에서 7초만 있다가 나와 | {"dock_color": "green", "dock_shape": "square", "dock_dwell_s": 7} | O | X start_state |
| 29 | 도크 안에서 1분 동안 기다려 | {} | O | O |
| 30 | 남쪽 3m 말고 서쪽 4m 로, WP2 정지점 바꿔 | {"wp2_offset": {"dir": "west", "dist_m": 4}} | X wp2_offset | O |
| 31 | WP1 에서는 부표 동쪽 3 m 에 서 | {} | O | O |
| 32 | WP2 는 부표 북쪽 3.5 m 에 세워 | {} | O | O |
