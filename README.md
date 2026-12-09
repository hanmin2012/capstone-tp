# TP — 텀프로젝트 종합임무 Simulink·Stateflow 모델

캡스톤디자인 2026-2 텀프로젝트(요구조건 2026-11-17판). 월드 `haeyangnuri`에서 WAM-V(선미 2 + 선수 1 추진기)가
**출발선 → 게이트 6쌍 → WP1 → 도킹(옆걸음) → 3색 부표 선회 → WP2 → 장애물 회피 → 종료 게이트**를 한 번에 연속으로 돈다.
제어는 모두 Simulink 안에 있고, 파이썬(ROS 2)은 인지만 한다.

| 결과 요약 | 값 |
|---|---|
| 가재보 5회 반복 (`results/tp_runs.csv`) | **5/5 완주 · 모두 A 40 · B 19 · 접촉 0 · 경계 이탈 0**, 평균 536.9 s (최단 475.2 s) |
| 오프라인 (`TP_offline`, 지금 파라미터) | 441.2 s 완주 · A 40 · B 20 (초록 원형 기준, 외란 켜면 441.0 s) |
| 제어 성능 D4–D7 (가재보 5회) | 헤딩 2.9–4.0° · surge 0.13–0.16 · sway 0.04–0.07 · 위치 0.33–0.35 m (기준 5° · 0.2 · 0.15 · 1.0 m 모두 통과) |
| 가산 F1–F4 | 모두 구현·비교표 있음, 기본은 꺼짐 (7장) |

## 1. 실행

필요: Windows MATLAB **R2024b** + Simulink + Stateflow (가재보판은 ROS Toolbox도). 모델 `.slx` 두 개가 저장소에 들어 있어 빌드할 필요 없다.
저장소는 **Windows 쪽 폴더에 clone** 한다 — MATLAB은 그 폴더를, WSL은 `/mnt/c/...`로 같은 폴더를 쓴다.

### 1-1. Simulink만 (가재보 없이)
```matlab
setup                        % 경로 · 파라미터 · 차트 Parameter · GCS 창
open_system('TP_offline')    % → Run (8배속, GCS 창)
tp_report(out)               % 끝나면 채점표 + results/tp_runs.csv 에 한 줄
```
Simulink 없이 같은 코드: `addpath core sim tools; L = tp_ref_sim();` (MATLAB 또는 Octave, 약 1.5분, 441.2 s 완주 · A 40 · B 20).

### 1-2. 가재보 + ROS 2 (채점 방식)
준비물(저장소 밖): WSL Ubuntu 22.04 + ROS 2 Humble + Gazebo + VRX, `sudo apt install -y python3-opencv python3-numpy`,
강의자료 저장소의 `TP_haeyang/run_haeyang.sh` (`~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/`에서 찾음, 다른 곳이면 `CAPSTONE_DIR=/경로`).
```bash
cd /mnt/c/<저장소 경로>
bash stop.sh; GZ_IP=127.0.0.1 bash run_all.sh   # 가재보(haeyangnuri) + 배 풀기 + 인지 노드 (ROS_DOMAIN_ID=7)
bash stop.sh                                     # 끝나면 반드시
```
```matlab
setup; open_system('TP_vrx')    % ROS 네트워크 Domain ID 7 → Run
```
* **지정 표식**(경기 때 주어짐): `setup.m` 맨 위 두 줄. 색 `1 빨강 2 초록 3 파랑 4 주황 5 노랑`, 모양 `1 삼각형 2 원형 3 네모`.
* `TP_HOLD=1`을 붙이면 Run 전까지 배를 붙잡아 둔다. 이전 `TP_vrx`가 다른 MATLAB 창에서 돌고 있으면 먼저 Stop. 주행 중 가재보 일시정지 금지.

## 2. 모델 구조

```
① 센서·인지 입력 ─► ② 미션(Stateflow, 17 상태) ─► ③ 유도·판단 ─► ④ 제어(PID·RL) ─► ⑤ 추력 배분 ─► 추진기 3개
   GPS·Odometry→NED, /tp/gate·placard·search·obstacle (파이썬 인지)         ⑥ 실시간 계측(Scope D4~D7)·GCS·기록
```
최상위 화면은 ①–⑥ 색 영역. `TP_offline`은 ①이 3자유도 운동모델 + 인지 흉내로 바뀐다.
`build_tp.m`은 `.slx`가 깨졌거나 `build_tp.m`·`core/tp_mission_def.m`을 고쳤을 때만 쓴다(반드시 R2024b).

### 미션 차트 (Stateflow, mstate = GCS 모드 번호)

| # | 상태 | 하는 일 | 다음으로 |
|---|---|---|---|
| 1 | GateFollow | 게이트 중심 6개를 LOS로 (카메라 게이트 방위 50 % 섞음) | 마지막 점 도달 |
| 2 | HoldWP1 | 부표 옆 (6.5, −2.6)에 정지 | 판정 5 s + 0.5 s (90 s 넘으면 넘어감) |
| 3 | ToDock | WP1 부표를 서쪽으로 돌아 도크 앞 | 도달 |
| 4 | DockLook | 표식 셋을 보고 지정 표식 베이에 표를 줌 | 표 8 이상 · 2 s (15 s 넘으면 최다 표) |
| 5 | DockApproach | 고른 베이 앞 | 0.5 m · 0.15 m/s |
| 6 | DockRotate | 제자리에서 선수 서쪽(−90°) | 자세오차 < 3.4° |
| 7 | DockCrabIn | **순수 옆걸음**으로 베이 안 (횡 ≤ 0.5, 전진 ≤ 0.12 m/s) | 0.35 m · 0.1 m/s |
| 8–9 | DockStay · DockCrabOut | 5 s 정지 → 옆걸음으로 나옴 | 5 s / 도달 |
| 10 | ToRed | 도크 서쪽 모서리를 돌아 빨강 쪽 | 도달 |
| 11–13 | OrbitRed/Green/Yellow | 반경 6 m 선회 (빨·초 우현, 노랑 좌현) | 누적 372° |
| 14–15 | ToWP2 · HoldWP2 | WP2 (−11.5, −23.0), 선수 남쪽 | 판정 |
| 16 | Avoid | 장애물 구간 경로 + VFH (라이다 72 섹터) | 종료 게이트 지나 도달 |
| 17 | Finish | 정지 유지 | — |

## 3. 파일별 기능

| 파일 | 하는 일 | 채점 |
|---|---|---|
| `setup.m` · `run_all.sh` · `stop.sh` | 경로·파라미터 한 번에 / 월드·배·인지 노드 켜기·끄기 | E2 |
| `TP_offline.slx` · `TP_vrx.slx` · `build_tp.m` | 두 모델과 그 빌더 (Stateflow 차트 포함) | C1·C2·E3 |
| `core/tp_mission_def.m` | **미션 차트의 표** (상태·진입 동작·전이 조건). 빌더와 검증이 같은 표를 씀 | C1 |
| `core/tp_guidance.m` | LOS 항로추종 · 자세 유지·옆걸음 · 벡터장 부표 선회 · VFH 회피 | C2 |
| `core/tp_control.m` | 선수각 PID · surge PI · sway PI (+저항 앞먹임) | C2·D4–D6 |
| `core/tp_alloc.m` | 추력 배분 (실습 1-1 식, 포화 처리) | C3 |
| `core/tp_nav.m` | GPS → NED, 안테나 0.85 m 보정, 쿼터니언 → 선수각 | D1 |
| `core/tp_bay_select.m` · `tp_judge.m` · `tp_rms_step.m` | 베이 고르기(색+모양) · 위치유지 판정(5 m·0.1 m/s·5 s) · 주행 중 RMS | A2–A4·D4–D7 |
| `core/tp_params.m` | 모든 숫자 (`[문서]` `[추측]` `[조정]` 표시) | |
| `gcs/tp_gcs_view.m` | 위성지도 GCS (모니터링 전용) — 항적·선체·모드·명령 대비 실제 그래프·RMS | D1–D7 |
| `sim/` · `tools/` | Simulink 없는 폐루프(`tp_ref_sim`), 채점표(`tp_eval`·`tp_report`), 반복 시행 검증 | 제출물 11 |
| `ros2_ws/src/tp_perception/` | ROS 2 인지 노드 — OpenCV(게이트·표식·부표 색) + 점군. **제어 계산 없음** | C2 |
| `ai/` · `core/tp_rl_*` · `tp_llm_apply` · `tp_voice_*` | 가산 F1–F4 (7장) | F |
| `docs/TP_발표.pptx` | 최종 발표 (10장) | |


## 4. 5회 반복 집계 (가재보, 실시간)

Windows MATLAB R2024b + WSL 가재보. 접촉은 `/vrx/contacts`를 주행 내내 받아 셈(`tools/tp_rec_contacts.py`). 원자료 `results/tp_runs.csv`.

| 시행 | 시간 | 완주 | A (40) | B (20) | 접촉 | 장애물 최소여유 | RMS 헤딩 / surge / sway / 위치 |
|---|---|---|---|---|---|---|---|
| rt1 (2026-12-07) | 574.8 s | ✓ | 40 | 19 | 0 | 1.05 m | 4.01° / 0.141 / 0.047 / 0.34 m |
| rt2 (2026-12-07) | 576.1 s | ✓ | 40 | 19 | 0 | 0.94 m | 3.96° / 0.142 / 0.048 / 0.34 m |
| rl (2026-12-08, F4 위치유지) | 564.4 s | ✓ | 40 | 19 | 0 | 1.04 m | 2.89° / 0.132 / 0.041 / 0.35 m |
| run5 (2026-12-08, 속력 올린 뒤) | 494.2 s | ✓ | 40 | 19 | 0 | 1.11 m | 3.89° / 0.164 / 0.065 / 0.34 m |
| run6 (2026-12-08, 속력 올린 뒤) | 475.2 s | ✓ | 40 | 19 | 0 | 1.23 m | 3.71° / 0.154 / 0.064 / 0.33 m |
| **평균** | **536.9 s** | 5/5 | 40 | 19 | 0 | | |

* 지정 표식 초록 원형 베이를 5번 모두 바르게 골라 옆걸음으로 들어감. 빠진 1점은 B4(7분 30초 안).
* 지금 파라미터(`core/tp_params.m`) = run6 속력 + 노랑 부표 고침, 오프라인 441.2 s. 더 빠른 속력은 가재보에서 경계를 벗어나 되돌렸다.
* 집계에서 뺀 시행: 인지 노드 없이 띄운 주행, 주행 중 가재보를 일시정지한 주행, 더 빠른 속력 시험.

## 5. 남은 가정 (`tp_params.m`의 `[추측]`)

* 장애물 차단벽 끝·돔 자리(`tools/tp_read_sdf.m`로 고칠 수 있음, 5회 모두 접촉 0), 표지판 좌표, 오프라인 운동모델 계수, 인지 HSV 범위.

## 6. 규정 지킴

* 제어 명령은 Simulink에서만 나간다. GCS는 그리기만, 파이썬 인지 노드는 색·모양·방위·거리만 낸다(PID·추력 없음). 추진기 세 토픽을 모두 쓴다.
* 가산 F의 파이썬은 판단 재료만 낸다. F4 정책도 Simulink `RLPolicy` 블록 안에서 돈다(파이썬은 오프라인 학습만).

## 7. 가산 F1–F4 (기본 모두 꺼짐)

`setup.m` 맨 위 세 줄과 `run_all.sh` 환경변수로만 켠다. 꺼 두면 본 임무와 똑같다. API 키는 환경변수(`GEMINI_API_KEY`)로만 받는다.
```matlab
TP_USE_LLM = false;  TP_USE_RL = false;  TP_USE_VOICE = false;   % F1 · F4 · F3
```
```bash
TP_VLM=1 TP_VOICE=1 bash run_all.sh     # F2 VLM · F3 음성 노드
```

| 항목 | 무엇을 | 핵심 결과 | 증거 파일 |
|---|---|---|---|
| **F1 LLM** | 한국어 지시 → 시작 상태·정지점·지정 표식·머묾·속력. 안전 검증을 지나야만 적용 | 지시 32개 완전 정답 **LLM 30/32 대 규칙 파서 25/32** | `results/f1_llm/tp_llm_compare.md` · `tp_llm_eval_log.jsonl`(프롬프트·출력) |
| **F2 VLM** | 카메라 사진 → 도킹 표식 색·모양, 부표 색 | 표식 색+모양 **VLM 89/92/92 % 대 OpenCV 42/22/2 %** (원본/어둡게/뿌옇게). 부표 색은 OpenCV 85 % 대 VLM 70–78 % → 표식에만 VLM | `results/f2_vlm/tp_vlm_compare.md` · `vlm_log.jsonl` · `tp_vlm_per_image.csv` |
| **F3 음성** | wav → faster-whisper(오프라인) → 시작·중단·목표 변경. 모든 전이에 `[v_run > 0.5 && …]`, `VoicePause` 블록이 그 자리 정지 | 안전 규칙 있으면 잘못 실행 **0건**(깨끗함·10 dB·0 dB), 없으면 2–4건 | `results/f3_voice/tp_voice_compare.md` · `tp_voice_eval_log.jsonl` |
| **F4 강화학습** | 위치유지(상태 2·15)를 MLP 정책(7→16→16→3)으로, 진화전략 + 도메인 무작위화 | 오프라인 판정까지 **13.7 s 대 PID 16.5 s**, 정지 오차 0.02 대 0.32 m. 가재보 564.4 s 완주 A 40 · B 19 | `results/f4_rl/tp_rl_compare.md` · `tp_rl_curve.png` · `tp_runs.csv`의 `vrx_20261208_rl` |

키 없이 다시 만드는 법(저장된 응답 로그를 읽음): `python3 ai/f1_llm/tp_llm_eval.py` · `python3 ai/f2_vlm/tp_vlm_eval.py run` · `python3 ai/f4_rl/tp_rl_eval.py` (numpy·opencv·matplotlib 필요).
F4 학습부터: `python3 ai/f4_rl/tp_rl_train.py` (약 7분). 가산 오프라인 전 구간 검증: `sim/tp_verify_bonus.m` → `results/tp_bonus_offline.csv`.

### F3 음성 설치·켜는 법
1. WSL에서 한 번: `sudo apt install -y python3-pip` → `python3 -m pip install --target ~/.tp_voice_pkgs faster-whisper` (첫 인식 때 `small` 모델 약 0.5 GB를 받으니 인터넷 필요).
2. `setup.m`에서 `TP_USE_VOICE = true` → `setup` → `build_tp('vrx')` (음성판 `TP_vrx.slx`를 다시 만듦).
3. `TP_VOICE=1 bash run_all.sh` → Run → MATLAB `tp_voice_ptt` 버튼으로 "시작"·"정지"·"목표 변경".
4. 끝나면 `false`로 `setup` → `build_tp('vrx')`. 저장소의 `TP_vrx.slx`는 음성 끈 빌드다.

인식기가 없거나 신뢰도가 낮으면 명령은 거부되고(배는 하던 대로), 음성을 켠 배는 "시작"을 들을 때까지 출발선에서 기다린다.

## 8. 발표 자료·시연 영상
* `docs/TP_발표.pptx` — 최종 발표(10장).
* 시연 영상(출발–종료 연속, F3 음성 시연 겸함): https://youtu.be/4w_OG2WIIAw (일부 공개). 음성으로 멈춘 시간이 들어 있어 시간 채점(B4)은 4장 5회 집계를 본다.
