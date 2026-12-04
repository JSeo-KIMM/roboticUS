---
name: us-robot-scan
description: Robotic ultrasound scanning with a UR robot, a force/torque sensor between flange and probe, a probe-mounted RealSense (color+depth) and an overview camera. Use for any task that moves the probe onto a phantom or patient model - contacting the skin, holding or sweeping with force control, aligning the probe to the skin normal, finding anatomy (xiphoid, kidney, liver...) and focal lesions (round hyper/hypoechoic nodules), recording ultrasound video and an experiment-monitoring webcam - and for planning, debugging or recovering such robot runs.
---

# Robotic ultrasound scanning (us-robot-scan)

이 스킬은 실제 로봇 초음파 실험에서 얻은 노하우다. 로봇을 움직이는 일이므로 **안전 규칙이 무엇보다 우선**한다.
세부 내용은 `reference/`에 있고, 필요한 문서만 골라 읽는다.

| 문서 | 언제 읽나 |
|---|---|
| [reference/safety.md](reference/safety.md) | **로봇을 움직이기 전 항상.** 사전 검사, 힘 한계, 사고 복구 |
| [reference/setup-and-connections.md](reference/setup-and-connections.md) | 새 장비·새 세션 시작, 연결 점검, 설정 파일 |
| [reference/calibration.md](reference/calibration.md) | 프로브를 기울여야 할 때, 프로브/카메라를 다시 장착했을 때 |
| [reference/force-control.md](reference/force-control.md) | 접촉, 유지, 스캔의 힘 제어 값과 판정 방법 |
| [reference/perception.md](reference/perception.md) | 카메라로 표면·법선·척추·젤 찾기, 초음파 영상 판정 |
| [reference/anatomy-targets.md](reference/anatomy-targets.md) | 명치, 신장(단축/장축), 간 병변 등 해부학적 목표 찾는 순서 |
| [reference/lessons.md](reference/lessons.md) | 날짜별 실패·성공 기록. 비슷한 작업 전에 훑어본다 |

스크립트는 `${CLAUDE_PLUGIN_ROOT}/skills/us-robot-scan/scripts/`에 있다 (아래 "스크립트" 절).

## 절대 규칙

1. **연결 문제(로봇, FT 센서, 카메라, 캡쳐보드)는 고치려 하지 말고 멈추고 사용자에게 알린다.** 사용자가 점검 후 다시 실행한다.
2. **로봇을 움직이기 전**에 다음을 한다.
   - overview 카메라를 찍어 작업 공간에 사람 손이나 몸이 없는지 본다.
   - 계획한 모든 자세(대기, 접촉 깊이, 회전 자세, 경로 끝점)를 `precheck`로 검사한다 (안전 한계 + 역기구학 + 관절 변화량).
3. **접촉력 상한은 사용자가 정한 값을 지킨다** (기본 3 N). |F|에는 스캔 마찰(약 1 N)이 더해지므로, 목표 누르는 힘은 상한보다 충분히 낮게 잡는다 (3 N 상한이면 1.8 N, 저힘 요청이면 0.5 N).
4. **사용자가 명령을 거절해도 이미 실행이 시작됐을 수 있다.** 로봇이 움직이는 명령은 짧게 나눠 실행하고, 실행 후 상태(TCP, 안전 상태)를 읽어 확인한다.
5. 로봇이 이상하면(리밋, 보호 정지, 제어 스크립트 실패) **그 자리에서 멈추고** 상태를 읽기만 한 뒤 보고한다. 펜던트 팝업은 사용자가 해제한다.
6. 끝나면 항상 원점(시작 자세)으로 돌아간다. 프로브 축 방향 후퇴 → 시작 높이로 상승 → 시작 자세 순서로.

## 표준 작업 흐름

1. **점검:** `/us-robot-scan:precheck` 또는 [setup-and-connections.md](reference/setup-and-connections.md). 읽기 전용으로 연결, 로봇 모드(7 = RUNNING), 안전 모드(1 = NORMAL), 현재 TCP와 카메라 영상을 확인한다.
2. **장면 이해:** 두 카메라 영상을 본다. 팬텀 자세(누움/엎드림, 머리 방향), 젤 위치, 프로브와의 거리. 이전 실험 이후 팬텀이나 로봇이 옮겨졌으면 **이전 좌표를 쓰지 않는다.**
3. **좌표 연결:** probe camera depth → base 좌표 ([calibration.md](reference/calibration.md)). 처음이거나 장착이 바뀌었으면 피벗 캘리브레이션부터 한다.
4. **계획:** 목표점, 피부 법선, 경로를 계산하고 계획 그림을 저장해 보여준다. 기울기가 35°를 넘거나 precheck에 걸리면 계획을 바꾼다.
5. **실행:** 짧은 단계로 나눈다 (탐색 → 판정 → 유지/회전). 탐색에서 찾은 목표로 돌아갈 때는 같은 줄·같은 자세로 미끄러져 들어간다 (젤이 쓸려 있다). 매 단계 녹화(`*.mp4`, `*_raw.mp4`)하고 프레임별 위치 CSV를 남긴다.
6. **판정:** 초음파 프레임을 접촉 시트(위치별 썸네일)로 만들어 직접 보고 판단한다. 자동 검출기는 보조로만 쓴다.
7. **기록:** 작업이 끝나면 `/us-robot-scan:retro`로 새 노하우를 이 스킬에 반영한다.

## 스크립트

경로: `${CLAUDE_PLUGIN_ROOT}/skills/us-robot-scan/scripts/`

먼저 `config.example.yaml`을 실험 폴더에 `us_robot_config.yaml`로 복사해 장비 값을 채운다 (또는 `US_ROBOT_CONFIG` 환경 변수로 경로 지정).
스크립트는 실험 폴더에서 실행해야 결과 파일이 그곳에 저장된다. 예:
`cd <실험 폴더> && conda run -n <env> python "${CLAUDE_PLUGIN_ROOT}/skills/us-robot-scan/scripts/us_normal.py" --hold 10`

| 스크립트 | 용도 |
|---|---|
| `us_scan.py` | 수직 프로브(자세 고정)로 접근 → 힘 유지 → 직선 스캔 → 복귀. `--dx --dy --scan --hold --tag` |
| `us_normal.py` | 피부 법선에 맞춰 프로브를 세우고 접촉 유지. 기본은 젤 자동 검출, `--u --v`로 camera1 픽셀 지정. 공용 함수(캘리브레이션, depth→base, 평면 맞춤, 자세 계산) 모듈 |
| `us_kidney_scan.py` | 척추 검출 → 척추 옆 경로 스캔(엎드린 자세). `--lat --s0 --s1 --speed --hold` |
| `us_kidney_views.py` | 힘 제어 `Robot` 클래스, `precheck`, 탐색(`--search-only`), 단축 → 90° → 장축. `--force --view-dy` |
| `us_kidney_axes.py` | 지정 위치에서 `explore`(90° 돌려 좌우 탐색) / `views`(단축 10 s → 장축 10 s). `--normal-y` |
| `kidney_detect.py` | 신장 단축 단면 검출기 (광선 방식, 보조용) |
| `us_liver_search.py` | 두 점 사이 탐색(`sweep`), 지점 유지(`hold`), 미끄러져 들어가 유지(`--end-hold`), 어두우면 더 누르기, 병변 표시, `STOP_HOLD`로 멈춤. `--normal-at --force --speed --hold-max --plan-only` |
| `lesion_detect.py` | 둥근 병변(고/저에코) 검출기와 추적기, 표시 (보조용) |
| `contact_sheet.py` | 녹화와 frames.csv로 위치별 썸네일 시트 (판정의 주 방법) |
| `monitor_cam.py` | 실험 모니터링 웹캠 창(왼쪽 위)과 녹화 (`REC_ON` 플래그 파일) |
| `us_config.py`, `config.example.yaml` | 장비별 설정 |

스크립트는 **참고 구현**이다. 새 장비나 새 목표에 맞게 고쳐 쓰고, 고친 점은 retro로 반영한다.
필요 패키지: `ur_rtde`, `python-can`, `opencv-python`(headless면 창은 pygame 사용), `pygame`, `pyrealsense2`, `numpy`, `scipy`, `pyyaml`, 그리고 FT 센서 라이브러리(설정의 `ft_sensor.lib_path`).

## 보고 방식

- 사용자에게는 결과(성공/실패, 힘 최댓값, 영상 판정)와 저장 파일을 먼저 말한다.
- 실패나 예상과 다른 점(로봇이 옮겨짐, 센서 0점 변화, 영상 일부가 어두움)은 숨기지 않고 원인 추정과 함께 알린다.
- 영상 판정 근거(어떤 구조가 보이는지)를 적고, 대표 프레임을 그림으로 저장한다.
