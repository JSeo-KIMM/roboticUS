# 장비 구성, 설정, 연결 점검

## 기준 장비 (처음 실험 환경)

- **로봇:** Universal Robots UR3e. `ur_rtde`(`rtde_control`, `rtde_receive`)로 제어. 컨트롤러 TCP offset = 0 (플랜지 기준).
- **FT 센서:** AFT200 (플랜지와 프로브 사이). USB-to-CAN(IXXAT), socketcan `can0` 1 Mbps.
  - `sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up`
  - 센서 객체는 시작 후 처음 N개 샘플 평균을 0점으로 잡는다. 프로브가 공중에 있을 때 시작해야 한다.
- **초음파:** ALPINION E-CUBE 12, SP1-5 phased array (Cardiac 프리셋, 깊이 16 cm). HDMI 캡쳐보드를 USB 카메라(`USB3 Video`)로 읽는다 (1024×768).
- **카메라:** RealSense D405 두 대. camera1 = 공구에 장착(프로브 옆, 컬러+depth), camera2 = 전체를 보는 overview.
- **Python 환경:** conda env. 여기서는 OpenCV가 headless 빌드라 `cv2.imshow`가 안 됐다 → 영상 창은 **pygame**으로 띄운다.

## 설정 파일

`scripts/config.example.yaml` → 실험 폴더의 `us_robot_config.yaml`로 복사 (또는 `US_ROBOT_CONFIG` 환경 변수로 경로 지정).
`robot_ip`, `ft_sensor.lib_path/can_channel`, `ultrasound.capture_device/roi/mm_per_px`, `cameras.*_serial`, `probe.*`를 채운다.

장치 번호 찾기:
- 캡쳐보드: `v4l2-ctl --list-devices`에서 "USB3 Video"의 첫 번째 `/dev/videoN`. RealSense가 꽂혀 있으면 번호가 밀린다 (예: 12).
- RealSense 시리얼: `pyrealsense2.context().query_devices()`
- ROI: 캡쳐 화면 한 장을 저장해 섹터(부채꼴) 영역 좌표를 잰다. 깊이 눈금으로 mm/px를 계산한다 (16 cm에서 0.377 mm/px).

## 연결 점검 (읽기 전용, 문제가 있으면 고치지 말고 보고)

1. `ping <robot_ip>`, `ip -details link show can0` (UP, ERROR-ACTIVE, bitrate 1000000)
2. `v4l2-ctl --list-devices`, `lsusb | grep -iE "realsense|USB3 Video|IXXAT"`
3. Python(읽기만): `rtde_receive`로 TCP/관절/robot mode/safety mode/runtime, FT 센서 0점 후 값, 캡쳐 한 장, RealSense 두 대 한 장씩
4. 결과를 표로 보고한다. 특이 사항도 함께 알린다.
   - 시작 자세가 지난번과 다름 → 누가 로봇을 움직였을 수 있음
   - FT 0점 전 원래 값이 크게 바뀜 → 프로브 재장착 가능성
   - 팬텀 자세나 위치가 바뀜

## 초음파 영상

- 영상 창은 2배 크기로 띄운다 (`DISPLAY_SCALE = 2.0`). 녹화는 원래 크기로 한다.
- 녹화 fps는 `cap.get(CAP_PROP_FPS)`(30)를 쓴다. 고정 20 fps로 저장했다가 재생이 1.5배 느려진 적이 있다.
- 녹화는 두 가지를 남긴다: 상태 표시를 붙인 `*.mp4`, 초음파 ROI만 담은 `*_raw.mp4`. 프레임별 위치·힘은 `*_frames.csv`.
- 장비 화면 시계가 움직이고 freeze 표시가 없으면 장비는 동작 중이다. 접촉했는데 영상이 검으면 접촉각, 굴곡, 젤 부족 순으로 의심한다.

## 실험 모니터링 카메라 (`monitor_cam.py`)

- 실험 전체를 기록하는 USB 웹캠 (기준 실험실에서는 "실모캠"이라 부른다). 설정 `monitor_cam.device`에 `/dev/v4l/by-id/...` 경로를 쓴다 (`/dev/videoN` 번호는 바뀐다).
- 1080p 30 fps는 **MJPG**로만 나온다 (YUYV는 1080p에서 5 fps). `exposure_dynamic_framerate=0`으로 두어도 실제 약 28 fps → 녹화 fps는 시작 2 s 동안 잰 값을 쓴다.
- 녹화: `<out>/REC_ON` 파일이 있는 동안 녹화, 지우면 저장 (`monitor_YYYYmmdd_HHMMSS.mp4`, 1080p 약 70 MB/분). 사용자가 "녹화시작/녹화그만"이라고 하면 이 파일을 만들고 지운다. 창에서 `r`/`s` 키도 된다.
- 프로세스 종료는 PID로 한다. `pkill -f monitor_cam`을 같은 셸 명령줄에 쓰면 그 셸도 패턴에 걸려 죽는다 (exit 144).

## 창 배치

- 왼쪽 위: 모니터 카메라 (폭 400 px). 오른쪽 위: 초음파 창 (`place_us_window`, 창 테두리가 가로 약 28 px를 더하므로 오른쪽 여백 30 px).
- 위치는 `SDL_VIDEO_WINDOW_POS`를 `pygame.display.set_mode` 전에 정한다. `xwininfo -name <제목>`으로 확인.

## precheck에 남길 것

- 0점 전 FT 원래 값 (기준 장비 2026-12-04: Fx −0.27, Fy −9.03, Fz −8.71 N, 프로브 수직). 다음 점검과 비교해 프로브 재장착을 알아챈다.
