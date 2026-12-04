---
name: precheck
description: Read-only pre-flight check for the robotic ultrasound setup - robot state, F/T sensor, ultrasound capture, cameras and workspace. Run before any robot motion or at the start of a session.
disable-model-invocation: true
allowed-tools: Bash Read
---

# 로봇 초음파 사전 점검 (읽기 전용)

이 점검에서는 **로봇을 움직이지 않는다.** 문제가 있으면 고치지 말고 표로 보고한 뒤 멈춘다.

1. 설정 파일을 찾는다: `$US_ROBOT_CONFIG` → `./us_robot_config.yaml`. 없으면 `${CLAUDE_PLUGIN_ROOT}/skills/us-robot-scan/scripts/config.example.yaml`을 복사해 값을 채우도록 안내하고 멈춘다.
2. 네트워크와 버스: `ping -c 2 <robot_ip>`, `ip -details link show <can_channel>`
3. 장치: `v4l2-ctl --list-devices`, `lsusb | grep -iE "realsense|USB3 Video|IXXAT"`
4. Python으로 읽기만 한다 (scripts 폴더를 `sys.path`에 넣고 `us_config.load()` 사용):
   - `rtde_receive`: TCP, 관절, `getRobotMode()`(7이어야 함), `getSafetyMode()`(1), `getRuntimeState()`, `isProtectiveStopped()`
   - FT 센서: 0점 후 값, 그리고 0점 전 원래 값을 **기록**한다 (지난번 기록과 크게 다르면 프로브 재장착 가능성. 기준값은 setup-and-connections.md)
   - 초음파 캡쳐 한 장 (전체 화면을 저장해 장비 화면 상태 확인)
   - RealSense 두 대 컬러 한 장씩. overview 영상으로 **작업 공간에 사람이 있는지** 본다.
   - 설정에 `monitor_cam`이 있으면 그 장치가 있는지(`ls -l <device>`)도 본다.
5. 결과를 표로 보고한다. 지난번과 달라진 점도 함께 적는다: 시작 자세, 팬텀 자세·위치, 센서 0점, 장치 번호.

판정 기준과 사고 대응은 `${CLAUDE_PLUGIN_ROOT}/skills/us-robot-scan/reference/safety.md`를 따른다.
