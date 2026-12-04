# roboticUS

Claude Code 플러그인 마켓플레이스: **로봇 초음파 스캔 노하우와 도구**.

UR 로봇 + 플랜지와 프로브 사이 F/T 센서 + 초음파 프로브 + RealSense 카메라(프로브 장착 + 전체 보기)로 팬텀을 스캔한 실험에서 얻은 노하우를 Claude Code 스킬로 정리했다. 실험할 때마다 회고(`retro`)로 노하우를 계속 업데이트한다.

## 플러그인

| 플러그인 | 내용 |
|---|---|
| [`us-robot-scan`](plugins/us-robot-scan) | 안전 사전 점검, 프로브/카메라 캘리브레이션, 힘 제어 접촉·스캔, 피부 법선 정렬, 해부학 목표(명치, 신장 단축/장축, 간 병변), 병변 표시, 실험 모니터링 카메라, 실험 회고 루프 |

### 구성

```
plugins/us-robot-scan/
├── .claude-plugin/plugin.json
└── skills/
    ├── us-robot-scan/      # 메인 스킬 (Claude가 관련 작업에서 자동으로 불러 씀)
    │   ├── SKILL.md
    │   ├── reference/      # safety, setup, calibration, force-control, perception, anatomy-targets, lessons
    │   └── scripts/        # 참고 구현 (Python) + config.example.yaml
    ├── precheck/           # /us-robot-scan:precheck  읽기 전용 사전 점검
    └── retro/              # /us-robot-scan:retro     실험 후 노하우를 플러그인에 반영
```

## 설치

Claude Code 안에서:

```
/plugin marketplace add JSeo-KIMM/roboticUS
/plugin install us-robot-scan@roboticUS
```

업데이트 받기:

```
/plugin marketplace update roboticUS
/plugin update us-robot-scan@roboticUS
```

(또는 셸에서 `claude plugin marketplace add JSeo-KIMM/roboticUS`, `claude plugin install us-robot-scan@roboticUS`)

## 사용

1. 실험 폴더에 설정 파일을 만든다:
   `plugins/us-robot-scan/skills/us-robot-scan/scripts/config.example.yaml` → `<실험 폴더>/us_robot_config.yaml`로 복사하고, 로봇 IP, 센서 라이브러리 경로, 캡쳐 장치, 카메라 시리얼, 프로브 캘리브레이션 값을 채운다.
2. 그 폴더에서 Claude Code를 실행하고 `/us-robot-scan:precheck`로 점검한다.
3. 하고 싶은 스캔을 자연어로 요청한다 (예: "엎드린 팬텀에서 왼쪽 신장 단축과 장축 영상을 얻어줘"). Claude가 `us-robot-scan` 스킬의 안전 규칙과 노하우를 따라 진행한다.
4. 끝나면 `/us-robot-scan:retro`로 새로 배운 것을 이 저장소에 반영하고 버전을 올린다.

필요 패키지(참고 스크립트): `ur_rtde`, `python-can`, `opencv-python`, `pygame`, `pyrealsense2`, `numpy`, `scipy`, `pyyaml`. F/T 센서 드라이버는 이 저장소에 포함하지 않는다 (설정의 `ft_sensor.lib_path`로 연결).

## 주의

- 실제 로봇을 움직이는 도구다. 스킬의 안전 규칙(`reference/safety.md`)을 따르고, 사람이 항상 비상 정지를 할 수 있는 상태에서 사용한다.
- 실험 영상, 개인 정보, 장비 시리얼은 커밋하지 않는다 (`.gitignore` 참고).
