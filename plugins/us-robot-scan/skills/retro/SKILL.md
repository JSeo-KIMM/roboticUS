---
name: retro
description: After a robotic ultrasound experiment, extract new know-how from the session (worklog, conversation, results) and propose updates to the us-robot-scan plugin source (lessons, references, scripts), then bump the version. Use when the user asks to record lessons or update the plugin.
disable-model-invocation: true
argument-hint: "[실험 기록 파일 또는 메모]"
---

# 실험 회고 → 플러그인 업데이트

목표: 이번 실험에서 새로 배운 것을 `us-robot-scan` 스킬에 반영해, 다음 실험이 더 빠르고 안전해지게 한다.

## 1. 원본 저장소 찾기

설치된 플러그인(`${CLAUDE_PLUGIN_ROOT}`)은 캐시 사본이라 업데이트 때 덮어써진다. **고치는 대상은 git 원본 저장소다.**
- 사용자에게 원본 경로를 묻거나 확인한다 (예: `~/Work/roboticUS`). `git -C <경로> remote -v`로 맞는 저장소인지 확인한다.
- 작업 트리가 깨끗한지(`git status`) 확인한다.

## 2. 자료 모으기

- 인자로 받은 파일·메모: $ARGUMENTS
- 이번 세션의 대화, 작업 기록(WORKLOG 류), 실행 로그, 결과 그림과 CSV
- 현재 스킬 문서: `skills/us-robot-scan/SKILL.md`, `reference/*.md`

## 3. 노하우 추출

다음 범주로 정리한다. **실제로 일어난 일만** 쓰고, 추측은 "추정"이라고 표시한다.
- 안전: 사고, 거의 사고, 새 한계값, 복구 절차 → `reference/safety.md`
- 장비·연결: 장치 번호, 환경 문제, 설정 항목 → `reference/setup-and-connections.md`, `scripts/config.example.yaml`
- 캘리브레이션 → `reference/calibration.md`
- 힘 제어 값·판정 → `reference/force-control.md`
- 인식(표면, 법선, 랜드마크, 영상 판정) → `reference/perception.md`
- 해부학 목표(위치, 탐색 순서, 영상 모습, 실패 사례, 명령) → `reference/anatomy-targets.md`
- 날짜별 요약 → `reference/lessons.md` 맨 위 (형식: 무엇이 · 원인 · 반영한 규칙/코드)
- 스크립트 개선 → `scripts/` (장비별 값은 하드코딩하지 말고 config로 뺀다. 개인 경로, 시리얼, 이메일, 실험 영상은 넣지 않는다)

이미 있는 내용과 겹치면 새로 쓰지 말고 고친다. 틀린 것으로 밝혀진 규칙은 지운다. 그 사실도 lessons에 적는다.

## 4. 변경안 제시 → 승인 → 반영

1. 파일별로 바꿀 내용을 요약해 사용자에게 보여준다 (새 규칙, 바뀐 값, 지운 내용).
2. 승인받으면 원본 저장소의 파일을 고친다.
3. `plugins/us-robot-scan/.claude-plugin/plugin.json`의 `version`을 올린다 (규칙·문서 변경 = patch, 새 목표·스크립트 = minor).
4. `claude plugin validate <저장소 루트>`와 `claude plugin validate <저장소>/plugins/us-robot-scan`으로 검사한다.
5. `git diff --stat`을 보여주고, 사용자 승인 후 커밋한다. push는 사용자가 하거나 명시적으로 요청할 때만 한다.
6. 다른 컴퓨터에서 받는 방법을 알려준다: `/plugin marketplace update roboticUS` → `/plugin update us-robot-scan@roboticUS` (또는 `/reload-plugins`).

## 공개 저장소 주의

커밋 전에 개인 정보(이메일, 홈 경로), 장비 시리얼, 내부 IP 이외의 비밀 정보, 환자·실험 영상이 들어가지 않았는지 `git diff`로 확인한다.
