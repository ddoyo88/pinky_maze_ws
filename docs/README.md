# 문서 색인

이 저장소의 문서를 로보틱스 실전 프로젝트 문서화 가이드의 분류(Notion 4단계 + V&V + 포트폴리오)에 맞춰 묶은 목록입니다. 문서 내용과 위치는 그대로이고, 찾기 쉽게 분류만 했습니다.

| 분류 (가이드) | 무엇을 담나 | 이 프로젝트의 문서 |
|---|---|---|
| **1. 기획 (PRD)** | 해결할 문제, 목표, 범위, 타겟 환경 | [README 1장 요약](../README.md#1-한-줄-요약--시연), [mode2_frontier.md 1장](mode2_frontier.md#1-한-줄-요약) (모드 1 / 모드 2 비교) |
| **2. 설계 (Architecture)** | 노드 구성, 토픽/서비스 명세, 좌표계 | [README 2장](../README.md#2-system-architecture) (동작 방식·ROS 인터페이스·미로 파일), [mode2_frontier.md 2~8장](mode2_frontier.md#2-구성) (구성·상태·프런티어 계산·카메라 투영) |
| **3. 의사결정 기록 (Decision Log / ADR)** | 안건 → 결정 → 근거 | [mode2_frontier.md](mode2_frontier.md) ("그렇게 만든 이유"), [README 2장 미로 파일](../README.md#미로-파일) (slam_toolbox 루프 클로저를 끈 이유 등 파라미터 근거) |
| **4. 기술 검증 (PoC / 실험 일지)** | 가설 → 실험 → 수치 → 결론 | [mode2_frontier.md 9장 실제 주행 기록](mode2_frontier.md#9-실제-주행-기록-maze4-2-m--2-m) |
| **5. 검증 (V&V)** | 시험 조건, 통과 기준, 측정 결과, 증빙 | [mode2_frontier.md 9장](mode2_frontier.md#9-실제-주행-기록-maze4-2-m--2-m), [mode2_frontier.md 13장 확인용 명령](mode2_frontier.md#13-확인용-명령), 증빙 영상 [../발표자료/](../발표자료/README.md) |
| **6. 트러블슈팅** | 현상 → 원인 → 해결 → 결과 | [mode2_frontier.md 10장](mode2_frontier.md#10-만들면서-겪은-문제와-해결), [6장 실패 처리](mode2_frontier.md#6-실패-처리와-제외-목록), [12장 한계](mode2_frontier.md#12-한계) |
| **7. 실행·재현 (GitHub)** | 설치, 빌드, 실행 명령 | [README 3~5장](../README.md#3-environment--dependencies), [mode2_frontier.md 11장 파라미터](mode2_frontier.md#11-파라미터) |

## 자료 폴더
- [assets/](assets/): README 시연 GIF (`demo_mode2_frontier.gif`: `발표자료/mode2_mujoco.mp4`를 6배속으로 줄인 것)
