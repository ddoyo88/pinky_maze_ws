# pinky_maze_ws — 핑키프로 미로찾기 시뮬레이션

> 이 README는 로보틱스 실전 프로젝트 문서화 가이드의 6대 목차(요약·시연 → 아키텍처 → 환경 → 설치 → 실행 → 문제 해결) 순서로 정리되어 있습니다. 설계·검증 기록은 [docs/README.md](docs/README.md)에서 분류별로 찾을 수 있습니다.

## 1. 한 줄 요약 & 시연

![모드 2 프런티어 탐색: 출발(빨강) → 도착(초록) (6배속, 약 11초)](docs/assets/demo_mode2_frontier.gif)

Pinky Pro 로봇이 **모르는 미로**를 라이다로 탐색하며 출발점(빨강)에서 도착점(초록)까지 스스로 찾아가는 MuJoCo 시뮬레이션.

---

## 2. System Architecture

| | 모드 1 `flood` | 모드 2 `frontier` |
|---|---|---|
| 미리 아는 것 | 칸 크기·미로 크기·도착 칸 위치 | 없음 |
| 길 찾기 | 칸 중앙에서 라이다로 벽 4개 확인 → 플러드필 | SLAM 맵의 프런티어(아는 빈 곳과 모르는 곳의 경계)로 Nav2 이동 |
| 도착 판단 | 도착 칸에 들어가면 | 카메라로 초록 바닥을 찾아 그 위에 서면 |
| 미로 모양 | 격자형만 | 아무 모양 |

### 동작 방식 (플러드필, `src/maze_solver/maze_solver/solver.py`)
로봇은 벽 배치를 모른다. 아는 것은 칸 크기·미로 크기·도착 칸 위치뿐이다.
1. 모든 칸에 "도착까지 남은 칸 수"를 적는다. 모르는 벽은 **없다고 가정**한다.
2. 칸 중앙에 멈춰 라이다로 동·서·남·북을 본다. 0.4 m 안에 벽이 있으면 벽, 아니면 열림으로 기록한다.
3. 새 벽을 반영해 숫자를 다시 계산하고, 열린 방향 중 숫자가 가장 작은 칸으로 한 칸 이동한다
   (같으면 직진 → 90° 회전 → 덜 가본 칸 순).
4. 도착할 때까지 반복한다. 막다른 길은 벽을 발견하는 순간 숫자가 커지므로 자연스럽게 되돌아 나온다.

위치는 시뮬레이터 정답이 아니라 SLAM(TF `map → base_footprint`)을 쓴다. 출발 칸 중심 = 맵 원점, 로봇은 +x를 보고 시작한다.

### 모드 2: 프런티어 탐색 (`src/maze_solver/maze_solver/explorer.py`)
1. SLAM 맵에서 **아는 빈 칸 중 모르는 칸과 맞닿은 칸**(프런티어)을 찾는다. 맵 가장자리는 모르는 칸으로 간주하고,
   벽 바로 옆(라이다 틈)과 로봇 주변 0.12 m(라이다 사각지대)는 제외한다. 2칸 안으로 가까운 칸끼리 묶고 10 cm 미만은 버린다.
2. 묶음마다 로봇이 들어갈 수 있는 가장 넓은 칸을 목표로 잡고, 아는 빈 공간 위 경로 길이(BFS)가 가장 짧은 것을 Nav2로 보낸다.
3. 목표 근처가 다 보여서 프런티어가 사라지면 바로 다음 목표로 바꾼다. 2번 실패한 곳이나 가 봐도 그대로인 곳은 제외(✕).
4. 카메라 영상에서 초록(HSV)을 찾아 바닥면에 투영해 위치를 추정하고, 보이면 그 위치로 가서 멈춘다.
5. 프런티어가 3초 연속 없으면 제자리에서 한 바퀴 돌며 다시 보고, 그래도 없으면 "다 탐색했지만 못 찾음"으로 끝난다.

자세한 동작·계산식·주행 기록·겪은 문제는 [docs/mode2_frontier.md](docs/mode2_frontier.md)에 정리했다.

"처음부터 다시"는 출발 자세로 돌아가 `/slam_toolbox/reset`으로 맵을 지우고 다시 탐색한다.
서비스: `/maze_explorer/{start,pause,restart}` · 상태: `/maze_explorer/state`(JSON)

### UI 창 (`src/maze_solver/maze_solver/gui.py`)
모드 2에서는 SLAM 맵 위에 프런티어(보라, 번호 = 가까운 순서), 현재 목표(노랑 원), Nav2 경로(초록 점선),
카메라 추정 도착 위치(초록 사각형)를 그리고, 카메라 영상의 초록 영역에 노란 테두리를 친다. 모드 1은 아래와 같다.

- 미로: 출발 칸(빨강)·도착 칸(초록), 확인된 벽, 칸별 남은 거리, 지나온 궤적, 확인된 최단 경로, SLAM 맵, 라이다 점
- 오른쪽: 전방 카메라, 상태·현재 칸·이동 수·경과 시간·위치·속도·라이다 거리
- 버튼: **⟲ 처음부터 다시 시작**(출발점 복귀 → 기억 초기화 → 재탐색), 시작, 일시정지, 벽 정보 초기화,
  최단 경로 다시 달리기

ROS 인터페이스: `/maze_solver/state`(JSON) · 서비스 `/maze_solver/{start,pause,reset,replay,restart}` (std_srvs/Trigger)


### 미로 파일
| 파일 | 내용 |
|---|---|
| `worlds/maze4.yaml` | 미로 원본 (pinky_mujoco 박스 목록 형식, 2m × 2m, 0.5m 칸 4×4) |
| `worlds/maze4.world` | 위를 변환한 SDF. 출발(빨강)·도착(초록) 바닥 타일 포함 (충돌·라이다 없음) |
| `worlds/yaml_to_sdf.py` | 변환 스크립트: `python3 worlds/yaml_to_sdf.py worlds/maze4.yaml worlds/maze4.world` |
| `maps/maze4.yaml/.pgm` | SLAM으로 만든 맵 (Nav2용) |
| `params/maze_mapper_params.yaml` | 미로용 slam_toolbox: 해상도 2cm, 루프 클로저 끔 (통로가 비슷해 오정합), 맵 갱신 1초 |
| `params/maze_nav2_params.yaml` | 미로용 Nav2: Smac2D 플래너, lookahead 0.2m, 도착 허용 8cm, AMCL sigma_hit 0.05, BT 서버 대기 200ms |


---

## 3. Environment & Dependencies

- 환경: Ubuntu 24.04 · ROS 2 Jazzy · MuJoCo 3.6 · PyQt5
- `src/pinky_pro/`: 공식 [pinklab-art/pinky_pro](https://github.com/pinklab-art/pinky_pro) @ b1600c3 (git 서브모듈). 직접 수정하지 않는다.

---

## 4. Installation & Build

```bash
git clone --recurse-submodules <이 저장소 URL> pinky_maze_ws
cd pinky_maze_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to pinky_mujoco pinky_navigation maze_solver maze_dashboard
source install/setup.bash
```

---

## 5. How to Run (Simulation)

### 5-1. 자동 미로 풀이 (한 번에 실행)
```bash
ros2 launch maze_solver maze_auto.launch.py                  # 모드 1: 칸 단위 플러드필
ros2 launch maze_solver maze_auto.launch.py mode:=frontier   # 모드 2: 프런티어 탐색 + Nav2 + 카메라
```
MuJoCo 3D 뷰어 + slam_toolbox + 풀이 노드 + Qt UI 창이 함께 뜨고, 몇 초 후 자동 출발한다.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `autostart` | `true` | `false`면 UI의 "▶ 시작"으로 출발 |
| `world` | `worlds/maze4.world` | 미로 월드 |
| `rows` `cols` `cell` | 4 4 0.5 | 미로 칸 수와 칸 크기(m) |
| `goal_row` `goal_col` | 3 3 | 도착 칸 |
| `mode` | `flood` | `flood` = 모드 1, `frontier` = 모드 2 |
| `viewer` `gui` | `true` | MuJoCo 창 / Qt 창 |

### 5-2. 그 밖의 실행 방법
```bash
# 시뮬레이터만
ros2 launch pinky_mujoco launch_sim.launch.py world:=$PWD/worlds/maze4.world
# 맵 만들기 (SLAM)
ros2 launch pinky_navigation gz_map_building.launch.xml slam_params_file:=$PWD/params/maze_mapper_params.yaml
# 저장된 맵으로 Nav2 자율주행 (SLAM과 동시에 띄우지 말 것)
ros2 launch pinky_navigation gz_bringup_launch.xml map:=$PWD/maps/maze4.yaml params_file:=$PWD/params/maze_nav2_params.yaml
# 웹 대시보드 → http://localhost:8080
ros2 launch maze_dashboard dashboard.launch.py
```

#### 웹 대시보드 (`src/maze_dashboard`)
카메라, 맵 위 라이다·경로·로봇, 센서 값, 수동 조작(버튼/WASD), Nav2 목표 지정·취소, AMCL 초기 위치, 맵 저장.
맵 클릭 = 위치, 드래그 = 방향, 휠 = 확대, 우클릭 드래그 = 이동. "실제 위치로 맞춤"은 시뮬 전용.
의존성은 ROS 기본 패키지 + OpenCV뿐 (Flask 불필요).

주의: Nav2를 띄울 때 AMCL 초기 위치(기본 0,0,0)가 실제 로봇 자세와 다르면 코스트맵이 오염된다.
로봇을 출발 자세에 두거나, 띄운 직후 대시보드에서 초기 위치를 맞출 것.


### 5-3. 시뮬레이터 정리
```bash
src/pinky_pro/pinky_mujoco/tools/stop_sim.sh
```

---

## 6. Troubleshooting & Key Issues

만들면서 겪은 문제와 해결은 [docs/mode2_frontier.md 10장](docs/mode2_frontier.md#10-만들면서-겪은-문제와-해결), 실패 처리는 [6장](docs/mode2_frontier.md#6-실패-처리와-제외-목록), 알려진 한계는 [12장](docs/mode2_frontier.md#12-한계)에 있습니다. Nav2 초기 위치 주의 사항은 5-2의 웹 대시보드 항목에 있습니다.

---

## 7. 더 자세한 문서 · 발표자료

- [docs/README.md](docs/README.md): 문서 색인 (기획 · 설계 · 기술 검증 · V&V · 트러블슈팅 분류)
- [docs/mode2_frontier.md](docs/mode2_frontier.md): 모드 2 동작·계산식·주행 기록·겪은 문제

### 발표자료 (`발표자료/`)
| 파일 | 내용 |
|---|---|
| `mode2_mujoco.mp4` | 모드 2 한 번 실행, 출발 → 초록 타일 도착 (MuJoCo 장면, 파란 선 = 지나온 길, 노란 원 = 현재 목표) |
| `mode2_frontier_ui.mp4` | 같은 실행의 프런티어 탐색 창 |

다시 녹화하는 방법은 [발표자료/README.md](발표자료/README.md)에 있다.
