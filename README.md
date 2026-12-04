# pinky_maze_ws — 핑키프로 미로찾기 시뮬레이션

Pinky Pro 로봇이 **모르는 미로**를 라이다로 탐색하며 출발점(빨강)에서 도착점(초록)까지 스스로 찾아가는 MuJoCo 시뮬레이션.

- 환경: Ubuntu 24.04 · ROS 2 Jazzy · MuJoCo 3.6 · PyQt5
- `src/pinky_pro/`: 공식 [pinklab-art/pinky_pro](https://github.com/pinklab-art/pinky_pro) @ b1600c3 (git 서브모듈). 직접 수정하지 않는다.

## 설치 · 빌드
```bash
git clone --recurse-submodules <이 저장소 URL> pinky_maze_ws
cd pinky_maze_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to pinky_mujoco pinky_navigation maze_solver maze_dashboard
source install/setup.bash
```

## 자동 미로 풀이 (한 번에 실행)
```bash
ros2 launch maze_solver maze_auto.launch.py
```
MuJoCo 3D 뷰어 + slam_toolbox + 미로 풀이 노드 + Qt UI 창이 함께 뜨고, 3초 후 자동 출발한다.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `autostart` | `true` | `false`면 UI의 "▶ 시작"으로 출발 |
| `world` | `worlds/maze4.world` | 미로 월드 |
| `rows` `cols` `cell` | 4 4 0.5 | 미로 칸 수와 칸 크기(m) |
| `goal_row` `goal_col` | 3 3 | 도착 칸 |
| `viewer` `gui` | `true` | MuJoCo 창 / Qt 창 |

### 동작 방식 (플러드필, `src/maze_solver/maze_solver/solver.py`)
로봇은 벽 배치를 모른다. 아는 것은 칸 크기·미로 크기·도착 칸 위치뿐이다.
1. 모든 칸에 "도착까지 남은 칸 수"를 적는다. 모르는 벽은 **없다고 가정**한다.
2. 칸 중앙에 멈춰 라이다로 동·서·남·북을 본다. 0.4 m 안에 벽이 있으면 벽, 아니면 열림으로 기록한다.
3. 새 벽을 반영해 숫자를 다시 계산하고, 열린 방향 중 숫자가 가장 작은 칸으로 한 칸 이동한다
   (같으면 직진 → 90° 회전 → 덜 가본 칸 순).
4. 도착할 때까지 반복한다. 막다른 길은 벽을 발견하는 순간 숫자가 커지므로 자연스럽게 되돌아 나온다.

위치는 시뮬레이터 정답이 아니라 SLAM(TF `map → base_footprint`)을 쓴다. 출발 칸 중심 = 맵 원점, 로봇은 +x를 보고 시작한다.

### UI 창 (`src/maze_solver/maze_solver/gui.py`)
- 미로: 출발 칸(빨강)·도착 칸(초록), 확인된 벽, 칸별 남은 거리, 지나온 궤적, 확인된 최단 경로, SLAM 맵, 라이다 점
- 오른쪽: 전방 카메라, 상태·현재 칸·이동 수·경과 시간·위치·속도·라이다 거리
- 버튼: **⟲ 처음부터 다시 시작**(출발점 복귀 → 기억 초기화 → 재탐색), 시작, 일시정지, 벽 정보 초기화,
  최단 경로 다시 달리기

ROS 인터페이스: `/maze_solver/state`(JSON) · 서비스 `/maze_solver/{start,pause,reset,replay,restart}` (std_srvs/Trigger)

## 미로 파일
| 파일 | 내용 |
|---|---|
| `worlds/maze4.yaml` | 미로 원본 (pinky_mujoco 박스 목록 형식, 2m × 2m, 0.5m 칸 4×4) |
| `worlds/maze4.world` | 위를 변환한 SDF. 출발(빨강)·도착(초록) 바닥 타일 포함 (충돌·라이다 없음) |
| `worlds/yaml_to_sdf.py` | 변환 스크립트: `python3 worlds/yaml_to_sdf.py worlds/maze4.yaml worlds/maze4.world` |
| `maps/maze4.yaml/.pgm` | SLAM으로 만든 맵 (Nav2용) |
| `params/maze_mapper_params.yaml` | 미로용 slam_toolbox: 해상도 2cm, 루프 클로저 끔 (통로가 비슷해 오정합) |
| `params/maze_nav2_params.yaml` | 미로용 Nav2: Smac2D 플래너, lookahead 0.2m, 도착 허용 8cm, AMCL sigma_hit 0.05 |

## 그 밖의 실행 방법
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

### 웹 대시보드 (`src/maze_dashboard`)
카메라, 맵 위 라이다·경로·로봇, 센서 값, 수동 조작(버튼/WASD), Nav2 목표 지정·취소, AMCL 초기 위치, 맵 저장.
맵 클릭 = 위치, 드래그 = 방향, 휠 = 확대, 우클릭 드래그 = 이동. "실제 위치로 맞춤"은 시뮬 전용.
의존성은 ROS 기본 패키지 + OpenCV뿐 (Flask 불필요).

주의: Nav2를 띄울 때 AMCL 초기 위치(기본 0,0,0)가 실제 로봇 자세와 다르면 코스트맵이 오염된다.
로봇을 출발 자세에 두거나, 띄운 직후 대시보드에서 초기 위치를 맞출 것.

## 시뮬레이터 정리
```bash
src/pinky_pro/pinky_mujoco/tools/stop_sim.sh
```
