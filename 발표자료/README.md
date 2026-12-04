# 발표자료

모드 2(프런티어 탐색)를 새로 켜서 한 번 실행한 영상이다. 출발점에서 초록 도착 타일까지 간다.
두 영상은 같은 실행이고 시간도 맞춰져 있다. 61.6초 동안 4.61 m를 주행했고, Nav2 목표를 18번 보냈다.

| 파일 | 내용 |
|---|---|
| `mode2_mujoco.mp4` | MuJoCo 장면 (1280×720, 30 fps, 64.6초). 파란 선 = 지나온 길, 노란 원 = 현재 Nav2 목표, 위쪽 글자 = 경과 시간·주행 거리·목표 수·상태 |
| `mode2_frontier_ui.mp4` | 프런티어 탐색 창 (1280×780, 30 fps, 64.7초). SLAM 맵, 프런티어(보라), 목표(노랑), Nav2 경로, 카메라, 센서 값 |

영상 시간은 **시뮬레이션 시간**이다. 이 PC에서 시뮬레이터는 실시간보다 느리게 돌지만, 영상은 로봇의 실제 속도로 재생된다.
녹화는 탐색이 시작될 때 시작해서 도착 3초 뒤에 끝난다.

## 녹화 방법

GNOME(Wayland)은 다른 프로그램이 창을 녹화하지 못하게 막는다. 그래서 각 프로그램이 스스로 영상을 만든다.
- UI 창: `gui`의 `record` 파라미터를 주면 창이 자기 화면을 캡처해 mp4로 저장한다.
- MuJoCo: `record_mujoco`가 시뮬레이터와 같은 장면(`~/.cache/pinky_mujoco/scene.xml`)을 불러온다. `/ground_truth`의 로봇 위치와 `/joint_states`의 바퀴 각도를 받아 고정 카메라로 따로 렌더링한다.
  화면 녹화가 아니라 같은 장면을 다시 그린 것이다.

```bash
source install/setup.bash
ros2 launch maze_solver maze_auto.launch.py mode:=frontier gui:=false viewer:=false &
ros2 run maze_solver gui --ros-args -p mode:=frontier -p use_sim_time:=true \
    -p record:=$PWD/발표자료/mode2_frontier_ui.mp4 &
ros2 run maze_solver record_mujoco --ros-args -p use_sim_time:=true \
    -p output:=$PWD/발표자료/mode2_mujoco.mp4      # 저장하면 스스로 끝난다
```
`record_mujoco`의 다른 파라미터는 `fps`(30), `width`·`height`(1280×720), `title`, `state_topic`이다.
