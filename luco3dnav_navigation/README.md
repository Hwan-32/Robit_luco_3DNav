# luco3dnav_navigation

저장된 지도 위에서 Nav2로 목표 지점까지 자율 주행. 위치 추정은 `luco3dnav_bringup/localization.launch.py`(3D)를 그대로 쓴다.

| 파일 | 내용 |
|---|---|
| `launch/navigation.launch.py` | 위치 추정 + map_server(경로 계획용 2D 지도) + Nav2 + RViz |
| `launch/mission.launch.py` | 미션: 켜면 위치추정 끝나길 기다렸다가 `params/mission_goals.yaml` 목표로 차례로 이동 (`scripts/mission.py`) |
| `params/victim_search.yaml` | 미션 VICTIM 단계 (목표 뒤 원점 -> 팔로 둘러보며 victim box 찾기 -> 정면 접근) + `scripts/victim_detector.py` 설정 |
| `params/nav2.yaml` | Nav2 공통 설정: costmap STVL(장애물 = `/fastlio2/body_cloud_nav`, 시간 지나면 사라짐), collision_monitor, 도착 접근용 Graceful 컨트롤러 |
| `params/controllers/<이름>.yaml` | 주행 컨트롤러 (`controller:=`): `mppi`(기본, RotationShim + MPPI 10 Hz), `rpp`(Regulated Pure Pursuit 20 Hz) |
| `params/planners/<이름>.yaml` | 전역 경로 플래너 (`planner:=`): `lattice`(기본, Smac State Lattice 차동 구동), `smac2d`(Smac 2D) |
| `behavior_trees/` | Nav2 기본 BT 복사본. FollowPath 에 `goal_checker_id` / `progress_checker_id` 만 명시 (판정이 2개씩이라 이름 없이 부르면 실패) |
| `rviz/navigation.rviz` | Nav2 기본 화면 + 라이다 점군 |

설치 (Nav2 없으면): `sudo apt install ros-jazzy-navigation2`

## 실행

```bash
# 로봇 PC (luco 터미널마다 sb_luco + luco_net.sh). 조이스틱 노드가 cmd_vel 을 0 으로 계속 덮으므로 with_joy:=false
ros2 launch luco_bringup luco.launch.py with_joy:=false   # = bringup_luco, 바퀴 감시(drive_guard)도 같이 뜸
ros2 launch luco3dnav_navigation navigation.launch.py wheel_odom:=true use_description:=false use_static_tf:=false use_rviz:=false
# 개발 PC: RViz 만 -> "2D Goal Pose" 로 목표
ros2 launch luco3dnav_navigation navigation.launch.py rviz_only:=true
```

- 시작 위치는 `global_localize`가 스스로 찾는다. 틀리면 RViz "2D Pose Estimate".
- 경로 계획용 지도: `map_yaml:=<yaml>` (기본 `maps/nav/grid_points2.yaml`, 없으면 `grid.yaml`).
- bag 시험: `use_sensors:=false` + `ros2 bag play <bag> --clock --topics /imu/data /velodyne_points` (로봇은 안 움직이지만 경로·costmap·속도 명령 확인).

### 컨트롤러 / 플래너 고르기

```bash
ros2 launch luco3dnav_navigation navigation.launch.py controller:=rpp planner:=smac2d   # 기본 controller:=mppi planner:=lattice (2026-12-18)
```

- 공통 `nav2.yaml` 위에 `params/controllers/<controller>.yaml`, `params/planners/<planner>.yaml` 을 덮어쓴다.
  컨트롤러마다 `controller_frequency` 도 따로 (rpp 20 Hz, mppi 10 Hz). 새 컨트롤러는 파일 하나 추가하면 된다 (이름은 `FollowPath` 그대로).
- 미션(`nav_on_demand`)에서는 GUI 가 고른다: `/mission/controller`, `/mission/planner` (std_msgs/String) -> 다음 출발 때 Nav2 를 그 값으로 띄움.
  현재 값 `/mission/nav_config`. 주행 중에는 못 바꿈 (다음 출발부터). Nav2 를 따로 띄워 둔 경우는 적용 안 됨 (경고).

```bash
ros2 topic pub --once /mission/controller std_msgs/msg/String "{data: rpp}"
ros2 topic echo /mission/nav_config      # controller=rpp planner=lattice
```

- mppi 는 2026-11-30 까지 쓰던 설정(로봇 PC 에서 10 Hz 못 맞춤, 작은 명령으로 바퀴가 안 돌 수 있음). 후진만 막음(`vx_min: 0`).
- lattice 는 방향까지 탐색해 목표 방향으로 들어가는 경로. 2D 보다 무겁고 좁은 곳에서 경로 실패가 더 날 수 있음.

### 도착 접근 (Graceful)

미션 목표 / GOTO / GOSTART 모두: Nav2 남은 경로가 `approach_dist`(0.8 m) 안이 되면 미션 노드가 Nav2 를 멈추고
`/follow_path` 를 `controller_id: Graceful` 로 직접 부른다 (현재 위치 -> 목표 직선 경로). 위치와 방향을 한 곡선으로 같이 맞춤
(`approach_goal_checker`: 8 cm, 5도). Graceful 이 실패하면 경고 뒤 예전처럼 Nav2 로 끝까지 (허용 25 cm, 17도).
GOSTART 는 그 뒤 정밀 정렬(`fine_align`, 5 cm / 2도)로 마지막 보정. 끄기: 미션 노드 파라미터 `approach:=false`.

## 미션

로봇에서 `bringup_luco` 를 켜면 미션 노드가 대기 상태로 같이 뜬다 (`with_mission:=false` 로 끔). **GUI(luco_monitor)의 START 로 출발**, STOP 으로 취소, 끝난 뒤 다시 START 하면 다시 출발.

```bash
ros2 service call /mission/start std_srvs/srv/Trigger               # 처음부터 (task planner). 로봇이 바로 움직임
ros2 service call /mission/step/precheck std_srvs/srv/Trigger       # S1만: 위치추정 + Nav2 준비 확인 (안 움직임)
ros2 service call /mission/step/nav_to_zone std_srvs/srv/Trigger    # S2만: 목표로 주행. 로봇이 바로 움직임
# 미션만 따로 (bringup 을 with_mission:=false 로 켰을 때). Nav2 가 없으면 위치추정+Nav2 도 같이 띄움 (with_nav:=auto)
ros2 launch luco3dnav_navigation mission.launch.py                       # 켜자마자 출발. 목표: params/mission_goals.yaml
ros2 launch luco3dnav_navigation mission.launch.py goals_file:=<yaml> wait_start:=true   # /mission/start 호출 때 출발
ros2 topic echo /mission/status      # localizing -> waiting_nav -> navigating i/n <이름> -> succeeded | failed: <이유>
ros2 service call /mission/cancel std_srvs/srv/Trigger
```

**GOTO (GUI 지도에서 찍은 곳으로, 미션 목록과 별개)**: GUI 의 `GOTO` 버튼. 직접 할 때는:

```bash
ros2 service call /mission/goto/start std_srvs/srv/Trigger   # Nav2 켬 (위치추정은 늘 켜져 있음) -> /mission/status: goto ready
ros2 topic pub --once /mission/goto geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0}, orientation: {w: 1.0}}}"   # 로봇이 바로 움직임
```

- 목표 yaw 는 도착했을 때 **정면(카메라 쪽)** 방향 (Nav2 에는 +180도로 보냄). 이동 중 새 목표가 오면 그쪽으로 바꿈
- 도착하면 Nav2 를 끄고 `goto succeeded`. 상태는 `goto localizing -> goto waiting_nav -> goto ready -> goto navigating (x, y) -> goto succeeded | goto failed: ..`
- `/mission/cancel` 로 취소. `goto ready` 에서 `stack_idle_stop` 초 동안 목표가 없으면 끔. 미션 중에 온 목표는 무시

- 로봇(`nav_on_demand:=true`)에서는 **위치추정(FAST-LIO + localizer + global_localize)은 bringup 때부터 늘 켜져 있고,
  Nav2 만** 출발할 때 켜고 끝나면 끈다 (2026-12-18). 예전처럼 위치추정까지 출발 때 켜면 매번 위치를 다시 찾느라 출발까지
  약 9 초 걸렸음 (로봇 로그). 이제는 bringup 뒤 한 번 찾으면 유지되고, 출발 때는 Nav2 만 기다린다.
  FAST-LIO 가 죽었다 다시 뜨면 localizer / global_localize 가 1~2 초 안에 알아채고 위치를 처음부터 다시 찾는다
  (다시 켠 FAST-LIO 는 `lio_world` 원점이 새로 잡혀서 예전 위치를 못 씀).
  이때 `navigation.launch.py` 를 직접 띄우려면 `localization:=none` (안 그러면 FAST-LIO / localizer 가 두 벌)
- 스택을 같이 띄워야 하는데 Nav2/위치추정/센서 노드가 일부라도 이미 떠 있으면 두 벌이 되지 않게 에러로 멈춘다 (`with_nav:=true` 여도). `with_nav:=false` 는 검사 없이 미션 노드만.
- 목표 좌표는 map 좌표(기준 지도 maps/nav). 로봇을 그 자리에 두고 `ros2 run tf2_ros tf2_echo map base_footprint` 로 읽어 yaml 에 적는다.
- 위치추정 성공 판정 = `/localizer/relocalize_check` valid. Nav2 가 TF 전에 기동해 "Aborting bringup" 으로 멈춰 있으면
  `nav_restart_after`(10 s) 뒤 lifecycle_manager 에 RESET -> STARTUP 을 다시 요청한다.
- 목표마다 `goal_retries`(2) 번 재시도, 그래도 실패하면 `failed:` 로 끝. 마지막 상태는 노드가 살아 있는 동안 계속 유지(transient local).

## VICTIM 단계 (victim box 찾아 정면 접근, 2026-12-21)

목표 주행(`/mission/start` = `PRECHECK -> NAV_TO_ZONE`, task planner 3단계 NAV_3D)과는 별개.
`/mission/step/victim` 으로만 시작한다 (task planner 4단계 VICTIM_BOX 가 시작할 때 부름, 손으로: `ros2 service call /mission/step/victim std_srvs/srv/Trigger`).
Nav2 가 꺼져 있으면 PRECHECK(위치추정 + Nav2 준비)부터 하고, 끝나면 `succeeded VICTIM`. 설정은 `params/victim_search.yaml`.

1. 둘러볼 곳 `victim.origins` (실측 1번 (0.436, 1.289) 117.5도, 2번 (-2.637, -0.268) 113.8도) 의 1번으로 Nav2 (1번에서 못 찾으면 2번으로 가서 2~4 다시). 장애물로 정확히 못 가도 `origin_near_radius`(0.8 m) 안에서 `origin_near_timeout`(8 초) 넘게 헤매거나 Nav2 가 실패하면 그 자리에서 시작
2. `/arm_hardware` 를 active 로 (unconfigured 면 configure 부터) -> `arm_up_path` 대로 팔을 들어 둘러보기 자세
3. 돌리며 찾기 (`sweep`): joint1 을 `scan_joint1_deg` 의 한 끝에서 다른 끝까지 `sweep_speed_deg`(20도/s) 로 쉬지 않고 돌리며
   lucoCV `box_detector_node` 의 YOLO 결과(`/box_detector_node/wrist/detections`, 깊이 없음)만 봄. victim box 가 `sweep_frames`(2) 장 연달아
   보이면 팔을 멈추고 손목 카메라 깊이 검출(`/victim_detector/wrist/detect`)로 정확한 위치. 같은 상자를 `min_hits` 번 보면 끝,
   깊이로 못 재면 15도 지나서 이어서 돌림. 찾으면 상자를 화면 가운데에 두고 한 번 더 찍음.
   `sweep: false` 거나 `box_detector_node` 가 없으면 예전처럼 각도마다 멈춰 찍기
4. 올린 경로를 거꾸로 내리고 `/arm_hardware` inactive (home 으로 접고 토크 끔). 취소/실패해도 팔은 접음
5. 상자 **정면** 앞 `standoff`(0.7 m) 로 Nav2 + `fine_align`. 로봇 정면(카메라 쪽)이 상자를 봄
6. 헤드 카메라로 다시 보고(`/victim_detector/head/detect`) 목표를 고쳐 `fine_align` (최대 `refine_tries` 번)
7. 상자 쪽으로 `final_advance`(0.4 m) 다가감. 넘치지 않게 남은 거리의 80 %, 최대 20 cm 씩 끊어 가고 3 cm 안이면 멈춤. 상자 면에서 로봇 중심까지 `final_min_center_dist`(0.35 m) 보다 가까이는 안 감 (0.25 m 는 상자를 밀었고 0.45 m 는 너무 멀었음). 상자 중심선에서 옆으로 `final_lateral_tol`(1.5 cm) 넘게 벗어나 있으면 중심선 쪽으로 최대 25도 틀어서 가고, 끝에 다시 정면으로 돌림

상태: `victim origin <i>/<n> -> victim arm up -> victim scanning joint1 <각>도: .. -> victim found (x, y) -> victim approaching (x, y)
-> (정렬) -> victim aligned (x, y) -> succeeded`, 못 찾으면 `failed: victim box 못 찾음 ..`.

**정면 찾기** (`scripts/victim_geometry.py`): 세그 마스크 안 깊이 점을 map 으로 옮기고 바닥 위 점만 남긴 뒤, 위에서 본 XY 에서
직선 RANSAC 으로 옆면들을 찾는다. 그중 카메라에 가장 가까운 면(= 열린 상자 안쪽 벽이 아닌 바깥 면)을 정면으로,
바깥 법선 앞 `standoff` 가 목표. 여러 프레임에서는 가장 많이 지지받는 면 방향을 씀 (모서리에서 보면 프레임마다 다른 면이 잡힘).

**처음 쓰기 전에 할 것**

- `arm_up_path` 를 실측해서 넣기 (기본 `[0.0]` = 미설정, VICTIM 이 실패함). 관절 4개씩 이어 붙인 자세들, 마지막이 둘러보기 자세.
  **관절 직선 보간만 하고 충돌 검사가 없으니** home 에서 몸체/카메라 마스트를 피하는 중간 자세를 넣을 것.
  `scan_joint1_deg` 도 팔이 마스트·라이다에 안 닿는 범위로 줄일 것. 팔을 그 자세로 두고 `ros2 topic echo /joint_states --once`.
- 카메라 깊이 켜기: `ros2 launch luco3dnav_bringup cameras.launch.py depth:=true` (컬러에 정렬된 깊이, 640x480 15 Hz)
- 검출 노드는 `mission.launch.py` 가 같이 띄움 (`victim_detector:=false` 로 끔). openvino 가 `~/venvs/vision` 에 있으면 그 python 으로.
  모델: `~/luco_ws/model/box_openvino_model` (lucoCV, `victim_box` 클래스)
- 손목 카메라 `camera_offset` 과 URDF `wrist_camera_joint` 는 실측 전 값. 위치가 몇 cm 틀리면 정면 정렬도 그만큼 틀림
- 팔 전원 `/arm_hardware` 는 원래 task planner 가 단계마다 맞추는데(NAV_3D = inactive), VICTIM 은 미션 노드가 직접 켜고 끔.
  planner 의 NAV_3D 다음 VICTIM_BOX 단계와 겹치지 않게 순서 확인

### 로봇에서 VICTIM 만 반복 시험 (bringup 켠 채로)

```bash
victim_luco            # 개발 PC (~/.bashrc alias = luco_net + victim_test.py). 원점 -> 둘러보기 -> 정면 접근·정렬 한 번
victim_luco -n 5       # 5 번 연달아 (매번 원점부터), 끝에 성공 수 / 시간 요약
victim_luco --no-load  # 설정은 안 넣고 미션 노드 값 그대로
# 로봇 PC 에서 직접 하려면 로봇 ~/.bashrc 에:
#   alias victim_luco='source ~/luco_ws/src/luco3dnav/luco3dnav_bringup/scripts/luco_net.sh && ros2 run luco3dnav_navigation victim_test.py'
```

- 실행한 PC 의 **소스 `params/victim_search.yaml`** 의 `victim.*` 값을 로봇 미션 노드에 넣고 시작한다. 미션 노드는 VICTIM 을
  시작할 때마다 설정을 다시 읽으므로 **yaml 고치고 다시 `victim_luco`** 하면 바로 반영 (빌드, bringup 재시작 필요 없음).
  `victim_detector:` 설정(카메라 토픽 등)은 검출 노드가 켜질 때만 읽음 (로봇 쪽 yaml).
- 시작 전에 확인: `/mission/step/victim`(로봇 미션 노드가 이 빌드인지), `/victim_detector`, 카메라 노드, 깊이. 안 되면 이유와 할 일을 출력하고 멈춤.
- **깊이**: bringup(lane_nav)의 lucoCV `depth_switch_node` 가 카메라 깊이를 관리한다 (깊이 쓰는 노드가 없으면 1~3 초 안에 끔).
  그래서 `victim_detector` 는 카메라를 구독하는 동안 `/victim_detector/<카메라>/status` 에 `running` 을 내고(끊으면 `idle`),
  depth_switch 의 `<카메라>.status_users` 에 이 토픽이 들어 있어야 깊이가 켜진다. 없으면 victim_test 가 그렇게 알려 주고 멈춤.
  depth_switch 가 없을 때(카메라만 따로 띄운 경우)는 시험 동안만 카메라 파라미터로 직접 켜고 끝나면 끔 (`--no-depth-toggle` 이면 안 켬).
  확인 건너뛰기 `--no-check`, 검출 노드를 여기서 띄우기 `--start-detector` (로봇 PC 에서만)
- Ctrl+C: `/mission/cancel` -> 팔을 내려 접고 `failed: 취소됨` 으로 끝남. 잠시 뒤 한 번 더 누르면 기다리지 않고 나감
- 처음 한 번은 로봇에서 `colcon build` 뒤 `bringup_luco` 를 다시 켜야 함 (새 미션 노드 + victim_detector)

### RViz 디버깅 (`rviz_luco`, Victim 묶음)

| 표시 | 토픽 | 내용 |
|---|---|---|
| Victim Detections | `/victim_detector/markers` | 마지막 검출 호출의 상자 위치(분홍 구) + 본 면의 바깥 법선(초록 화살표) |
| Victim Target | `/mission/victim_markers` | 고른 상자 면(노랑 구, 글자 = 본 횟수 / far / near n), 정면 법선, 접근 목표(파랑 화살표 = 로봇 정면이 볼 방향) |
| Victim Camera | `/victim_detector/debug/compressed` | 마지막 검출 영상: victim 마스크(초록 = 위치 계산됨, 주황 = 깊이/점 부족), 다른 클래스(회색), 점수·점 수·면 폭·법선 각 |

| Wrist Camera (live) | `/camera/camera/color/image_raw/compressed` | 손목 카메라 실시간 (켜짐) |
| Head Camera (live) | `/head/camera/color/image_raw/compressed` | 헤드 카메라 실시간 (꺼 둠: WiFi 대역폭, 체크하면 나옴) |

검출 영상은 검출을 부를 때만(둘러보는 각도마다, 앞에서 다시 볼 때) 나간다. 영상은 전부 JPEG 압축이라 WiFi 로도 가볍다.
**개발 PC 에 압축 영상 플러그인이 있어야 RViz 에 보임**: `sudo apt install ros-jazzy-compressed-image-transport` (설치 뒤 RViz 다시 켜기).

## 정면과 주행 방향

- 로봇 정면 = **카메라가 보는 쪽** (`base_front` +x). 수동 조작과 GUI 표시의 기준.
- Nav2(3D Nav 미션)만 **라이다 쪽**(`base_footprint` +x)을 앞세워 달린다. 카메라 쪽 약 60도는 팔에 가려 라이다에 안 보이기 때문.
  목표 `yaw_deg`, RViz "2D Goal Pose" / "2D Pose Estimate" 화살표도 라이다 쪽 방향이다.
- 변환은 `scripts/front_drive.py` (navigation.launch.py 가 켬, `with_nav:=false` 면 luco_bringup 이 켬). 조이스틱은 luco_bringup 이 `/front/joy_cmd_vel` 로 리맵하고, GUI 는 아래 옵션으로 켠다.

```bash
ros2 run luco_monitor luco_monitor --ros-args -p cmd_vel_topic:=/front/cmd_vel -p base_frame:=base_front -p plan_topic:=/front/plan
```

## 주의

- 속도 (2026-12-18 올림): 상한 1.0 m/s / 1.2 rad/s (velocity_smoother `max_velocity`, mppi `vx_max`), rpp 순항 0.9 m/s (`desired_linear_vel`).
  올리며 로컬 costmap 5 -> 6 m, mppi `prune_distance` 1.7 -> 3.2 m. 바퀴 컨트롤러 상한 2.0 m/s, drive_guard 가속 1.0 m/s^2.
  최저 속도는 바퀴 문턱(0.5 rad/s = 0.06 m/s, `luco_drive_guard` calibrate_drive 실측) 위로: 도착 직전 0.12, 감속 0.15 m/s.
- 컨트롤러를 MPPI 에서 RPP 로 바꾼 이유: 로봇 PC 에서 MPPI 가 10 Hz 도 못 맞추고, 바퀴가 안 도는 작은 명령(0.03 m/s)을 냄.
  RPP 는 장애물을 스스로 돌아가지 않음 (충돌 예상 시 멈춤, 전역 경로 1 Hz 재계획이 돌아가는 길을 줌).
- 라이다 드라이버 최소 거리 0.9 m: 로봇 0.9 m 안쪽에 새로 나타난 장애물은 안 보인다 (멀리서 본 장애물은 costmap에 남음).
- footprint: URDF 충돌 모델 기준 x -0.37 ~ 0.31, y ±0.23 (접은 팔 포함). 팔을 펴고 주행하면 안 맞음.
- 출력은 `/drive_guard/cmd_vel` (TwistStamped) -> 로봇 luco_ws 의 `luco_drive_guard` 가 바퀴 속도/IMU 로 확인하며 `/diff_drive_controller/cmd_vel` 로 보냄
  (왼쪽 바퀴 모터가 가끔 출발을 안 하는 문제 대응: 느리게 출발, 안 돌면 정지 후 재시도). 감시 없이 바로: `cmd_vel_out:=/diff_drive_controller/cmd_vel`.
  조이스틱과 동시에 쓰려면 twist_mux 같은 중재가 필요.
