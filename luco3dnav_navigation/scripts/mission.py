#!/usr/bin/env python3
"""미션 실행: 위치추정이 끝나길 기다렸다가 미리 정해 둔 목표 지점들로 차례로 이동.

  mission.launch.py 가 띄움. 따로:  ros2 run luco3dnav_navigation mission.py --ros-args -p goals_file:=<yaml>

1. (wait_start:=true 면) /mission/start (std_srvs/Trigger) 호출을 기다림. 끝나거나 취소된 뒤 다시 호출하면 처음부터 다시.
   한 단계만: /mission/step/precheck (2번만), /mission/step/nav_to_zone (3번만, 점검이 안 끝났으면 바로 실패).
   기본(wait_start:=false)은 켜자마자 한 번 시작.
2. /localizer/relocalize_check 가 valid 가 될 때까지 기다림 (global_localize 가 시작 위치를 찾고 localizer 가 수렴).
3. Nav2 /navigate_to_pose 로 goals_file 의 목표를 순서대로 보냄. 실패하면 goal_retries 번 다시.
4. 진행 상황은 /mission/status (std_msgs/String, 마지막 값 유지) 로 냄:
     waiting_start -> localizing -> waiting_nav -> navigating <i>/<n> <이름> -> succeeded | failed: <이유>
     한 단계만 실행했으면 succeeded <단계> (예: succeeded PRECHECK)
   /mission/cancel (std_srvs/Trigger) 로 중간에 멈춤 (현재 목표 취소).
5. stack_cmd 가 있으면 (bringup_luco 기본, nav_on_demand:=true) Nav2 를
   출발할 때 이 명령으로 띄우고 끝나면 끔. 위치추정(FAST-LIO + localizer + global_localize)은 mission.launch.py 가
   처음부터 늘 켜 둠 (2026-12-18, 출발 때 위치를 다시 찾느라 9 초씩 걸렸음). 센서 드라이버와 front_drive 는 bringup 이 늘 켬.
   PRECHECK 만 성공했으면 NAV_TO_ZONE 을 위해 켜 둠 (stack_idle_stop 초 동안 다음 요청이 없으면 끔).
   Nav2 가 이미 떠 있으면(따로 띄운 경우) 그걸 쓰고 끄지 않음.

6. GOTO (GUI 지도에서 찍은 곳으로, 미션 목록과 별개. wait_start:=true 일 때만):
   /mission/goto/start (Trigger) -> Nav2 켜고 위치추정 확인, 준비되면 상태 goto ready
   /mission/goto (geometry_msgs/PoseStamped, map) 로 목표를 받으면 이동. yaw 는 도착했을 때 정면(카메라 쪽) 방향
   (Nav2 에는 +180도 해서 보냄). 이동 중 새 목표가 오면 그쪽으로 바꿈. 도착하면 스택을 끄고 끝.
   상태는 /mission/status 에 앞에 'goto ' 를 붙여 냄: goto localizing -> goto waiting_nav -> goto ready
     -> goto navigating (x, y) -> goto succeeded | goto failed: <이유>.  /mission/cancel 로 취소.
   goto ready 에서 stack_idle_stop 초 동안 목표가 없으면 끔.
7. GOSTART (시작점으로, wait_start:=true 일 때만): /mission/gostart/start (Trigger) -> GOTO 와 같은데 목표가
   goals_file 의 start: {x, y, yaw_deg} 로 미리 정해져 있음 (준비되면 바로 이동, 상태도 'goto ...').
   누를 때마다 파일을 다시 읽음 (좌표를 고친 뒤 노드를 다시 띄울 필요 없음). start 가 없거나 null 이면 거부.
   Nav2 가 도착(허용 25 cm, 약 17도)하면 정밀 정렬을 이어서 함 (align_*, 2026-12-17):
   map->base_footprint TF 를 보면서 짧게 끊어 직진/제자리 회전 -> 위치 align_xy_tol, 방향 align_yaw_tol_deg 안으로.
   바퀴 문턱(작은 명령은 안 움직임) 때문에 매번 '명령한 만큼 실제로 얼마나 움직였는지'를 재서 다음 명령 길이를 고침.
   명령은 align_cmd_topic(collision_monitor 입력)으로 보내 충돌 감시와 drive_guard 를 그대로 거침.
   정렬 중 상태: goto navigating (x, y) 정렬 ... (GUI 는 navigating 으로 봄). 시간 안에 못 맞추면 경고만 하고 성공 처리.

8. 도착 접근 (approach, 2026-12-18): 미션 목표 / GOTO / GOSTART 모두. Nav2 남은 경로가 approach_dist 안이 되면
   Nav2 를 멈추고 controller_server /follow_path 를 controller_id Graceful 로 직접 부름 (현재 위치 -> 목표 직선 경로).
   위치 + 방향을 한 곡선으로 맞춤 (approach_goal_checker: 8 cm, 5도). GOSTART 는 그 뒤 fine_align 으로 마지막 보정.
   Graceful 이 실패하면 예전처럼 Nav2 로 끝까지 감 (경고만). approach:=false 면 끔.
9. 주행 컨트롤러 / 전역 플래너 고르기 (GUI): /mission/controller, /mission/planner (std_msgs/String) 로 이름을 보냄
   (luco3dnav_navigation params/controllers/, params/planners/ 의 파일 이름: rpp | mppi, smac2d | lattice).
   이 노드가 Nav2 를 띄울 때(stack_cmd) 적용. 이미 이 노드가 띄운 Nav2 가 쉬고 있으면 꺼서 다음 출발 때 새 값으로 띄움.
   주행 중에 바꾸면 다음 출발부터. 현재 값은 /mission/nav_config (String, 마지막 값 유지) "controller=rpp planner=smac2d".
   Nav2 를 따로 띄운 경우(stack_cmd 없음 / 이미 떠 있던 Nav2)는 적용 안 됨 (경고).

10. VICTIM (params/victim_search.yaml, 2026-12-21): /mission/step/victim 으로만 (task planner 4단계 VICTIM_BOX 시작).
   /mission/start (3단계 NAV_3D: PRECHECK -> NAV_TO_ZONE) 에는 안 들어감 (2026-12-21, 목표 주행과 상자 찾기는 별개).
   victim.origins 의 둘러볼 곳들을 차례로 (못 찾으면 다음 곳): 이동
   -> /arm_hardware active, arm_up_path 로 팔 들기 -> joint1 을 쉬지 않고 돌리며 YOLO 만(lucoCV box_detector_node)
      보다가 victim box 가 보이면 멈추고 손목 카메라 깊이 검출 (victim_detector) 로 정확한 위치 (sweep, 2026-12-21).
      sweep:=false 거나 box_detector_node 가 없으면 예전처럼 scan_joint1_deg 마다 멈춰 찍기
   -> 팔 내리고 inactive -> 상자 정면 앞 standoff 로 Nav2 + fine_align -> 헤드 카메라로 다시 보고 정렬.
   본 면 앞이 global costmap 장애물로 좁으면 상자의 다른 면(옆/뒤) 중 빈 쪽으로 감 (victim.side_*, 2026-12-23).
   상자 앞에서 헤드 카메라로 상자를 다시 봐야 성공. 없으면(옮겨짐) 새로 보인 곳으로 가거나 팔을 다시 들어 찾음 (victim.lost_*).
   한 면에서 막히거나 오래 걸리면 다른 면으로, 면을 다 해 봐도 안 되면 팔을 다시 들어 위치를 새로 재고 한 번 더 (victim.rescan_*).
   상태 victim origin -> victim arm up -> victim scanning .. -> victim found ..
     -> victim approaching .. -> victim aligned .. -> succeeded

goals_file 형식 (map 좌표, 기준 지도가 바뀌면 다시 잡아야 함):
  goals:
    - {name: door, x: 1.0, y: 2.0, yaw_deg: 90}
  start: {x: 0.0, y: 0.0, yaw_deg: 0}     # GOSTART 시작점 (없어도 됨)
"""
import ctypes
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.duration
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import victim_geometry as vg  # noqa: E402


def load_goals(path):
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    goals = []
    for i, g in enumerate(data.get('goals') or []):
        goals.append({'name': str(g.get('name', f'goal{i + 1}')), 'x': float(g['x']), 'y': float(g['y']),
                      'yaw': math.radians(float(g.get('yaw_deg', 0.0)))})
    if not goals:
        raise ValueError(f'목표 없음: {path} (goals: 목록)')
    return goals


def load_start(path):
    """goals_file 의 start: {x, y, yaw_deg} (GOSTART 시작점). 없거나 값이 null 이면 None"""
    with open(path) as f:
        s = (yaml.safe_load(f) or {}).get('start') or {}
    if any(s.get(k) is None for k in ('x', 'y', 'yaw_deg')):
        return None
    return {'name': 'start', 'x': float(s['x']), 'y': float(s['y']), 'yaw': math.radians(float(s['yaw_deg'])),
            'precise': True}


def nav_choices(folder):
    """luco3dnav_navigation params/<folder>/*.yaml 이름들 (controllers / planners)"""
    d = os.path.join(get_package_share_directory('luco3dnav_navigation'), 'params', folder)
    return sorted(f[:-5] for f in os.listdir(d) if f.endswith('.yaml'))


# VICTIM 설정 기본값 (params/victim_search.yaml 이 덮어씀, 설명은 거기에)
VICTIM_DEFAULTS = {
    'origins': [0.0, 0.0, 0.0],         # x, y, yaw_deg 를 이어 붙인 목록 (둘러볼 곳 여러 개)
    'origin_near_radius': 0.8,
    'origin_near_timeout': 8.0,
    'arm_lifecycle': '/arm_hardware',
    'arm_action': '/arm_controller/follow_joint_trajectory',
    'arm_joints': ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4'],
    'arm_up_path': [0.0],               # [0.0] = 미설정 (빈 목록은 파라미터 타입을 못 정함)
    'arm_home_pose': [0.0],
    'arm_speed': 0.4,
    'scan_joint1_deg': [-135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0],
    'scan_settle': 0.6,
    'sweep': True,
    'sweep_topic': '/box_detector_node/wrist/detections',
    'sweep_speed_deg': 20.0,
    'sweep_conf': 0.5,
    'sweep_frames': 2,
    'class_name': 'victim_box',
    'min_hits': 3,
    'max_range': 4.0,
    'center_on_found': True,
    'standoff': 0.7,
    'final_advance': 0.4,
    'final_min_center_dist': 0.35,
    'final_lateral_tol': 0.015,
    'side_check': True,
    'side_costmap': '/global_costmap/costmap',
    'side_clearance': 0.2,
    'side_box_depth': 0.0,
    'side_box_margin': 0.1,
    'side_footprint': [-0.37, 0.31, -0.23, 0.23],
    'side_max_tries': 3,
    'side_min_clearance': 0.05,
    'side_timeout': 120.0,
    'side_stuck_time': 25.0,
    'side_controller': 'BoxApproach',
    'side_align_xy': 0.15,
    'side_align_yaw_deg': 10.0,
    'side_wait': 12.0,
    'rescan_tries': 2,
    'rescan_clearance': 0.3,
    'look_tries': 3,
    'lost_tries': 2,
    'moved_dist': 0.35,
    'mid_check_dist': 0.58,
    'mid_moved_dist': 0.2,
    'lidar_topic': '/fastlio2/body_cloud',
    'lidar_height': 0.368,
    'lidar_x': 0.170,
    'lidar_gone_time': 1.5,
    'detector': '/victim_detector',
    'far_camera': 'wrist',
    'near_camera': 'head',
    'refine_tries': 2,
    'refine_radius': 0.8,
    'refine_done_xy': 0.04,
    'refine_done_yaw_deg': 3.0,
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        dp = self.declare_parameter
        self.goals_file = dp('goals_file', '').value
        self.wait_start = dp('wait_start', False).value
        self.loc_timeout = dp('localize_timeout', 120.0).value
        self.nav_timeout = dp('nav_wait_timeout', 90.0).value
        self.restart_after = dp('nav_restart_after', 10.0).value
        self.retries = dp('goal_retries', 2).value
        self.frame = dp('frame', 'map').value
        self.goals = load_goals(self.goals_file)
        self.stack_cmd = [a for a in dp('stack_cmd', ['']).value if a]
        self.stack_idle_stop = dp('stack_idle_stop', 300.0).value
        self.stack = None               # 이 노드가 띄운 Nav2 (subprocess.Popen)
        self.stack_idle_since = None
        # GOSTART 정밀 정렬 (Nav2 도착 뒤)
        self.align = dp('align', True).value
        self.align_xy_tol = dp('align_xy_tol', 0.05).value              # m
        self.align_yaw_tol = math.radians(dp('align_yaw_tol_deg', 2.0).value)
        self.align_heading_tol = math.radians(dp('align_heading_tol_deg', 10.0).value)  # 직진 전에 이만큼은 맞춤
        self.align_max_dist = dp('align_max_dist', 0.6).value            # 이보다 멀면 정렬 안 함 (위치추정 이상 의심)
        self.align_timeout = dp('align_timeout', 40.0).value
        self.align_lin = dp('align_linear_speed', 0.2).value             # m/s (drive_guard 최저 바퀴 속도 위)
        self.align_ang = dp('align_angular_speed', 0.5).value            # rad/s
        self.align_settle = dp('align_settle', 0.6).value                # 명령 뒤 멈춰서 기다리는 시간
        # 짧은 명령의 실제 움직임 모델: drive_guard / diff_drive 가 가속 제한(1 m/s², 1 rad/s²)으로 올렸다 내리고,
        # 바퀴 0.5 rad/s(calibrate_drive 실측 문턱) 아래에서는 안 움직임 -> 차체로 직진 0.058 m/s, 회전 0.16 rad/s
        self.align_acc = (dp('align_linear_accel', 1.0).value, dp('align_angular_accel', 1.0).value)
        self.align_dead = (dp('align_linear_dead', 0.058).value, dp('align_angular_dead', 0.16).value)
        self.base_frame = dp('base_frame', 'base_footprint').value
        # 도착 접근: 남은 경로가 approach_dist 안이면 Nav2 를 멈추고 Graceful 로 (위치 + 방향)
        self.approach = dp('approach', True).value
        self.approach_dist = dp('approach_dist', 0.8).value
        self.approach_timeout = dp('approach_timeout', 30.0).value
        self.approach_controller = dp('approach_controller', 'Graceful').value
        self.approach_goal_checker = dp('approach_goal_checker', 'approach_goal_checker').value
        self.approach_progress_checker = dp('approach_progress_checker', 'approach_progress_checker').value
        # 주행 컨트롤러 / 전역 플래너 (stack_cmd 로 Nav2 를 띄울 때 controller:= planner:= 로 붙임)
        self.choices = {'controller': nav_choices('controllers'), 'planner': nav_choices('planners')}
        self.nav_config = {}
        for k, default in (('controller', 'mppi'), ('planner', 'smac2d')):
            v = dp(k, default).value
            if v not in self.choices[k]:
                self.get_logger().warn(f'{k}:={v} 없음 -> {default} (고를 수 있는 것: {self.choices[k]})')
                v = default
            self.nav_config[k] = v
        self.stack_config = None        # 지금 떠 있는 (이 노드가 띄운) 스택의 nav_config
        self.align_pub = self.create_publisher(
            TwistStamped, dp('align_cmd_topic', '/cmd_vel_smoothed').value, 10)
        # VICTIM (/mission/step/victim 만): 원점 -> 팔 들고 둘러보며 victim box 찾기 -> 정면 접근 (params/victim_search.yaml)
        # VICTIM 을 시작할 때마다 다시 읽음 -> 로봇에서 ros2 param set / victim_test --yaml 로 고쳐 가며 시험 (노드 재시작 없이)
        for k, d in VICTIM_DEFAULTS.items():
            dp(f'victim.{k}', d)
        self.load_victim()

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/mission/status', latched)
        self.config_pub = self.create_publisher(String, '/mission/nav_config', latched)
        for k in ('controller', 'planner'):
            self.create_subscription(String, f'/mission/{k}', lambda m, k=k: self.on_config(k, m.data), 1,
                                     callback_group=cb)
        self.steps = {'PRECHECK': self.precheck, 'NAV_TO_ZONE': self.nav_to_zone}    # 실행 순서대로
        self.step_funcs = dict(self.steps, VICTIM=self.victim)
        self.request = None             # 실행할(실행 중인) 단계 이름 목록
        self.lock = threading.Lock()
        self.cancelled = False
        self.goal_handle = None
        self.prefix = ''                # 상태 앞에 붙는 말 (GOTO 중 'goto ')
        self.goto_pose = None           # GOTO 목표 {'x', 'y', 'yaw'(Nav2 = 라이다 쪽)}
        self.goto_seq = 0               # 새 목표가 올 때마다 +1 (이동 중 목표 바꾸기)
        if self.wait_start:
            self.add_start('/mission/start', list(self.steps), cb)
            for name in self.step_funcs:
                self.add_start(f'/mission/step/{name.lower()}', [name], cb)
            self.add_start('/mission/goto/start', ['GOTO'], cb)
            self.create_subscription(PoseStamped, '/mission/goto', self.on_goto, 1, callback_group=cb)
            self.create_service(Trigger, '/mission/gostart/start', self.on_gostart, callback_group=cb)
        self.create_service(Trigger, '/mission/cancel', self.on_cancel, callback_group=cb)
        from interface.srv import IsValid
        self.IsValid = IsValid
        self.check = self.create_client(IsValid, '/localizer/relocalize_check', callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=cb)
        self.follow = ActionClient(self, FollowPath, '/follow_path', callback_group=cb)
        self.nav_feedback = None        # 마지막 NavigateToPose 피드백
        self.nav_active = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active', callback_group=cb)
        self.nav_manage = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes',
                                             callback_group=cb)
        self.cb = cb
        self.joints = {}                # /joint_states 마지막 값 (팔 궤적 첫 구간 시간 계산용)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=cb)
        self.arm = None                 # FollowJointTrajectory (arm_action 이 바뀌면 다시 만듦)
        # RViz 디버깅: 고른 상자, 정면 법선, 접근 목표 (rviz/navigation.rviz)
        self.victim_marker_pub = self.create_publisher(MarkerArray, '/mission/victim_markers', latched)
        self.ctrl_pub = self.create_publisher(String, '/controller_selector', latched)     # BT ControllerSelector 와 같은 QoS
        self.get_logger().info('VICTIM (/mission/step/victim 으로만): '
                               + self.victim_summary())
        names = ', '.join(f"{g['name']}({g['x']:.2f}, {g['y']:.2f}, {math.degrees(g['yaw']):.0f}도)"
                          for g in self.goals)
        self.get_logger().info(f'목표 {len(self.goals)}개 ({self.goals_file}): {names}')
        self.publish_config()

    # ---- Nav2 를 미션 때만 (위치추정은 늘 켜져 있음) ----
    def stack_running(self):
        return self.stack is not None and self.stack.poll() is None

    def stack_error(self):
        """이 노드가 띄운 스택이 혼자 끝나 버렸으면 그 이유"""
        if self.stack is not None and self.stack.poll() is not None:
            return f'Nav2 launch 가 끝나 버림 (코드 {self.stack.returncode}, 위 로그 확인)'
        return None

    def start_stack(self):
        if not self.stack_cmd or self.stack_running():
            return
        self.stack = None
        if any(n == 'bt_navigator' for n, _ in self.get_node_names_and_namespaces()):
            self.get_logger().info('Nav2 가 이미 떠 있음 -> 그걸 씀 (이 노드가 끄지 않음, '
                                   f'컨트롤러/플래너 선택 {self.config_str()} 은 적용 안 됨)')
            return
        cmd = self.stack_cmd + [f'{k}:={v}' for k, v in self.nav_config.items()]
        self.get_logger().info('Nav2 켬: ' + ' '.join(cmd))

        def child_setup():
            # 미션 노드가 어떻게 죽든(SIGKILL 포함) launch 도 SIGINT 를 받아 같이 끝남 (PR_SET_PDEATHSIG = 1)
            ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGINT)
        self.stack = subprocess.Popen(cmd, start_new_session=True, preexec_fn=child_setup)
        self.stack_config = dict(self.nav_config)

    def stop_stack(self, why=''):
        p, self.stack, self.stack_idle_since = self.stack, None, None
        if p is None or p.poll() is not None:
            return
        self.get_logger().info(f'Nav2 끔{" (" + why + ")" if why else ""}')
        # ros2 launch 는 SIGINT 를 받으면 자식 노드들을 차례로 끔. 안 끝나면 SIGTERM, 그래도 남으면 그룹째 SIGKILL
        for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0)):
            try:
                p.send_signal(sig)
                p.wait(timeout=wait)
                break
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                break
        try:
            os.killpg(p.pid, signal.SIGKILL)       # 남은 자식 노드 정리 (다 끝났으면 ProcessLookupError)
        except (ProcessLookupError, PermissionError):
            pass
        p.wait()

    # ---- 컨트롤러 / 플래너 선택 ----
    def config_str(self):
        return ' '.join(f'{k}={v}' for k, v in self.nav_config.items())

    def publish_config(self):
        self.config_pub.publish(String(data=self.config_str()))

    def on_config(self, kind, name):
        name = name.strip().lower()
        if name not in self.choices[kind]:
            self.get_logger().warn(f'{kind} "{name}" 없음 (고를 수 있는 것: {", ".join(self.choices[kind])})')
            return
        if self.nav_config[kind] == name:
            return
        self.nav_config[kind] = name
        self.publish_config()
        if not self.stack_cmd:
            self.get_logger().warn(f'{kind} -> {name}: 이 노드가 Nav2 를 띄우지 않아(stack_cmd 없음) 적용 안 됨. '
                                   f'navigation.launch.py {kind}:={name} 로 직접 띄울 것')
        elif self.stack_running() and self.request is None:
            # 쉬는 중(PRECHECK 뒤 대기)이면 꺼 두고 다음 출발 때 새 값으로 띄움
            self.stop_stack(f'{kind} -> {name}')
        elif self.stack_running():
            self.get_logger().info(f'{kind} -> {name}: 지금 주행이 끝난 뒤 다음 출발부터')
        else:
            self.get_logger().info(f'{kind} -> {name}: 다음 출발부터')

    # ------------------------------------------------------------------
    def status(self, s, warn=False):
        s = self.prefix + s
        self.status_pub.publish(String(data=s))
        if warn:        # rclpy: 한 줄에서 로그 등급을 바꿔 부르면 ValueError -> 따로 호출
            self.get_logger().warn(s)
        else:
            self.get_logger().info(s)

    def add_start(self, service, names, cb):
        def on_start(req, res):
            with self.lock:
                res.success = self.request is None
                if res.success:
                    self.cancelled = False      # 대기 중에 들어온 취소는 다음 출발에 영향 없음
                    self.goto_pose = None
                    self.request = names
            res.message = ('시작: ' + ' -> '.join(names)) if res.success else '이미 실행 중'
            return res
        self.create_service(Trigger, service, on_start, callback_group=cb)

    def on_goto(self, msg):
        with self.lock:
            if self.request != ['GOTO']:
                self.get_logger().warn('GOTO 목표 무시: GOTO 모드가 아님 (/mission/goto/start 먼저, 미션 중이면 끝난 뒤)')
                return
            if msg.header.frame_id and msg.header.frame_id != self.frame:
                self.get_logger().warn(f'GOTO 목표 무시: frame {msg.header.frame_id} (기대 {self.frame})')
                return
            q = msg.pose.orientation
            front = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            # 받은 yaw = 정면(카메라 쪽). Nav2 는 라이다 쪽(base_footprint +x)을 앞세우므로 +180도
            self.goto_pose = {'name': 'goto', 'x': msg.pose.position.x, 'y': msg.pose.position.y,
                              'yaw': math.atan2(math.sin(front + math.pi), math.cos(front + math.pi))}
            self.goto_seq += 1
        self.get_logger().info(f'GOTO 목표: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}), '
                               f'정면 {math.degrees(front):.0f}도')

    def on_gostart(self, req, res):
        """GOSTART: GOTO 를 시작하면서 목표를 goals_file 의 start 로 미리 넣어 둠 (준비되면 goto_loop 가 바로 감)"""
        try:
            start = load_start(self.goals_file)
            why = f'시작점 좌표 미설정 ({self.goals_file} 의 start: x, y, yaw_deg)'
        except Exception as e:      # 파일이 없거나 yaml 이 깨짐
            start, why = None, f'시작점 읽기 실패: {e}'
        with self.lock:
            if start is None:
                res.success, res.message = False, why
            elif self.request is not None:
                res.success, res.message = False, '이미 실행 중'
            else:
                self.cancelled = False
                self.goto_pose = start
                self.goto_seq += 1
                self.request = ['GOTO']
                res.success = True
                res.message = (f"시작: GOSTART ({start['x']:.2f}, {start['y']:.2f}, "
                               f"{math.degrees(start['yaw']):.0f}도)")
        (self.get_logger().info if res.success else self.get_logger().warn)('GOSTART ' + res.message)
        return res

    def on_cancel(self, req, res):
        self.cancelled = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        res.success, res.message = True, '취소'
        return res

    @staticmethod
    def wait(fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            time.sleep(0.05)
        return fut.done()

    # ------------------------------------------------------------------
    def wait_localized(self):
        self.status('localizing')
        end = time.time() + self.loc_timeout
        while not self.check.wait_for_service(timeout_sec=1.0):
            if self.stack_error():
                return self.stack_error()
            if self.cancelled:
                return '취소됨'
            if time.time() > end:
                return '/localizer/relocalize_check 서비스 없음 (localizer 안 뜸?)'
        while time.time() < end and not self.cancelled:
            if self.stack_error():
                return self.stack_error()
            f = self.check.call_async(self.IsValid.Request(code=0))
            if self.wait(f, 2.0) and f.result().valid:
                return None
            time.sleep(0.5)
        return '취소됨' if self.cancelled else f'위치추정 {self.loc_timeout:.0f}초 안에 안 끝남'

    def wait_nav_active(self):
        """action 서버가 있어도 lifecycle 이 active 가 아니면 목표를 거부함 -> lifecycle_manager 가 active 라고 할 때까지"""
        end = time.time() + self.nav_timeout
        if not self.nav.wait_for_server(timeout_sec=self.nav_timeout):
            return '/navigate_to_pose 없음 (Nav2 안 뜸?)'
        if not self.nav_active.wait_for_service(timeout_sec=max(1.0, end - time.time())):
            return f'{self.nav_active.srv_name} 없음'
        # Nav2 가 TF(lio_world 등)가 생기기 전에 기동하면 몇 초 만에 "Aborting bringup" 하고 그대로 멈춤
        # -> 위치추정이 끝난 지금(TF 있음) 일정 시간 안 되면 lifecycle_manager 에 RESET -> STARTUP 다시 요청
        t_restart = time.time() + self.restart_after
        while time.time() < end and not self.cancelled:
            if self.stack_error():
                return self.stack_error()
            f = self.nav_active.call_async(Trigger.Request())
            if self.wait(f, 2.0) and f.result().success:
                return None
            if time.time() > t_restart:
                self.get_logger().warn('Nav2 가 active 가 아님 -> 다시 기동 (RESET -> STARTUP)')
                for cmd in (ManageLifecycleNodes.Request.RESET, ManageLifecycleNodes.Request.STARTUP):
                    f = self.nav_manage.call_async(ManageLifecycleNodes.Request(command=cmd))
                    self.wait(f, 30.0)
                t_restart = time.time() + self.restart_after
            time.sleep(1.0)
        return '취소됨' if self.cancelled else \
            f'Nav2 가 {self.nav_timeout:.0f}초 안에 active 가 안 됨 (lifecycle_manager_navigation 로그 확인, TF?)'

    def go(self, g, abort=None, approach=True):
        """g 로 이동 (Nav2 -> 가까워지면 Graceful 접근). 성공 None, 실패 이유.
        abort: 주행 중 계속 부르는 함수. True 를 돌려주면 목표를 취소 (GOTO 목표 바꾸기)"""
        if not (approach and self.approach):
            return self.nav_to(g, abort)
        near = []
        err = self.nav_to(g, abort, near=near)
        if not near and err is not None:
            return err
        if abort is not None and abort():
            return '취소됨'
        if self.cancelled:
            return '취소됨'
        a_err = self.approach_to(g, abort)
        if a_err is None or a_err == '취소됨':
            return a_err
        self.get_logger().warn(f"{g['name']}: Graceful 접근 실패 ({a_err}) -> Nav2 로 끝까지")
        return self.nav_to(g, abort)

    def nav_to(self, g, abort=None, near=None, controller='FollowPath'):
        """Nav2 /navigate_to_pose. near 리스트를 주면 남은 경로가 approach_dist 안일 때 멈추고 near 에 표시.
        controller: controller_server 의 컨트롤러 이름 (BT ControllerSelector). 매번 보내므로 다음 이동에 안 남음"""
        self.ctrl_pub.publish(String(data=controller))
        msg = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = g['x'], g['y']
        p.pose.orientation.z, p.pose.orientation.w = math.sin(g['yaw'] / 2), math.cos(g['yaw'] / 2)
        msg.pose = p
        self.nav_feedback = None

        def on_fb(m):
            self.nav_feedback = m.feedback
        f = self.nav.send_goal_async(msg, feedback_callback=on_fb)
        if not self.wait(f, 10.0) or not f.result().accepted:
            return '목표 거부됨'
        self.goal_handle = f.result()
        rf = self.goal_handle.get_result_async()
        stopping = False
        while not rf.done():
            if not stopping and abort is not None and abort():
                self.goal_handle.cancel_goal_async()
                stopping = True
            fb = self.nav_feedback
            # 경로가 아직 없을 때 distance_remaining 은 0 -> 0 보다 클 때만
            if not stopping and near is not None and fb is not None and 0.0 < fb.distance_remaining <= self.approach_dist:
                self.get_logger().info(f'목표까지 경로 {fb.distance_remaining:.2f} m -> Graceful 접근으로')
                near.append(True)
                self.goal_handle.cancel_goal_async()
                stopping = True
            time.sleep(0.1)
        self.goal_handle = None
        st = rf.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            if near is not None:
                near.append(True)      # approach_dist 전에 도착(가까운 목표) -> 그래도 접근으로 방향/위치 다듬기
            return None
        return {GoalStatus.STATUS_CANCELED: '취소됨', GoalStatus.STATUS_ABORTED: 'Nav2 실패(aborted)'}.get(
            st, f'상태 {st}')

    def approach_to(self, g, abort=None):
        """controller_server /follow_path (Graceful) 로 현재 위치 -> g 직선 경로. 성공 None, 실패 이유"""
        if not self.follow.wait_for_server(timeout_sec=5.0):
            return '/follow_path 없음'
        fb = self.nav_feedback
        if fb is None:
            return '현재 위치 모름 (Nav2 피드백 없음)'
        x0, y0 = fb.current_pose.pose.position.x, fb.current_pose.pose.position.y
        dist = math.hypot(g['x'] - x0, g['y'] - y0)
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        n = max(1, int(dist / 0.05))
        qz, qw = math.sin(g['yaw'] / 2), math.cos(g['yaw'] / 2)
        for i in range(n + 1):          # 모든 점 방향 = 목표 방향 (Graceful 이 목표 자세로 들어가게)
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x0 + (g['x'] - x0) * i / n
            ps.pose.position.y = y0 + (g['y'] - y0) * i / n
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
            path.poses.append(ps)
        goal = FollowPath.Goal(path=path, controller_id=self.approach_controller,
                               goal_checker_id=self.approach_goal_checker,
                               progress_checker_id=self.approach_progress_checker)
        f = self.follow.send_goal_async(goal)
        if not self.wait(f, 10.0) or not f.result().accepted:
            return 'follow_path 목표 거부됨'
        self.goal_handle = f.result()
        rf = self.goal_handle.get_result_async()
        end = time.time() + self.approach_timeout
        stopped = None
        while not rf.done():
            if stopped is None:
                if abort is not None and abort():
                    stopped = '취소됨'
                elif time.time() > end:
                    stopped = f'{self.approach_timeout:.0f}초 안에 못 맞춤'
                if stopped:
                    self.goal_handle.cancel_goal_async()
            time.sleep(0.1)
        self.goal_handle = None
        st = rf.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"{g['name']}: Graceful 접근 끝 ({dist:.2f} m 에서 시작)")
            return None
        if self.cancelled:
            return '취소됨'
        if stopped:
            return stopped
        return f'상태 {st} (error_code {rf.result().result.error_code})'

    def ready_error(self):
        """주행 직전 확인: 위치추정과 Nav2 가 지금 준비돼 있는지 (NAV_TO_ZONE 만 따로 실행할 때 엉뚱한 위치에서 출발 방지)"""
        if not self.check.wait_for_service(timeout_sec=3.0):
            return '위치추정 안 떠 있음'
        f = self.check.call_async(self.IsValid.Request(code=0))
        if not self.wait(f, 3.0) or not f.result().valid:
            return '위치추정 안 됨 (PRECHECK 먼저)'
        if not self.nav_active.wait_for_service(timeout_sec=3.0):
            return 'Nav2 안 떠 있음'
        f = self.nav_active.call_async(Trigger.Request())
        if not self.wait(f, 3.0) or not f.result().success:
            return 'Nav2 준비 안 됨 (PRECHECK 먼저)'
        return None

    # ---- 단계: 성공하면 None, 실패하면 이유 ----
    def precheck(self):
        err = self.wait_localized()
        if err:
            return err
        self.status('waiting_nav')
        return self.wait_nav_active()

    def nav_to_zone(self):
        err = self.ready_error()
        if err:
            return err
        n = len(self.goals)
        for i, g in enumerate(self.goals, 1):
            for k in range(self.retries + 1):
                if self.cancelled:
                    return '취소됨'
                self.status(f"navigating {i}/{n} {g['name']}" + (f' (재시도 {k})' if k else ''))
                err = self.go(g)
                if err is None:
                    break
                self.get_logger().warn(f"{g['name']}: {err}")
                if self.cancelled:
                    return '취소됨'
                time.sleep(3.0)
            else:
                return f"{g['name']} 도착 실패 ({err})"
        return None

    # ---- VICTIM: 원점 -> 팔 들고 둘러보기 -> victim box 정면 접근 ----
    def load_victim(self):
        g = lambda k: self.get_parameter(f'victim.{k}').value  # noqa: E731
        o = [float(a) for a in g('origins')]    # x, y, yaw_deg 씩 (라이다 쪽, goals 와 같은 기준)
        self.victim_origins = [{'name': f'origin{i // 3 + 1}', 'x': o[i], 'y': o[i + 1], 'yaw': math.radians(o[i + 2])}
                               for i in range(0, len(o) - 2, 3)]
        self.origin_near_radius = float(g('origin_near_radius'))
        self.origin_near_timeout = float(g('origin_near_timeout'))
        self.arm_lifecycle = g('arm_lifecycle')
        self.arm_action = g('arm_action')
        self.arm_joints = list(g('arm_joints'))
        self.arm_up_path = [float(a) for a in g('arm_up_path')]
        self.arm_home = [float(a) for a in g('arm_home_pose')]
        self.arm_speed = float(g('arm_speed'))
        self.scan_j1 = [math.radians(a) for a in g('scan_joint1_deg')]
        self.scan_settle = float(g('scan_settle'))
        self.sweep = bool(g('sweep'))
        self.sweep_topic = g('sweep_topic')
        self.sweep_speed = math.radians(float(g('sweep_speed_deg')))
        self.sweep_conf = float(g('sweep_conf'))
        self.sweep_frames = int(g('sweep_frames'))
        self.victim_class = g('class_name')
        self.victim_min_hits = int(g('min_hits'))
        self.victim_max_range = float(g('max_range'))
        self.victim_center = bool(g('center_on_found'))
        self.victim_standoff = float(g('standoff'))
        self.final_advance = float(g('final_advance'))
        self.final_min_center = float(g('final_min_center_dist'))
        self.final_lateral_tol = float(g('final_lateral_tol'))
        self.side_check = bool(g('side_check'))
        self.side_costmap = g('side_costmap')
        self.side_clearance = float(g('side_clearance'))
        self.side_box_depth = float(g('side_box_depth'))
        self.side_box_margin = float(g('side_box_margin'))
        self.side_footprint = [float(a) for a in g('side_footprint')]
        self.side_max_tries = max(1, int(g('side_max_tries')))
        self.side_min_clearance = float(g('side_min_clearance'))
        self.side_timeout = float(g('side_timeout'))
        self.side_stuck_time = float(g('side_stuck_time'))
        self.side_controller = g('side_controller')
        self.side_align_xy = float(g('side_align_xy'))
        self.side_align_yaw = math.radians(float(g('side_align_yaw_deg')))
        self.side_wait = float(g('side_wait'))
        self.rescan_tries = int(g('rescan_tries'))
        self.rescan_clearance = float(g('rescan_clearance'))
        self.look_tries = max(1, int(g('look_tries')))
        self.lost_tries = int(g('lost_tries'))
        self.moved_dist = float(g('moved_dist'))
        self.mid_check = float(g('mid_check_dist'))
        self.mid_moved = float(g('mid_moved_dist'))
        self.lidar_topic = g('lidar_topic')
        self.lidar_h = float(g('lidar_height'))
        self.lidar_x = float(g('lidar_x'))
        self.lidar_gone_time = float(g('lidar_gone_time'))
        self.victim_detector = g('detector')
        self.victim_far_cam = g('far_camera')
        self.victim_near_cam = g('near_camera')
        self.victim_refine = int(g('refine_tries'))
        self.victim_refine_radius = float(g('refine_radius'))
        self.victim_done_xy = float(g('refine_done_xy'))
        self.victim_done_yaw = math.radians(float(g('refine_done_yaw_deg')))

    def victim_summary(self):
        pts = ', '.join(f"({o['x']:.2f}, {o['y']:.2f}, {math.degrees(o['yaw']):.0f}도)" for o in self.victim_origins)
        return (f"둘러볼 곳 {len(self.victim_origins)}개 {pts}, "
                + (f'돌리며 찾기 {math.degrees(self.sweep_speed):.0f}도/s, ' if self.sweep else '멈춰 찍기, ')
                + f'팔 경로 {len(self.arm_up_path) // max(1, len(self.arm_joints))}점, '
                f'joint1 {[round(math.degrees(a)) for a in self.scan_j1]}, standoff {self.victim_standoff} m')

    def victim(self):
        self.load_victim()
        self.lidar_seen, self.victim_xy = False, (0.0, 0.0)
        self.get_logger().info('VICTIM 설정: ' + self.victim_summary())
        if self.arm is None or self.arm._action_name != self.arm_action:
            self.arm = ActionClient(self, FollowJointTrajectory, self.arm_action, callback_group=self.cb)
        self.publish_victim(None, None)
        err = self.ready_error()
        if err:
            return err
        n = len(self.arm_joints)
        if len(self.arm_up_path) < n or len(self.arm_up_path) % n:
            return (f'victim.arm_up_path 미설정 (관절 {n}개씩 이어 붙인 자세 목록, 마지막 = 둘러보기 자세). '
                    'params/victim_search.yaml')
        if not self.victim_origins:
            return 'victim.origins 미설정 (x, y, yaw_deg 씩). params/victim_search.yaml'
        # 둘러볼 곳마다: 가서 팔 들고 찾기. 못 찾으면 다음 곳 (2026-12-21 사용자: 1번에서 못 찾으면 2번)
        missed = []
        for i, o in enumerate(self.victim_origins, 1):
            err = self.victim_go_origin(o, i)
            if err:
                return err
            target, err = self.victim_scan()
            if target is not None:
                return self.victim_reach(target, i)
            if self.cancelled or not err.startswith('victim box 못 찾음'):
                return err
            missed.append(f'{i}번 {err}')
            if i < len(self.victim_origins):
                self.get_logger().warn(f'{i}번 곳에서 {err} -> {i + 1}번 곳으로')
        return ' / '.join(missed)

    def victim_reach(self, target, idx):
        """상자 앞까지. 두 가지 경우 상자 위치를 새로 잡고 다시 감:
        SIDE_FAIL (면을 바꿔 가며 해도 안 됨): 팔을 다시 들어 새로 잼 (rescan_tries 번)
        LOST (앞에 갔는데 상자가 없음 = 재고 나서 옮겨짐): 헤드 카메라에 다른 곳에서 보였으면 그리로,
        아니면 팔을 다시 들어 찾음 (lost_tries 번). 끝내 못 보면 실패 (2026-12-23 사용자: 없는데 완료로 넘어갔음)"""
        sides = lost = 0
        self.victim_sure = False        # 팔을 다시 들어 같은 자리에서 봤음 -> 헤드에 안 보여도 믿음
        while True:
            self.victim_new = None
            self.victim_xy = target['xy']
            err = self.victim_approach(target)
            if err is None or self.cancelled:
                return err
            if err.startswith(self.LOST):
                if lost >= self.lost_tries:
                    return err
                lost += 1
                sides = 0               # 새 위치에서는 면 바꾸기도 처음부터
                if self.victim_new is not None:
                    target, self.victim_sure = self.victim_new, False
                    self.lidar_seen = True      # 헤드 카메라로 방금 봄
                    self.get_logger().warn(f'{err} -> 새로 보인 곳으로 ({lost}/{self.lost_tries})')
                    self.status(f"victim moved ({target['xy'][0]:.2f}, {target['xy'][1]:.2f})")
                    continue
                n = f'{lost}/{self.lost_tries}'
            elif err.startswith(self.SIDE_FAIL):
                if sides >= self.rescan_tries:
                    return err
                sides += 1
                n = f'{sides}/{self.rescan_tries}'
            else:
                return err
            self.get_logger().warn(f'{err} -> 상자 위치 다시 재기 ({n})')
            old = target
            target, e = self.victim_rescan(idx)
            if target is None:
                return e if self.cancelled else f'{err}, 다시 찾기 실패 ({e})'
            self.victim_sure = math.dist(target['xy'], old['xy']) < 0.3

    def victim_rescan(self, idx):
        """그 자리에서 팔을 들어 다시 찾기. 주변이 좁으면 (외곽에서 rescan_clearance 안에 장애물, 테이블 등에 팔이 닿을 수 있음)
        또는 그 자리에서 못 찾으면 둘러볼 곳들로 (idx 번부터 차례로). (상자 묶음, 실패 이유)"""
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        listener = TransformListener(buf, self, spin_thread=False)
        try:
            obst, pose = self.costmap_obstacles(), self.robot_pose(buf)
        finally:
            listener.unregister()
        if self.cancelled:
            return None, '취소됨'
        room = None if obst is None or pose is None else vg.footprint_clearance(obst, pose, self.side_footprint)
        if room is not None and room >= self.rescan_clearance:
            self.status('victim rescan 그 자리에서')
            target, err = self.victim_scan()
            if target is not None or self.cancelled or not err.startswith('victim box 못 찾음'):
                return target, err
            self.get_logger().warn(f'그 자리에서 {err} -> 둘러볼 곳으로')
        else:
            self.get_logger().warn('주변 여유 ' + ('모름' if room is None else f'{room:.2f} m')
                                   + f' (기준 {self.rescan_clearance} m) -> 팔을 들지 않고 둘러볼 곳으로 돌아감')
        n = len(self.victim_origins)
        for i in [(idx - 1 + k) % n for k in range(n)]:
            err = self.victim_go_origin(self.victim_origins[i], i + 1)
            if err:
                return None, err
            target, err = self.victim_scan()
            if target is not None or self.cancelled or not err.startswith('victim box 못 찾음'):
                return target, err
        return None, err

    class LidarWatch:
        """상자 자리가 비었는지 라이다로 계속 봄 (이동 중에도. 헤드 카메라는 상자 앞 1 m 안에서만 보임).
        lidar_gone_time 초 동안 계속 'empty' 면 gone = True. 라이다는 상자인지 구분 못 하므로 '있음' 의 근거로는 안 씀"""

        def __init__(self, node, buf, xy):
            from sensor_msgs.msg import PointCloud2
            self.n, self.buf, self.xy, self.recent = node, buf, xy, []
            self.state, self.count, self.gone, self.since, self.last = 'unknown', 0, False, None, 0.0
            self.sub = node.create_subscription(PointCloud2, node.lidar_topic, self.on_cloud,
                                                qos_profile_sensor_data, callback_group=node.cb) if node.lidar_topic else None

        def on_cloud(self, m):
            now = time.time()
            if now - self.last < 0.2:           # 5 Hz 면 충분
                return
            self.last = now
            try:                                # 스캔 시각의 자세로 (도는 중에 밀리지 않게). 없으면 이 장은 버림
                t = self.buf.lookup_transform(self.n.frame, m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp),
                                              timeout=rclpy.duration.Duration(seconds=0.1))
            except Exception:
                return
            from sensor_msgs_py import point_cloud2 as pc2
            p = pc2.read_points_numpy(m, field_names=('x', 'y', 'z'))
            q, tr = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.feed(p, (tr.x, tr.y, yaw), now)

        def feed(self, p, pose, now):
            import numpy as np
            c, s = math.cos(pose[2]), math.sin(pose[2])
            xy = p[:, :2] @ np.array([[c, s], [-s, c]]) + np.array(pose[:2])
            lidar = (pose[0] + c * self.n.lidar_x, pose[1] + s * self.n.lidar_x)
            self.recent = [r for r in self.recent if now - r[0] < 1.0]      # 먼 상자는 한 장에 점이 몇 개뿐 -> 1 초 치를 모음
            self.recent.append((now, vg.lidar_box_counts(xy, p[:, 2], lidar, self.n.lidar_h, self.xy)))
            self.state = vg.lidar_box_state([r[1] for r in self.recent])
            self.count += 1
            if self.state != 'empty':
                self.since = None
            else:
                self.since = self.since or now
                self.gone = self.gone or now - self.since >= self.n.lidar_gone_time

        def settle(self, timeout):
            """멈춰 있을 때 timeout 초까지 보고 마지막 상태. 비었으면 gone 이 될 때까지"""
            self.recent, self.count, self.since = [], 0, None       # 지금부터 본 것만 (움직이던 때 것이 섞이지 않게)
            end = time.time() + timeout
            while time.time() < end and not self.gone and not self.n.cancelled:
                if self.count >= 3 and self.state == 'here':
                    break
                time.sleep(0.1)
            return 'gone' if self.gone else self.state

        def close(self):
            if self.sub is not None:
                self.n.destroy_subscription(self.sub)
                self.sub = None

    def victim_look(self, anchor, tries=None):
        """상자 앞에서 near_camera 로 상자가 정말 있는지. ('near', 묶음) = 그 자리에 있음, ('moved', 묶음) = 다른 곳에 보임,
        ('gone', None) = 안 보임, ('noimg', 이유) = 카메라/검출기 문제. 한 번 안 보여도 look_tries 번까지 다시 봄"""
        far, seen, why = [], False, ''
        for k in range(tries or self.look_tries):
            if self.cancelled:
                break
            if k:
                time.sleep(0.5)
            r, err = self.detect(self.victim_near_cam)
            if err:
                why = err
                continue
            seen = True
            near = [d for d in r['dets'] if math.dist(d['xy'], anchor) < self.victim_refine_radius]
            if near:
                return 'near', vg.cluster(near)[0]
            far += [d for d in r['dets'] if d['range'] <= self.victim_max_range]
        groups = vg.cluster(far)
        if groups and groups[0]['hits'] >= self.victim_min_hits:
            return 'moved', groups[0]
        return ('gone', None) if seen else ('noimg', why)

    def victim_go_origin(self, o, idx=1):
        """둘러볼 곳으로. 장애물로 정확히 못 가도 origin_near_radius 안에서 origin_near_timeout 초 넘게 헤매거나
        Nav2 가 실패하면 그 자리에서 시작 (멈추고 None). 반경 밖에서 실패하면 재시도 뒤 실패 이유"""
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        listener = TransformListener(buf, self, spin_thread=False)
        state = {'since': None, 'gave_up': False}

        def dist():
            try:
                t = buf.lookup_transform(self.frame, self.base_frame, rclpy.time.Time())
            except Exception:
                return None
            return math.hypot(t.transform.translation.x - o['x'], t.transform.translation.y - o['y'])

        def near_too_long():
            d = dist()
            if d is None or d > self.origin_near_radius:
                state['since'] = None
                return False
            if state['since'] is None:
                state['since'] = time.time()
            if time.time() - state['since'] > self.origin_near_timeout:
                state['gave_up'] = True
            return state['gave_up']
        try:
            for k in range(self.retries + 1):
                if self.cancelled:
                    return '취소됨'
                self.status(f"victim origin {idx}/{len(self.victim_origins)} ({o['x']:.2f}, {o['y']:.2f})"
                            + (f' (재시도 {k})' if k else ''))
                err = self.go(o, abort=near_too_long)
                if self.cancelled:
                    return '취소됨'
                d = dist()
                if err is None:
                    return None
                if state['gave_up'] or (d is not None and d <= self.origin_near_radius):
                    why = (f'{self.origin_near_timeout:.0f}초 넘게 못 맞춤' if state['gave_up'] else err)
                    self.cmd(0.0, 0.0)
                    self.get_logger().warn(f'둘러볼 곳 근처 {d:.2f} m 에서 시작 ({why})')
                    self.status(f'victim origin 근처 {d:.2f} m 에서 시작')
                    return None
                self.get_logger().warn(f'둘러볼 곳 이동 실패 ({err}), 남은 거리 '
                                       + ('?' if d is None else f'{d:.2f} m'))
                time.sleep(3.0)
            return f'둘러볼 곳 이동 실패 ({err})'
        finally:
            listener.unregister()

    def arm_power(self, on):
        """arm_hardware lifecycle: on = active (unconfigured 면 configure 부터), off = inactive (팔을 home 으로 접고 토크 끔)"""
        if not self.arm_lifecycle:
            return None
        get = self.create_client(GetState, f'{self.arm_lifecycle}/get_state', callback_group=self.cb)
        chg = self.create_client(ChangeState, f'{self.arm_lifecycle}/change_state', callback_group=self.cb)
        try:
            if not get.wait_for_service(timeout_sec=5.0):
                return f'{self.arm_lifecycle} 없음 (luco_arm_grasp arm_hardware 안 뜸?)'
            for _ in range(3):
                f = get.call_async(GetState.Request())
                if not self.wait(f, 5.0):
                    return f'{self.arm_lifecycle} 상태 못 읽음'
                st = f.result().current_state.id
                if on and st == State.PRIMARY_STATE_ACTIVE or not on and st != State.PRIMARY_STATE_ACTIVE:
                    return None
                tr = (Transition.TRANSITION_CONFIGURE if st == State.PRIMARY_STATE_UNCONFIGURED
                      else Transition.TRANSITION_ACTIVATE) if on else Transition.TRANSITION_DEACTIVATE
                self.get_logger().info(f'{self.arm_lifecycle}: 상태 {st} -> 전환 {tr}')
                f = chg.call_async(ChangeState.Request(transition=Transition(id=tr)))
                if not self.wait(f, 70.0) or not f.result().success:
                    return f'{self.arm_lifecycle} 전환 {tr} 실패 (그리퍼가 닫혀 있으면 끄기를 거절함)'
            return f'{self.arm_lifecycle} 를 {"active" if on else "inactive"} 로 못 맞춤'
        finally:
            self.destroy_client(get)
            self.destroy_client(chg)

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def arm_state(self):
        q = [self.joints.get(j) for j in self.arm_joints]
        return None if any(a is None for a in q) else q

    def arm_move(self, poses):
        """관절 자세들을 차례로 (FollowJointTrajectory 한 번). 각 구간 시간 = 가장 많이 도는 관절 / arm_speed"""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            return f'{self.arm._action_name} 없음 (팔 컨트롤러 안 켜짐?)'
        traj = JointTrajectory(joint_names=self.arm_joints)
        t, prev = 0.5, self.arm_state() or self.arm_now
        for q in poses:
            step = max(abs(a - b) for a, b in zip(q, prev)) if prev else math.pi / 2
            t += max(1.0, step / self.arm_speed)
            sec = int(t)
            traj.points.append(JointTrajectoryPoint(positions=list(q), velocities=[0.0] * len(q),
                                                    time_from_start=DurationMsg(sec=sec, nanosec=int((t - sec) * 1e9))))
            prev = q
        f = self.arm.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        if not self.wait(f, 10.0) or not f.result().accepted:
            return '팔 궤적 거부됨'
        self.goal_handle = f.result()
        rf = self.goal_handle.get_result_async()
        ok = self.wait(rf, t + 15.0)
        self.goal_handle = None
        if self.cancelled:
            return '취소됨'
        if not ok:
            return '팔 이동 시간 초과'
        r = rf.result()
        if r.status != GoalStatus.STATUS_SUCCEEDED or r.result.error_code != 0:
            return f'팔 이동 실패 (상태 {r.status}, error_code {r.result.error_code} {r.result.error_string})'
        self.arm_now = list(poses[-1])
        return None

    def arm_path(self):
        n = len(self.arm_joints)
        return [self.arm_up_path[i:i + n] for i in range(0, len(self.arm_up_path), n)]

    def detect(self, cam):
        """victim_detector 한 번 -> (결과 dict, 실패 이유)"""
        import json
        c = self.create_client(Trigger, f'{self.victim_detector}/{cam}/detect', callback_group=self.cb)
        try:
            if not c.wait_for_service(timeout_sec=5.0):
                return None, f'{self.victim_detector} 없음 (victim_detector 안 뜸?)'
            f = c.call_async(Trigger.Request())
            if not self.wait(f, 20.0):
                return None, '검출 응답 없음'
            if not f.result().success:
                return None, f'검출 실패: {f.result().message}'
            return json.loads(f.result().message), None
        finally:
            self.destroy_client(c)

    def camera_yaw(self, buf, cam):
        """map 에서 카메라 광축(optical z) 의 수평 방향. 못 읽으면 None"""
        try:
            t = buf.lookup_transform(self.frame, f'{cam}_camera_optical_frame', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        zx, zy = 2 * (x * z + y * w), 2 * (y * z - x * w)    # 회전 행렬 셋째 열 (광축)
        return math.atan2(zy, zx) if math.hypot(zx, zy) > 0.1 else None

    def scan_order(self, j1_now):
        """둘러볼 joint1 각도들: 지금 joint1 에서 가까운 끝부터"""
        order = sorted(self.scan_j1)
        if abs(order[-1] - j1_now) < abs(order[0] - j1_now):
            order.reverse()
        return order

    def add_dets(self, dets, r):
        dets += [d for d in r['dets'] if d['range'] <= self.victim_max_range]
        groups = vg.cluster(dets)
        return groups[0] if groups else None

    def victim_step_scan(self, scan, dets):
        """예전 방식: scan_joint1_deg 각도마다 멈춰서 깊이 검출. (best, 마지막 검출 결과, 실패 이유)"""
        order = self.scan_order(scan[0])
        self.scan_desc = f'joint1 {len(order)}곳'
        best = r = None
        for j1 in order:
            if self.cancelled:
                return None, None, '취소됨'
            err = self.arm_move([[j1] + scan[1:]])
            if err:
                return None, None, err
            time.sleep(self.scan_settle)
            r, err = self.detect(self.victim_far_cam)
            if err:
                return None, None, err
            best = self.add_dets(dets, r)
            self.status(f'victim scanning joint1 {math.degrees(j1):.0f}도: '
                        + (f"후보 ({best['xy'][0]:.2f}, {best['xy'][1]:.2f}) {best['hits']}번" if best else '없음'))
            if best and best['hits'] >= self.victim_min_hits:
                break
        return best, r, None

    def victim_sweep(self, scan, dets):
        """joint1 을 쉬지 않고 돌리며 YOLO 결과(box_detector_node, 깊이 없음)만 봄. victim box 가 sweep_frames 장
        연달아 보이면 팔을 멈추고 깊이 검출(victim_detector)로 정확한 위치. min_hits 가 안 되면 이어서 돌림.
        (best, 마지막 깊이 검출 결과, 실패 이유)"""
        import json
        order = self.scan_order(scan[0])
        lo, hi = order[0], order[-1]
        self.scan_desc = f'joint1 {math.degrees(lo):.0f} ~ {math.degrees(hi):.0f}도 돌리며'
        cls = self.victim_class
        seen = {'run': 0, 'since': 0.0, 'u': None, 'w': None}

        def on_det(msg):
            try:
                d = json.loads(msg.data)
            except ValueError:
                return
            if d.get('stamp', 0.0) < seen['since']:
                return                      # 팔을 멈추기 전(돌던 중) 영상은 버림
            hit = [x for x in d.get('dets', []) if x.get('score', 0.0) >= self.sweep_conf and (
                x.get('class_name') == cls or str(x.get('class_name', '')).endswith('_' + cls))]
            seen['run'] = seen['run'] + 1 if hit else 0
            if hit:
                seen['u'], seen['w'] = hit[0]['center'][0], d.get('width')
        sub = self.create_subscription(String, self.sweep_topic, on_det, 5, callback_group=self.cb)
        best = r = None
        try:
            # 시작 끝으로 (멈춘 채) + 한 번 깊이 검출: 시작 방향 확인 겸 깊이를 미리 켜 둠 (depth_switch 기다림)
            err = self.arm_move([[lo] + scan[1:]])
            if err:
                return None, None, err
            time.sleep(self.scan_settle)
            r, err = self.detect(self.victim_far_cam)
            if err:
                return None, None, err
            best = self.add_dets(dets, r)
            if best and best['hits'] >= self.victim_min_hits:
                return best, r, None
            j1 = lo
            while abs(hi - j1) > math.radians(2.0):
                if self.cancelled:
                    return None, None, '취소됨'
                seen['run'], seen['since'] = 0, self.get_clock().now().nanoseconds * 1e-9
                self.status(f'victim scanning joint1 {math.degrees(j1):.0f} -> {math.degrees(hi):.0f}도 돌리며 찾는 중')
                stopped, err = self.arm_sweep([hi] + scan[1:], lambda: seen['run'] >= self.sweep_frames)
                if err:
                    return None, None, err
                q = self.arm_state()
                j1 = q[0] if q else (self.arm_now[0] if self.arm_now else hi)
                if not stopped:
                    break                   # 끝까지 돌았는데 안 보임
                self.get_logger().info(f'joint1 {math.degrees(j1):.0f}도에서 victim box 보임 (YOLO) -> 멈추고 깊이 검출')
                self.status(f'victim scanning joint1 {math.degrees(j1):.0f}도: 보임, 위치 재는 중')
                time.sleep(self.scan_settle)
                r, err = self.detect(self.victim_far_cam)
                if err:
                    return None, None, err
                best = self.add_dets(dets, r)
                self.status(f'victim scanning joint1 {math.degrees(j1):.0f}도: '
                            + (f"후보 ({best['xy'][0]:.2f}, {best['xy'][1]:.2f}) {best['hits']}번" if best else '깊이로 못 잼'))
                if best and best['hits'] >= self.victim_min_hits:
                    return best, r, None
                # 깊이로 못 잼 (멀거나 가장자리): 조금 지나서 이어서 돌림 (같은 상자에서 바로 다시 멈추지 않게)
                nxt = j1 + math.copysign(math.radians(15.0), hi - lo)
                if (hi - nxt) * (hi - lo) <= 0:
                    break
                err = self.arm_move([[nxt] + scan[1:]])
                if err:
                    return None, None, err
                j1 = nxt
            return best, r, None
        finally:
            self.destroy_subscription(sub)

    def arm_sweep(self, q, stop):
        """q 까지 sweep_speed 로 천천히 (한 궤적). stop() 이 참이 되면 궤적을 취소해 그 자리에 멈춤.
        (멈췄는지, 실패 이유)"""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            return False, f'{self.arm._action_name} 없음 (팔 컨트롤러 안 켜짐?)'
        prev = self.arm_state() or self.arm_now
        t = 0.5 + max(1.0, max(abs(a - b) for a, b in zip(q, prev)) / max(0.05, self.sweep_speed))
        sec = int(t)
        traj = JointTrajectory(joint_names=self.arm_joints)
        traj.points.append(JointTrajectoryPoint(positions=list(q), velocities=[0.0] * len(q),
                                                time_from_start=DurationMsg(sec=sec, nanosec=int((t - sec) * 1e9))))
        f = self.arm.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        if not self.wait(f, 10.0) or not f.result().accepted:
            return False, '팔 궤적 거부됨'
        self.goal_handle = f.result()
        rf = self.goal_handle.get_result_async()
        end = time.time() + t + 15.0
        stopped = False
        while not rf.done() and time.time() < end:
            if self.cancelled:
                break
            if stop():
                stopped = True
                break
            time.sleep(0.03)
        if not rf.done():
            # 취소 = 컨트롤러가 지금 자세를 잡고 멈춤
            self.wait(self.goal_handle.cancel_goal_async(), 3.0)
            self.wait(rf, 3.0)
        self.goal_handle = None
        if self.cancelled:
            return False, '취소됨'
        if not stopped:
            if not rf.done():
                return False, '팔 이동 시간 초과'
            res = rf.result()
            if res.status != GoalStatus.STATUS_SUCCEEDED or res.result.error_code != 0:
                return False, f'팔 이동 실패 (상태 {res.status}, error_code {res.result.error_code})'
            self.arm_now = list(q)
        else:
            time.sleep(0.3)
            self.arm_now = self.arm_state() or self.arm_now
        return stopped, None

    def victim_scan(self):
        """팔 들고 joint1 을 돌려가며 far_camera 로 촬영. (가장 많이 본 상자 묶음, 실패 이유)"""
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        listener = TransformListener(buf, self, spin_thread=False)
        self.arm_now = None
        dets, err = [], None
        try:
            self.status('victim arm up')
            err = self.arm_power(True) or self.arm_move(self.arm_path())
            if err:
                return None, err
            scan = list(self.arm_now)
            if self.sweep and self.count_publishers(self.sweep_topic) > 0:
                best, r, err = self.victim_sweep(scan, dets)
            else:
                if self.sweep:
                    self.get_logger().warn(f'{self.sweep_topic} 없음 (lucoCV box_detector_node 안 뜸?) -> 멈춰 찍기로')
                best, r, err = self.victim_step_scan(scan, dets)
            if err:
                return None, err
            if not best or best['hits'] < self.victim_min_hits:
                return None, f'victim box 못 찾음 ({self.scan_desc})' + (
                    f", 가장 많이 본 곳 {best['hits']}번" if best else '')
            if self.victim_center:
                # 상자를 화면 가운데에 두고 한 번 더 (가장자리에서 본 것보다 위치·면이 정확)
                yaw = self.camera_yaw(buf, self.victim_far_cam)
                if yaw is not None and r.get('cam_xy'):
                    cx, cy = r['cam_xy']
                    e = wrap(math.atan2(best['xy'][1] - cy, best['xy'][0] - cx) - yaw)
                    j1 = max(-3.0, min(3.0, self.arm_now[0] + e))
                    if self.arm_move([[j1] + scan[1:]]) is None:
                        time.sleep(self.scan_settle)
                        r, err = self.detect(self.victim_far_cam)
                        if not err:
                            dets += [d for d in r['dets'] if d['range'] <= self.victim_max_range]
                            best = vg.cluster(dets)[0]
            self.status(f"victim found ({best['xy'][0]:.2f}, {best['xy'][1]:.2f}) {best['hits']}번")
            self.publish_victim(best['face_c'] if best['face_c'] is not None else best['xy'], best['normal'],
                                ns_text=f"victim {best['hits']}")
            w = self.LidarWatch(self, buf, best['xy'])
            try:
                st = w.settle(1.5)
            finally:
                w.close()
            self.lidar_seen = st == 'here'
            self.get_logger().info('라이다로 상자 자리: ' + ('뭔가 있음 -> 이동 중 사라지는지 감시' if self.lidar_seen
                                                          else f'{st} -> 라이다 감시 안 함'))
            return best, None
        finally:
            listener.unregister()
            # 팔 내리기: 올린 경로를 거꾸로 (joint1 은 둘러보기 자세 값으로) -> lifecycle 끄기 (home 으로 접음)
            if self.arm_now is not None:
                path = self.arm_path()
                back = [path[-1]] + path[-2::-1]
                if self.arm_home and len(self.arm_home) == len(self.arm_joints) and not self.arm_lifecycle:
                    back.append(self.arm_home)
                saved, self.cancelled = self.cancelled, False      # 취소돼도 팔은 접음
                e = self.arm_move(back)
                self.cancelled = saved
                if e:
                    self.get_logger().warn(f'팔 내리기: {e}')
            e = self.arm_power(False)
            if e:
                self.get_logger().warn(f'팔 끄기: {e}')

    def publish_victim(self, anchor, normal, goal=None, ns_text=''):
        """RViz: 고른 상자 면(노랑 구), 정면 법선(초록 화살표), 접근 목표(파랑 화살표 = 로봇 정면 방향). None 이면 지움"""
        arr = MarkerArray()
        m = Marker(action=Marker.DELETEALL)
        arr.markers.append(m)
        now = self.get_clock().now().to_msg()

        def mk(i, kind, rgb):
            k = Marker(type=kind, id=i, ns='victim_target')
            k.header.frame_id, k.header.stamp = self.frame, now
            k.color.r, k.color.g, k.color.b, k.color.a = (*rgb, 0.9)
            k.pose.orientation.w = 1.0
            return k
        if anchor is not None:
            a = mk(0, Marker.SPHERE, (1.0, 0.9, 0.0))
            a.pose.position.x, a.pose.position.y, a.pose.position.z = float(anchor[0]), float(anchor[1]), 0.2
            a.scale.x = a.scale.y = a.scale.z = 0.12
            arr.markers.append(a)
            if normal is not None:
                n = mk(1, Marker.ARROW, (0.1, 1.0, 0.1))
                n.points = [Point(x=float(anchor[0]), y=float(anchor[1]), z=0.2),
                            Point(x=float(anchor[0] + 0.5 * normal[0]), y=float(anchor[1] + 0.5 * normal[1]), z=0.2)]
                n.scale.x, n.scale.y, n.scale.z = 0.03, 0.07, 0.1
                arr.markers.append(n)
        if goal is not None:
            front = goal['yaw'] + math.pi          # 로봇 정면(카메라 쪽)
            g = mk(2, Marker.ARROW, (0.2, 0.4, 1.0))
            g.points = [Point(x=goal['x'], y=goal['y'], z=0.05),
                        Point(x=goal['x'] + 0.4 * math.cos(front), y=goal['y'] + 0.4 * math.sin(front), z=0.05)]
            g.scale.x, g.scale.y, g.scale.z = 0.05, 0.1, 0.12
            arr.markers.append(g)
        if ns_text and anchor is not None:
            t = mk(3, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0))
            t.pose.position.x, t.pose.position.y, t.pose.position.z = float(anchor[0]), float(anchor[1]), 0.55
            t.scale.z, t.text = 0.12, ns_text
            arr.markers.append(t)
        self.victim_marker_pub.publish(arr)

    def victim_advance(self, buf, anchor, normal, stop=None):
        """정렬 뒤 상자 쪽(정면 = 카메라 쪽 = base_footprint -x)으로 final_advance 만큼 다가감.
        상자 면에서 로봇 중심까지 final_min_center_dist 보다는 가까이 안 감 (0.25 m 는 상자를 밀었고 0.45 m 는 멂 -> 0.35 m).
        가면서 옆 어긋남(상자 중심선에서 로봇 중심까지)도 고침 (2026-12-21: fine_align 은 위치 5 cm, 돌고 나면 10 cm 까지
        허용이라 상자 중심이 옆으로 벗어날 때가 있었음): 상자 중심선 위 목표점을 향해 살짝 틀어서 직진하고, 끝에 정면으로 다시 돌림.
        Nav2 경로 계획 없이 짧게 끊어 움직임 (fine_align 과 같은 방식)"""
        k = math.hypot(*normal)
        n = (normal[0] / k, normal[1] / k)
        t = (-n[1], n[0])                                                   # 면을 따라 옆 방향
        face_yaw = math.atan2(n[1], n[0])           # 정면(-x)이 상자를 볼 때 base_footprint +x = 상자에서 멀어지는 쪽 = n
        def where(pose):                            # (상자 면에서 로봇 중심까지, 중심선에서 옆으로)
            rx, ry = pose[0] - anchor[0], pose[1] - anchor[1]
            return rx * n[0] + ry * n[1], rx * t[0] + ry * t[1]
        pose = self.robot_pose(buf)
        if pose is None:
            return f'TF {self.frame}->{self.base_frame} 없음'
        d0, e0 = where(pose)
        target = max(d0 - self.final_advance, self.final_min_center) if stop is None else stop     # stop: 면까지 이 거리에서 멈춤
        self.get_logger().info(f'상자 쪽 직진: 면까지 {d0:.2f} m -> {target:.2f} m, 옆 어긋남 {e0 * 100:+.0f} cm'
                               + (' (final_min_center_dist 에서 멈춤)' if target > d0 - self.final_advance else ''))
        eff = [0.8, 0.8]
        end = time.time() + self.align_timeout
        for _ in range(15):
            if self.cancelled:
                return '취소됨'
            pose = self.robot_pose(buf)
            if pose is None:
                return f'TF {self.frame}->{self.base_frame} 없음'
            d, e = where(pose)
            left = d - target
            self.status(f'victim advancing 면까지 {d:.2f} m (남은 {left * 100:.0f} cm, 옆 {e * 100:+.0f} cm)')
            if time.time() > end:
                break
            if left < 0.03:     # 상자 쪽: 3 cm 모자란 건 그대로 (넘치는 것보다 나음). 옆은 더 못 고침
                break
            # 가는 방향: 지금 위치 -> 중심선 위 목표점 (옆 어긋남이 작으면 그냥 정면 그대로)
            # 틀어 가는 각도는 25도까지 (상자 가까이서 크게 돌면 모서리가 상자를 침. 남은 건 못 고침)
            off = math.atan2(e, left) if abs(e) > self.final_lateral_tol else 0.0   # 뒤(-x)로 가므로 +off = 옆 -e 쪽
            off = max(-math.radians(25.0), min(math.radians(25.0), off))
            turn = wrap(face_yaw + off - pose[2])
            if abs(turn) > math.radians(3.0):
                eff[1] = self.move(buf, 1, turn, pose, eff[1])
                continue
            dist = left / math.cos(off)
            # 상자 쪽이라 넘치지 않게: 한 번에 남은 거리의 80 %, 최대 20 cm 씩 (끝 5 cm 는 그대로)
            step = dist if dist < 0.05 else min(0.8 * dist, 0.2)
            eff[0] = self.move(buf, 0, -step, pose, eff[0])       # -x = 정면(카메라 쪽) = 상자 쪽
        # 마지막: 다시 상자 정면으로
        for _ in range(6):
            if self.cancelled:
                return '취소됨'
            pose = self.robot_pose(buf)
            if pose is None:
                break
            yaw_err = wrap(face_yaw - pose[2])
            if abs(yaw_err) <= self.align_yaw_tol or time.time() > end + 10.0:
                break
            eff[1] = self.move(buf, 1, yaw_err, pose, eff[1])
        self.cmd(0.0, 0.0)
        pose = self.robot_pose(buf)
        if pose is not None:
            d, e = where(pose)
            self.get_logger().info(f'상자 쪽 직진 끝: 면까지 {d:.2f} m ({(d0 - d) * 100:.0f} cm 전진), '
                                   f'옆 어긋남 {e0 * 100:+.0f} -> {e * 100:+.0f} cm, '
                                   f'방향 오차 {math.degrees(wrap(face_yaw - pose[2])):+.1f}도')
        return None

    def costmap_obstacles(self, timeout=8.0):
        """side_costmap (OccupancyGrid) 의 치명 칸(100) 가운데 map 좌표 (N, 2) 또는 None (안 옴).
        받는 즉시 넘어감. 2026-12-23: 3 초 안에 못 받아 면 고르기를 건너뛴 적이 있어 8 초로"""
        import numpy as np
        from nav_msgs.msg import OccupancyGrid
        got = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.create_subscription(OccupancyGrid, self.side_costmap, got.append, qos, callback_group=self.cb)
        try:
            end = time.time() + timeout
            while not got and time.time() < end and not self.cancelled:
                time.sleep(0.05)
        finally:
            self.destroy_subscription(sub)
        if not got:
            return None
        m = got[-1]
        if m.header.frame_id and m.header.frame_id != self.frame:
            self.get_logger().warn(f'{self.side_costmap} frame {m.header.frame_id} != {self.frame} -> 면 고르기 안 함')
            return None
        info = m.info
        grid = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width)
        r, c = np.nonzero(grid >= 100)
        q = info.origin.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = (c + 0.5) * info.resolution, (r + 0.5) * info.resolution
        co, so = math.cos(oyaw), math.sin(oyaw)
        return np.stack([info.origin.position.x + co * lx - so * ly, info.origin.position.y + so * lx + co * ly], axis=1)

    SIDE_NAMES = ['본 면', '왼쪽 면', '뒷면', '오른쪽 면']
    SIDE_FAIL = 'victim box 앞 이동 실패'        # 이 말로 시작하면 다시 찾기 대상 (victim_reach)
    LOST = 'victim box 가 그 자리에 없음'

    def victim_pick_side(self, box, buf, tried):
        """접근할 면 번호 (box_faces) 또는 None (더 가 볼 면 없음). 2026-12-23 사용자.
        global costmap 치명 칸과 접근 길(standoff -> final_min_center_dist 까지 로봇 외곽이 쓸고 가는 사각형) 사이 여유로 판단.
        처음: 본 면이 좁으면 빈 면 (choose_face). 실패한 뒤 (tried): 그때의 costmap 으로 다시 재서 남은 면 중에서 (next_face).
        다 막혀 보이면 바로 포기하지 않고 side_wait 초까지 다시 잼 (상자를 옮긴 사람, 지나간 로봇 자국은 STVL 5 초 뒤 사라짐).
        그래도 막혔으면: 처음이면 그나마 나은 면으로 가 보고, 실패한 뒤면 None"""
        import numpy as np
        faces = vg.box_faces(box)
        end = time.time() + self.side_wait
        waited = False
        while True:
            obst = self.costmap_obstacles()
            if self.cancelled:
                return None
            pose = self.robot_pose(buf)
            xy = None if pose is None else pose[:2]
            if obst is None:
                self.get_logger().warn(f'{self.side_costmap} 안 옴 -> 주변 장애물 확인 안 함')
                return vg.next_face(None, faces, tried, 0.0, 0.0, self.victim_standoff, xy) if tried else 0
            # 상자 근처만 (접근 길 + 여유), 상자 자신은 뺌
            reach = max(box['half']) + self.victim_standoff + 1.0
            obst = vg.strip_box(obst[np.linalg.norm(obst - box['c'], axis=1) < reach], box, self.side_box_margin)
            k, clear = vg.choose_face(obst, box, self.victim_standoff, self.final_min_center, self.side_footprint,
                                      self.side_clearance, self.side_box_margin, xy)
            nk = vg.next_face(clear, faces, tried, self.side_clearance, self.side_min_clearance,
                              self.victim_standoff, xy)
            if tried:
                k = nk
            if nk is not None or time.time() >= end:
                break
            if not waited:
                waited = True
                self.get_logger().warn(f'네 면이 다 막혀 보임 -> {self.side_wait:.0f}초까지 기다리며 다시 봄')
                self.status('victim waiting 상자 주변이 비기를')
            time.sleep(1.0)

        def show(i, c):
            if math.isinf(c):
                t = '열림'
            else:
                q = vg.approach_blocker(obst, *faces[i], self.victim_standoff, self.final_min_center, self.side_footprint)
                t = f'{c:.2f} m' + (f' (장애물 {q[0]:.2f}, {q[1]:.2f})' if c < self.side_clearance else '')
            return f'{self.SIDE_NAMES[i]} {t}' + (' (실패함)' if i in tried else '')
        hw, hd = box['half']
        self.get_logger().info(f'접근 면 여유 (상자 {2 * hw:.2f} x {2 * hd:.2f} m, 기준 {self.side_clearance} m): '
                               + ', '.join(show(i, c) for i, c in enumerate(clear))
                               + f" -> {'갈 만한 면 없음' if k is None else self.SIDE_NAMES[k]}")
        return k

    def victim_goal(self, anchor, normal):
        x, y, front = vg.approach_goal(anchor, normal, self.victim_standoff)
        return {'name': 'victim', 'x': x, 'y': y, 'yaw': wrap(front + math.pi), 'precise': True}   # Nav2 = 라이다 쪽

    def victim_approach(self, target):
        """상자 앞 정렬. 한 면에서 막히거나 오래 걸리면 (victim_try_side) 다른 면으로, side_max_tries 면까지"""
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        listener = TransformListener(buf, self, spin_thread=False)
        try:
            box = vg.box_from_group(target, self.side_box_depth) if self.side_check else None
            if box is None:         # 면을 못 봤거나 side_check false: 본 쪽(없으면 지금 로봇 쪽)으로 한 번만
                anchor = target['face_c'] if target['face_c'] is not None else target['xy']
                normal = target['normal']
                if normal is None:
                    pose = self.robot_pose(buf)
                    if pose is None:
                        return f'TF {self.frame}->{self.base_frame} 없음'
                    normal = (pose[0] - anchor[0], pose[1] - anchor[1])
                return self.victim_try_side(buf, anchor, normal)
            tried, why = [], []
            while len(tried) < self.side_max_tries:
                k = self.victim_pick_side(box, buf, tried)
                if self.cancelled:
                    return '취소됨'
                if k is None:
                    break
                if k or tried:
                    self.status(f'victim side: {self.SIDE_NAMES[k]} 로')
                err = self.victim_try_side(buf, *vg.box_faces(box)[k])
                if err is None or self.cancelled or not err.startswith(self.SIDE_FAIL):
                    return err
                self.get_logger().warn(f'{self.SIDE_NAMES[k]}: {err}')
                tried.append(k)
                why.append(self.SIDE_NAMES[k])
            return f"{self.SIDE_FAIL} (가 본 면: {', '.join(why)})"
        finally:
            listener.unregister()

    def side_watch(self, buf):
        """이동의 abort 함수. 움직이고 있으면 기다리고, side_stuck_time 초 동안 제자리 (15 cm, 25 도 안) 거나
        전체 side_timeout 초를 넘으면 True (한 번 True 면 계속). 이유는 .why
        (2026-12-23: 상자 앞 20 초 제한이 짧아 0.9 m 씩 빈 면도 버렸음)"""
        t0 = time.time()
        ref = [None, t0]

        def watch():
            if watch.why:
                return True
            now = time.time()
            try:
                t = buf.lookup_transform(self.frame, self.base_frame, rclpy.time.Time()).transform
                q = t.rotation
                p = (t.translation.x, t.translation.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            except Exception:
                p = None
            if p is not None and (ref[0] is None or math.dist(p[:2], ref[0][:2]) > 0.15
                                  or abs(wrap(p[2] - ref[0][2])) > math.radians(25.0)):
                ref[0], ref[1] = p, now
            if now - ref[1] > self.side_stuck_time:
                watch.why = f'{self.side_stuck_time:.0f}초 동안 못 움직임'
            elif now - t0 > self.side_timeout:
                watch.why = f'{self.side_timeout:.0f}초 안에 못 감'
            return bool(watch.why)
        watch.why = ''
        return watch

    def side_misaligned(self, buf, g):
        """정렬 뒤에도 목표에서 많이 벗어나 있으면 이유, 아니면 '' (fine_align 은 못 맞춰도 None 을 돌려줌)"""
        pose = self.robot_pose(buf)
        if pose is None:
            return ''
        d, a = math.hypot(g['x'] - pose[0], g['y'] - pose[1]), abs(wrap(g['yaw'] - pose[2]))
        if d <= self.side_align_xy and a <= self.side_align_yaw:
            return ''
        return f'정렬 안 됨: {d * 100:.0f} cm, {math.degrees(a):.0f}도 남음'

    def victim_try_side(self, buf, anchor, normal):
        """한 면으로 접근 + 정렬 + 직진. 성공 None. 이 면에서 안 되면 SIDE_FAIL 로 시작하는 이유"""
        if not self.lidar_seen:
            return self._victim_try_side(buf, anchor, normal, None)
        w = self.LidarWatch(self, buf, self.victim_xy)
        try:
            return self._victim_try_side(buf, anchor, normal, w)
        finally:
            w.close()

    def _victim_try_side(self, buf, anchor, normal, lidar):
        g = self.victim_goal(anchor, normal)
        self.publish_victim(anchor, normal, g, 'far')
        self.status(f"victim approaching ({g['x']:.2f}, {g['y']:.2f})")
        empty = f'{self.LOST} (라이다: 상자 자리가 비었음)'
        if lidar is not None and lidar.settle(1.0 + self.lidar_gone_time) == 'gone':      # 팔 내리는 사이 옮겨졌는지
            return empty
        watch = self.side_watch(buf)
        stop = watch if lidar is None else lambda: lidar.gone or watch()
        if self.side_controller:        # RPP 로 끝까지. 마지막 25 cm / 17 도는 fine_align
            err = self.nav_to(g, stop, controller=self.side_controller)
            self.ctrl_pub.publish(String(data='FollowPath'))        # RViz 등에서 바로 보내는 목표에 안 남게
        else:
            err = self.go(g, abort=stop)
        if self.cancelled:
            return '취소됨'
        if lidar is not None and lidar.gone:
            self.cmd(0.0, 0.0)
            return empty
        if err:
            self.cmd(0.0, 0.0)
            return f'{self.SIDE_FAIL} ({watch.why or err})'
        # 도착하자마자 한 번: 다른 곳에 보이면 정렬할 것 없이 바로 그리로 (안 보이는 건 아직 정면이 아닐 수 있어 무시)
        kind, seen = self.victim_look(anchor, 1)
        if kind == 'moved':
            self.victim_new = seen
            return f'{self.LOST} (다른 곳에 보임)'
        if self.fine_align(g):
            return '취소됨'
        bad = self.side_misaligned(buf, g)
        if bad:
            return f'{self.SIDE_FAIL} ({bad})'
        # 가까이서 near_camera 로 다시 보고 정면 맞추기. 첫 번째는 상자가 정말 있는지 확인도 겸함
        for k in range(max(1, self.victim_refine)):
            kind, seen = self.victim_look(anchor)
            if self.cancelled:
                return '취소됨'
            if kind != 'near':
                if k:                   # 한 번 봤으니 있는 건 확실함
                    self.get_logger().warn(f'{self.victim_near_cam} 카메라로 다시 못 봄 -> 앞서 본 위치로 끝')
                    break
                why = {'moved': '다른 곳에 보임', 'gone': f'{self.victim_near_cam} 카메라로 {self.look_tries}번 봐도 없음'}.get(
                    kind, f'{self.victim_near_cam} 카메라로 확인 못 함: {seen}')
                if kind != 'moved' and self.victim_sure:
                    self.get_logger().warn(f'{why}. 방금 팔 카메라로 같은 자리에서 봤으므로 그 위치로 진행')
                    break
                if kind != 'moved' and self.mid_check > 0.0 and self.final_advance > 0.0:
                    # standoff 0.7 m 에선 상자 아래쪽만 화면에 걸려 놓칠 때가 있음 -> 조금 다가가서 (mid_check_dist) 다시 봄
                    self.get_logger().warn(f'{why} -> {self.mid_check} m 까지 다가가서 다시 확인')
                    break
                self.victim_new = seen if kind == 'moved' else None
                return f'{self.LOST} ({why})'
            if seen['normal'] is None:
                if math.dist(seen['xy'], anchor) > self.moved_dist:
                    self.victim_new = seen
                    return f"{self.LOST} ({math.dist(seen['xy'], anchor) * 100:.0f} cm 옮겨짐)"
                self.get_logger().warn(f'{self.victim_near_cam} 카메라에 상자는 있는데 면이 안 보임 -> 먼 추정으로 끝')
                break
            if self.victim_refine < 1:
                break
            anchor, normal = seen['face_c'], seen['normal']
            g2 = self.victim_goal(anchor, normal)
            dxy = math.hypot(g2['x'] - g['x'], g2['y'] - g['y'])
            if dxy > self.moved_dist:   # 정밀 정렬(장애물 안 봄)로 가기엔 멂 -> Nav2 로 다시
                self.victim_new = seen
                return f'{self.LOST} (접근 지점이 {dxy * 100:.0f} cm 바뀜)'
            dyaw = abs(wrap(g2['yaw'] - g['yaw']))
            self.get_logger().info(f'다시 본 정면: 목표 {dxy * 100:.0f} cm, {math.degrees(dyaw):.1f}도 바뀜')
            g = g2
            self.publish_victim(anchor, normal, g, f'near {k + 1}')
            if self.fine_align(g):
                return '취소됨'
            bad = self.side_misaligned(buf, g)
            if bad:
                return f'{self.SIDE_FAIL} ({bad})'
            if dxy < self.victim_done_xy and dyaw < self.victim_done_yaw:
                break
        if self.final_advance > 0.0:
            err = self.victim_mid_check(buf, anchor, normal) or self.victim_advance(buf, anchor, normal, self.final_stop)
            if err:
                return err
            # 다 붙은 뒤: 헤드 카메라는 너무 가까워 못 봄 -> 라이다로 비었는지만
            if lidar is not None and lidar.settle(0.5 + self.lidar_gone_time) == 'gone':
                return empty
        self.status(f"victim aligned ({anchor[0]:.2f}, {anchor[1]:.2f})")
        return None

    def victim_mid_check(self, buf, anchor, normal):
        """직진 도중 mid_check_dist 에서 멈춰 상자가 아직 그 자리인지 확인. 있으면 None, 없으면 LOST.
        끝까지 갈 거리(final_stop)는 직진 시작 위치에서 정함 (둘로 나눠 가도 더 들어가지 않게)"""
        self.final_stop = None
        pose = self.robot_pose(buf)
        if pose is None or self.mid_check <= 0.0:
            return None
        k = math.hypot(*normal)
        d0 = ((pose[0] - anchor[0]) * normal[0] + (pose[1] - anchor[1]) * normal[1]) / k
        self.final_stop = max(d0 - self.final_advance, self.final_min_center)
        if not self.final_stop < self.mid_check:
            return None
        if d0 > self.mid_check + 0.03:
            err = self.victim_advance(buf, anchor, normal, self.mid_check)
            if err:
                return err
        self.status('victim checking 상자가 아직 있는지')
        kind, seen = self.victim_look(anchor)
        if self.cancelled:
            return '취소됨'
        if kind == 'near':
            c = seen['face_c'] if seen['face_c'] is not None else seen['xy']
            far = math.dist(c, anchor) if seen['face_c'] is not None else 0.0
            if far <= self.mid_moved:
                self.get_logger().info(f'직진 중 확인: 상자 그대로 있음 ({far * 100:.0f} cm 차이)')
                return None
            self.victim_new = seen
            return f'{self.LOST} (직진 중 {far * 100:.0f} cm 옮겨짐)'
        if kind == 'moved':
            self.victim_new = seen
            return f'{self.LOST} (직진 중 다른 곳에 보임)'
        why = f'{self.look_tries}번 봐도 없음' if kind == 'gone' else f'확인 못 함: {seen}'
        if self.victim_sure:
            self.get_logger().warn(f'직진 중 {why}. 방금 팔 카메라로 같은 자리에서 봤으므로 그대로 진행')
            return None
        return f'{self.LOST} (직진 중 {self.victim_near_cam} 카메라로 {why})'

    def goto_loop(self):
        """GOTO: 목표를 기다렸다가 이동. 이동 중 새 목표가 오면 바꿈. 성공하면 None"""
        end = time.time() + self.stack_idle_stop
        shown_ready = False
        tries = 0
        while True:
            if self.cancelled:
                return '취소됨'
            if self.stack_error():
                return self.stack_error()
            with self.lock:
                g, seq = self.goto_pose, self.goto_seq
            if g is None:
                if not shown_ready:
                    self.status('ready')
                    shown_ready = True
                if time.time() > end:
                    return f'{self.stack_idle_stop:.0f}초 동안 목표 입력 없음'
                time.sleep(0.1)
                continue
            self.status(f"navigating ({g['x']:.2f}, {g['y']:.2f})" + (f' (재시도 {tries})' if tries else ''))
            err = self.go(g, abort=lambda: self.goto_seq != seq)
            if self.goto_seq != seq:            # 새 목표 -> 그쪽으로
                tries = 0
                continue
            if err is None:
                if g.get('precise') and self.align:
                    return self.fine_align(g)
                return None
            if self.cancelled:
                return '취소됨'
            tries += 1
            if tries > self.retries:
                return f'도착 실패 ({err})'
            self.get_logger().warn(f'GOTO: {err} -> 다시')
            time.sleep(3.0)

    # ---- GOSTART 정밀 정렬 ----
    def cmd(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.base_frame
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.align_pub.publish(m)

    def pulse(self, v, w, dur):
        """dur 초 동안 (v, w) 를 보내고 align_settle 초 동안 0 (drive_guard 입력이 끊기지 않게 20 Hz)"""
        end = time.time() + dur
        while time.time() < end and not self.cancelled:
            self.cmd(v, w)
            time.sleep(0.05)
        end = time.time() + self.align_settle
        while time.time() < end:
            self.cmd(0.0, 0.0)
            time.sleep(0.05)

    def robot_pose(self, buf, n=6):
        """map 에서 base_footprint (x, y, yaw). n 번 읽어 평균 (위치추정 떨림 줄임). 못 읽으면 None"""
        sx = sy = sc = ss = 0.0
        k = 0
        for _ in range(n * 5):
            try:
                t = buf.lookup_transform(self.frame, self.base_frame, rclpy.time.Time())
            except Exception:
                time.sleep(0.05)
                continue
            q, p = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            sx, sy, sc, ss, k = sx + p.x, sy + p.y, sc + math.cos(yaw), ss + math.sin(yaw), k + 1
            if k >= n:
                break
            time.sleep(0.04)
        return None if k == 0 else (sx / k, sy / k, math.atan2(ss, sc))

    def fine_align(self, g):
        """Nav2 도착 뒤 g 에 더 가깝게. 위치 먼저(돌아서 짧게 직진), 그다음 방향. 취소면 '취소됨', 아니면 None"""
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        listener = TransformListener(buf, self, spin_thread=False)
        try:
            return self._fine_align(g, buf)
        finally:
            self.cmd(0.0, 0.0)
            listener.unregister()

    def _fine_align(self, g, buf):
        self.pulse(0.0, 0.0, 0.0)
        time.sleep(0.6)                 # Nav2 velocity_smoother 가 0 으로 내려가고 조용해질 때까지 + TF 받기
        eff = [0.8, 0.8]                # 실제로 움직인 양 / 모델 (직진, 회전). 매번 고침
        xy_done = False
        end = time.time() + self.align_timeout
        while True:
            if self.cancelled:
                return '취소됨'
            pose = self.robot_pose(buf)
            if pose is None:
                self.get_logger().warn(f'정밀 정렬 안 함: TF {self.frame}->{self.base_frame} 없음')
                return None
            x, y, yaw = pose
            dx, dy = g['x'] - x, g['y'] - y
            dist, yaw_err = math.hypot(dx, dy), wrap(g['yaw'] - yaw)
            last = f'{dist * 100:.0f} cm, {math.degrees(yaw_err):+.1f}도'
            if dist > self.align_max_dist:
                self.get_logger().warn(f'정밀 정렬 안 함: 목표에서 {dist:.2f} m (align_max_dist {self.align_max_dist})')
                return None
            # 회전하면서 위치가 조금 밀리는 건 허용 (한 번 맞춘 뒤엔 2 배까지)
            xy_done = dist <= (2.0 if xy_done else 1.0) * self.align_xy_tol
            if xy_done:
                if abs(yaw_err) <= self.align_yaw_tol:
                    self.get_logger().info(f'정밀 정렬 끝: 남은 오차 {last}')
                    return None
            if time.time() > end:
                self.get_logger().warn(f'정밀 정렬 {self.align_timeout:.0f}초 안에 못 맞춤: 남은 오차 {last}')
                return None
            self.status(f"navigating ({g['x']:.2f}, {g['y']:.2f}) 정렬 {last}")
            if not xy_done:
                # 앞(라이다 쪽)이든 뒤든 덜 돌아도 되는 쪽으로 직진
                bearing = math.atan2(dy, dx)
                e_f, e_b = wrap(bearing - yaw), wrap(bearing + math.pi - yaw)
                turn, sign = (e_f, 1.0) if abs(e_f) <= abs(e_b) else (e_b, -1.0)
                if abs(turn) > self.align_heading_tol:
                    eff[1] = self.move(buf, 1, turn, pose, eff[1])
                else:
                    eff[0] = self.move(buf, 0, sign * dist * math.cos(turn), pose, eff[0])
            else:
                eff[1] = self.move(buf, 1, yaw_err, pose, eff[1])

    @staticmethod
    def pulse_amount(T, a, d, P):
        """T 초 동안 속도 P 를 명령했을 때 움직이는 양 (가속 a 로 올렸다 내림, 속도 d 아래는 안 움직임)"""
        p = min(a * T, P)
        if p <= d:
            return 0.0
        return (p * p - d * d) / a + P * max(0.0, T - P / a)

    @staticmethod
    def pulse_time(amount, a, d, P):
        """pulse_amount 의 역함수"""
        full = (P * P - d * d) / a
        if amount >= full:
            return P / a + (amount - full) / P
        return math.sqrt(amount * a + d * d) / a

    def move(self, buf, i, amount, pose0, eff):
        """i = 0 직진(m), 1 회전(rad). eff = 실제/모델 (매번 고쳐서 돌려줌)"""
        P = self.align_ang if i else self.align_lin
        a, d = self.align_acc[i], self.align_dead[i]
        T = min(3.0, self.pulse_time(abs(amount) / eff, a, d, P))
        speed = math.copysign(P, amount)
        self.pulse(0.0 if i else speed, speed if i else 0.0, T)
        pose = self.robot_pose(buf)
        model = self.pulse_amount(T, a, d, P)
        if pose is None or model < 1e-3:
            return eff
        x0, y0, yaw0 = pose0
        if i:
            moved = wrap(pose[2] - yaw0)
        else:
            moved = (pose[0] - x0) * math.cos(yaw0) + (pose[1] - y0) * math.sin(yaw0)
        r = math.copysign(1.0, amount) * moved / model
        return min(2.0, max(0.2, 0.5 * eff + 0.5 * r))

    def run_goto(self):
        self.prefix = 'goto '
        try:
            self.status('localizing')
            self.start_stack()
            self.stack_idle_since = None
            err = self.precheck()
            if err is None:
                err = self.goto_loop()
            self.stop_stack('GOTO 도착' if err is None else 'GOTO 실패/취소')
            if err:
                self.status(f'failed: {err}', warn=True)
            else:
                self.status('succeeded')
        finally:
            self.prefix = ''

    def run_steps(self, names):
        run = list(names)
        if self.stack_cmd and 'PRECHECK' not in run and not self.stack_running():
            # 스택이 꺼져 있는데 NAV_TO_ZONE 만 누름 -> PRECHECK(켜기 + 위치추정 + Nav2 준비)부터 (2026-12-16 GUI 단계 버튼)
            self.get_logger().info('Nav2 가 꺼져 있음 -> PRECHECK 부터')
            run = ['PRECHECK'] + run
        if 'PRECHECK' in run:
            self.status('localizing')   # GUI 가 이 상태부터 라이다 점을 받음. 스택이 뜨는 몇 초도 위치추정으로 봄
            self.start_stack()
        self.stack_idle_since = None
        err = None
        for name in run:
            err = '취소됨' if self.cancelled else self.step_funcs[name]()
            if err:
                break
        # PRECHECK 만 성공했으면 곧 NAV_TO_ZONE 이 올 테니 켜 둠. 그 밖에는 끝났으니 끔
        if err is None and names == ['PRECHECK']:
            self.stack_idle_since = time.time()
        else:
            self.stop_stack('미션 끝' if err is None else '미션 실패/취소')
        if err:
            return self.status(f'failed: {err}', warn=True)
        self.status('succeeded' if len(names) == len(self.steps) else f'succeeded {names[0]}')

    def run(self):
        if not self.wait_start:
            return self.run_steps(list(self.steps))
        self.status('waiting_start')
        while rclpy.ok():
            if self.request == ['GOTO']:
                self.run_goto()
                self.request = None
            elif self.request is not None:
                self.run_steps(self.request)    # 마지막 상태(succeeded / failed)는 다음 출발까지 그대로 둠
                self.request = None
            elif self.stack_idle_since is not None and time.time() - self.stack_idle_since > self.stack_idle_stop:
                self.stop_stack(f'PRECHECK 뒤 {self.stack_idle_stop:.0f}초 동안 다음 요청 없음')
            elif self.cancelled and self.stack_idle_since is not None:
                self.stop_stack('취소')
            time.sleep(0.1)


def main():
    rclpy.init()
    node = Mission()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
        while rclpy.ok():           # 마지막 상태를 계속 보여 주도록 살아 있음 (task planner 가 읽음)
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_stack('미션 노드 종료')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
