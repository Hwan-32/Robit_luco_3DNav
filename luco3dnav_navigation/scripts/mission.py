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
5. stack_cmd 가 있으면 (bringup_luco 기본, nav_on_demand:=true) FAST-LIO + Nav2 를
   출발할 때 이 명령으로 띄우고 끝나면 끔 (2026-12-16, 대기 중 CPU 60% 절약). 센서 드라이버와 front_drive 는 bringup 이 늘 켬.
   localizer + global_localize 는 mission.launch.py 가 늘 켜 둠 (2026-12-18). FAST-LIO 가 끊기면 둘 다 위치를 버리고
   다시 켜지면 처음부터 찾음 -> 끈 뒤 다시 켤 때 STACK_RESTART_GAP 초를 기다려 예전 위치를 '찾음'으로 보지 않게.
   PRECHECK 만 성공했으면 NAV_TO_ZONE 을 위해 켜 둠 (stack_idle_stop 초 동안 다음 요청이 없으면 끔).
   Nav2 가 이미 떠 있으면(따로 띄운 경우) 그걸 쓰고 끄지 않음.

6. GOTO (GUI 지도에서 찍은 곳으로, 미션 목록과 별개. wait_start:=true 일 때만):
   /mission/goto/start (Trigger) -> 위치추정 + Nav2 켜고 준비되면 상태 goto ready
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
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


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


# 스택을 끈 뒤 다시 켜기까지 최소 간격 [s]. localizer lio_timeout(1 s), global_localize lio_timeout(2 s) 보다 길게
STACK_RESTART_GAP = 3.0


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
        self.stack = None               # 이 노드가 띄운 위치추정 + Nav2 (subprocess.Popen)
        self.stack_idle_since = None
        self.stack_stopped = 0.0        # 마지막으로 스택을 끈 시각 (time.time())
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
        for k, default in (('controller', 'rpp'), ('planner', 'smac2d')):
            v = dp(k, default).value
            if v not in self.choices[k]:
                self.get_logger().warn(f'{k}:={v} 없음 -> {default} (고를 수 있는 것: {self.choices[k]})')
                v = default
            self.nav_config[k] = v
        self.stack_config = None        # 지금 떠 있는 (이 노드가 띄운) 스택의 nav_config
        self.align_pub = self.create_publisher(
            TwistStamped, dp('align_cmd_topic', '/cmd_vel_smoothed').value, 10)

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/mission/status', latched)
        self.config_pub = self.create_publisher(String, '/mission/nav_config', latched)
        for k in ('controller', 'planner'):
            self.create_subscription(String, f'/mission/{k}', lambda m, k=k: self.on_config(k, m.data), 1,
                                     callback_group=cb)
        self.steps = {'PRECHECK': self.precheck, 'NAV_TO_ZONE': self.nav_to_zone}    # 실행 순서대로
        self.request = None             # 실행할(실행 중인) 단계 이름 목록
        self.lock = threading.Lock()
        self.cancelled = False
        self.goal_handle = None
        self.prefix = ''                # 상태 앞에 붙는 말 (GOTO 중 'goto ')
        self.goto_pose = None           # GOTO 목표 {'x', 'y', 'yaw'(Nav2 = 라이다 쪽)}
        self.goto_seq = 0               # 새 목표가 올 때마다 +1 (이동 중 목표 바꾸기)
        if self.wait_start:
            self.add_start('/mission/start', list(self.steps), cb)
            for name in self.steps:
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
        names = ', '.join(f"{g['name']}({g['x']:.2f}, {g['y']:.2f}, {math.degrees(g['yaw']):.0f}도)"
                          for g in self.goals)
        self.get_logger().info(f'목표 {len(self.goals)}개 ({self.goals_file}): {names}')
        self.publish_config()

    # ---- 위치추정 + Nav2 를 미션 때만 ----
    def stack_running(self):
        return self.stack is not None and self.stack.poll() is None

    def stack_error(self):
        """이 노드가 띄운 스택이 혼자 끝나 버렸으면 그 이유"""
        if self.stack is not None and self.stack.poll() is not None:
            return f'위치추정 + Nav2 launch 가 끝나 버림 (코드 {self.stack.returncode}, 위 로그 확인)'
        return None

    def start_stack(self):
        if not self.stack_cmd or self.stack_running():
            return
        self.stack = None
        if any(n == 'bt_navigator' for n, _ in self.get_node_names_and_namespaces()):
            self.get_logger().info('Nav2 가 이미 떠 있음 -> 그걸 씀 (이 노드가 끄지 않음, '
                                   f'컨트롤러/플래너 선택 {self.config_str()} 은 적용 안 됨)')
            return
        gap = STACK_RESTART_GAP - (time.time() - self.stack_stopped)
        if gap > 0:     # 늘 켜 둔 localizer 가 FAST-LIO 끊김을 알아채고 위치를 버릴 때까지
            time.sleep(gap)
        cmd = self.stack_cmd + [f'{k}:={v}' for k, v in self.nav_config.items()]
        self.get_logger().info('위치추정 + Nav2 켬: ' + ' '.join(cmd))

        def child_setup():
            # 미션 노드가 어떻게 죽든(SIGKILL 포함) launch 도 SIGINT 를 받아 같이 끝남 (PR_SET_PDEATHSIG = 1)
            ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGINT)
        self.stack = subprocess.Popen(cmd, start_new_session=True, preexec_fn=child_setup)
        self.stack_config = dict(self.nav_config)

    def stop_stack(self, why=''):
        p, self.stack, self.stack_idle_since = self.stack, None, None
        if p is None or p.poll() is not None:
            return
        self.get_logger().info(f'위치추정 + Nav2 끔{" (" + why + ")" if why else ""}')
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
        self.stack_stopped = time.time()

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

    def nav_to(self, g, abort=None, near=None):
        """Nav2 /navigate_to_pose. near 리스트를 주면 남은 경로가 approach_dist 안일 때 멈추고 near 에 표시"""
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
            self.get_logger().info('위치추정 + Nav2 가 꺼져 있음 -> PRECHECK 부터')
            run = ['PRECHECK'] + run
        if 'PRECHECK' in run:
            self.status('localizing')   # GUI 가 이 상태부터 라이다 점을 받음. 스택이 뜨는 몇 초도 위치추정으로 봄
            self.start_stack()
        self.stack_idle_since = None
        err = None
        for name in run:
            err = '취소됨' if self.cancelled else self.steps[name]()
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
