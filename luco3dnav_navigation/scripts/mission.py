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
5. stack_cmd 가 있으면 (bringup_luco 기본, nav_on_demand:=true) 위치추정 + Nav2 (FAST-LIO, localizer, Nav2) 를
   출발할 때 이 명령으로 띄우고 끝나면 끔 (2026-12-16, 대기 중 CPU 60% 절약). 센서 드라이버와 front_drive 는 bringup 이 늘 켬.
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
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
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
    return {'name': 'start', 'x': float(s['x']), 'y': float(s['y']), 'yaw': math.radians(float(s['yaw_deg']))}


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

        cb = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(
            String, '/mission/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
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
        self.nav_active = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active', callback_group=cb)
        self.nav_manage = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes',
                                             callback_group=cb)
        names = ', '.join(f"{g['name']}({g['x']:.2f}, {g['y']:.2f}, {math.degrees(g['yaw']):.0f}도)"
                          for g in self.goals)
        self.get_logger().info(f'목표 {len(self.goals)}개 ({self.goals_file}): {names}')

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
            self.get_logger().info('Nav2 가 이미 떠 있음 -> 그걸 씀 (이 노드가 끄지 않음)')
            return
        self.get_logger().info('위치추정 + Nav2 켬: ' + ' '.join(self.stack_cmd))

        def child_setup():
            # 미션 노드가 어떻게 죽든(SIGKILL 포함) launch 도 SIGINT 를 받아 같이 끝남 (PR_SET_PDEATHSIG = 1)
            ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGINT)
        self.stack = subprocess.Popen(self.stack_cmd, start_new_session=True, preexec_fn=child_setup)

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

    def go(self, g, abort=None):
        """abort: 주행 중 계속 부르는 함수. True 를 돌려주면 목표를 취소 (GOTO 목표 바꾸기)"""
        msg = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = g['x'], g['y']
        p.pose.orientation.z, p.pose.orientation.w = math.sin(g['yaw'] / 2), math.cos(g['yaw'] / 2)
        msg.pose = p
        f = self.nav.send_goal_async(msg)
        if not self.wait(f, 10.0) or not f.result().accepted:
            return '목표 거부됨'
        self.goal_handle = f.result()
        rf = self.goal_handle.get_result_async()
        while not rf.done():
            if abort is not None and abort():
                self.goal_handle.cancel_goal_async()
                abort = None
            time.sleep(0.1)
        self.goal_handle = None
        st = rf.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            return None
        return {GoalStatus.STATUS_CANCELED: '취소됨', GoalStatus.STATUS_ABORTED: 'Nav2 실패(aborted)'}.get(
            st, f'상태 {st}')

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
                return None
            if self.cancelled:
                return '취소됨'
            tries += 1
            if tries > self.retries:
                return f'도착 실패 ({err})'
            self.get_logger().warn(f'GOTO: {err} -> 다시')
            time.sleep(3.0)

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
