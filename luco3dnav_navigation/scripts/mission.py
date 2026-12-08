#!/usr/bin/env python3
"""미션 실행: 위치추정이 끝나길 기다렸다가 미리 정해 둔 목표 지점들로 차례로 이동.

  mission.launch.py 가 띄움. 따로:  ros2 run luco3dnav_navigation mission.py --ros-args -p goals_file:=<yaml>

1. (wait_start:=true 면) /mission/start (std_srvs/Trigger) 호출을 기다림. 기본은 켜자마자 시작.
2. /localizer/relocalize_check 가 valid 가 될 때까지 기다림 (global_localize 가 시작 위치를 찾고 localizer 가 수렴).
3. Nav2 /navigate_to_pose 로 goals_file 의 목표를 순서대로 보냄. 실패하면 goal_retries 번 다시.
4. 진행 상황은 /mission/status (std_msgs/String, 마지막 값 유지) 로 냄:
     waiting_start -> localizing -> waiting_nav -> navigating <i>/<n> <이름> -> succeeded | failed: <이유>
   /mission/cancel (std_srvs/Trigger) 로 중간에 멈춤 (현재 목표 취소).

goals_file 형식 (map 좌표, 기준 지도가 바뀌면 다시 잡아야 함):
  goals:
    - {name: door, x: 1.0, y: 2.0, yaw_deg: 90}
"""
import math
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

        cb = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(
            String, '/mission/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.started = not self.wait_start
        self.cancelled = False
        self.goal_handle = None
        self.create_service(Trigger, '/mission/start', self.on_start, callback_group=cb)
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

    # ------------------------------------------------------------------
    def status(self, s, warn=False):
        self.status_pub.publish(String(data=s))
        if warn:        # rclpy: 한 줄에서 로그 등급을 바꿔 부르면 ValueError -> 따로 호출
            self.get_logger().warn(s)
        else:
            self.get_logger().info(s)

    def on_start(self, req, res):
        res.success = not self.started
        res.message = '시작' if res.success else '이미 시작됨'
        self.started = True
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
        if not self.check.wait_for_service(timeout_sec=self.loc_timeout):
            return '/localizer/relocalize_check 서비스 없음 (localizer 안 뜸?)'
        while time.time() < end and not self.cancelled:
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

    def go(self, g):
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
            time.sleep(0.1)
        self.goal_handle = None
        st = rf.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            return None
        return {GoalStatus.STATUS_CANCELED: '취소됨', GoalStatus.STATUS_ABORTED: 'Nav2 실패(aborted)'}.get(
            st, f'상태 {st}')

    def run(self):
        if not self.started:
            self.status('waiting_start')
            while rclpy.ok() and not self.started:
                time.sleep(0.1)
        err = self.wait_localized()
        if err:
            return self.status(f'failed: {err}', warn=True)
        self.status('waiting_nav')
        err = self.wait_nav_active()
        if err:
            return self.status(f'failed: {err}', warn=True)
        n = len(self.goals)
        for i, g in enumerate(self.goals, 1):
            for k in range(self.retries + 1):
                if self.cancelled:
                    return self.status('failed: 취소됨', warn=True)
                self.status(f"navigating {i}/{n} {g['name']}" + (f' (재시도 {k})' if k else ''))
                err = self.go(g)
                if err is None:
                    break
                self.get_logger().warn(f"{g['name']}: {err}")
                if self.cancelled:
                    return self.status('failed: 취소됨', warn=True)
                time.sleep(3.0)
            else:
                return self.status(f"failed: {g['name']} 도착 실패 ({err})", warn=True)
        self.status('succeeded')


def main():
    rclpy.init()
    node = Mission()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    import threading
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
        while rclpy.ok():           # 마지막 상태를 계속 보여 주도록 살아 있음 (task planner 가 읽음)
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
