#!/usr/bin/env python3
"""VICTIM 단계만 시험 (bringup_luco 가 켜져 있을 때): 원점 이동 -> 팔로 둘러보기 -> victim box 정면 접근·정렬.

  ros2 run luco3dnav_navigation victim_test.py                 # 한 번
  ros2 run luco3dnav_navigation victim_test.py -n 5            # 5 번 연달아 (매번 원점부터), 끝에 요약
  ros2 run luco3dnav_navigation victim_test.py --yaml <파일>   # 이 설정으로 (기본: 소스의 params/victim_search.yaml)
  ros2 run luco3dnav_navigation victim_test.py --no-load       # 미션 노드에 이미 있는 설정 그대로
  ros2 run luco3dnav_navigation victim_test.py --start-detector   # victim_detector 가 없으면 여기서 띄움 (로봇 PC 에서만)
  alias: victim_luco (개발 PC, luco_net 포함) / 로봇 PC 는 README 의 alias 줄을 ~/.bashrc 에

하는 일
  1. 떠 있는 미션 노드(/mission, bringup_luco)에 yaml 의 victim.* 값을 넣음 -> yaml 고치고 다시 실행하면 바로 반영
     (미션 노드는 VICTIM 을 시작할 때마다 설정을 다시 읽음. 노드/bringup 재시작 필요 없음)
  2. 확인: /mission/step/victim, /victim_detector, 카메라 노드, 깊이
     - lucoCV depth_switch_node 가 있으면(bringup_luco) 깊이는 그 노드가 관리: victim_detector 가 검출하는 동안
       /victim_detector/<카메라>/status 에 running 을 내고, depth_switch 의 <카메라>.status_users 에 그 토픽이 있어야 켜짐
     - 없으면 시험 동안만 카메라 파라미터로 직접 켜고 끝나면 끔 (--no-depth-toggle 이면 안 켬)
  3. /mission/step/victim 호출 -> /mission/status 를 따라가며 출력 -> succeeded / failed 로 끝
  Ctrl+C: /mission/cancel (팔은 접고 끝남, 최대 60 초 기다림). 한 번 더 Ctrl+C 면 바로 나감

RViz (개발 PC rviz_luco): Victim 묶음 = 검출 위치/법선, 고른 상자와 접근 목표(파랑 화살표 = 로봇 정면), 검출 영상
"""
import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

PKG = 'luco3dnav_navigation'
DEPTH_ON = [('enable_depth', True), ('align_depth.enable', True)]       # 이 순서로 켜고
DEPTH_OFF = [('align_depth.enable', False), ('enable_depth', False)]    # 거꾸로 끔


def default_yaml():
    """소스의 params/victim_search.yaml (symlink-install 이 아니어도 고친 값이 바로 들어가게). 못 찾으면 설치본"""
    share = os.path.join(get_package_share_directory(PKG), 'params', 'victim_search.yaml')
    real = os.path.realpath(share)
    if real != share:
        return real                         # --symlink-install: 소스를 가리킴
    ws = os.path.dirname(os.path.dirname(get_package_prefix(PKG)))      # <ws>/install/<pkg> -> <ws>
    for cand in (os.path.join(ws, 'src', 'luco3dnav', PKG, 'params', 'victim_search.yaml'),
                 os.path.join(ws, 'src', PKG, 'params', 'victim_search.yaml')):
        if os.path.isfile(cand):
            return cand
    return share


def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        key = f'{prefix}{k}'
        if isinstance(v, dict):
            out.update(flatten(v, key + '.'))
        else:
            out[key] = v
    return out


def to_value(v, ptype):
    """yaml 값 -> 미션 노드에 선언된 타입에 맞춘 ParameterValue (1 을 써도 double 이면 1.0)"""
    pv = ParameterValue(type=ptype)
    T = ParameterType
    if ptype == T.PARAMETER_BOOL:
        pv.bool_value = bool(v)
    elif ptype == T.PARAMETER_INTEGER:
        pv.integer_value = int(v)
    elif ptype == T.PARAMETER_DOUBLE:
        pv.double_value = float(v)
    elif ptype == T.PARAMETER_STRING:
        pv.string_value = '' if v is None else str(v)
    elif ptype == T.PARAMETER_DOUBLE_ARRAY:
        pv.double_array_value = [float(a) for a in v]
    elif ptype == T.PARAMETER_INTEGER_ARRAY:
        pv.integer_array_value = [int(a) for a in v]
    elif ptype == T.PARAMETER_STRING_ARRAY:
        pv.string_array_value = [str(a) for a in v]
    elif ptype == T.PARAMETER_BOOL_ARRAY:
        pv.bool_array_value = [bool(a) for a in v]
    else:
        raise ValueError(f'지원 안 하는 타입 {ptype}')
    return pv


class Tester(Node):
    def __init__(self):
        super().__init__('victim_test')
        self.status, self.stamp = None, 0.0
        self.cond = threading.Condition()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mission/status', self.on_status, qos)

    def on_status(self, msg):
        with self.cond:
            self.status, self.stamp = msg.data, time.time()
            self.cond.notify_all()

    def call(self, srv_type, name, req, timeout=10.0):
        c = self.create_client(srv_type, name)
        try:
            if not c.wait_for_service(timeout_sec=timeout):
                return None
            f = c.call_async(req)
            end = time.time() + timeout
            while not f.done() and time.time() < end:
                time.sleep(0.05)
            return f.result() if f.done() else None
        finally:
            self.destroy_client(c)

    def has_service(self, name, wait=3.0):
        end = time.time() + wait
        while time.time() < end:
            if any(n == name for n, _ in self.get_service_names_and_types()):
                return True
            time.sleep(0.2)
        return False

    def has_topic(self, name, wait=3.0):
        end = time.time() + wait
        while time.time() < end:
            if any(n == name for n, _ in self.get_topic_names_and_types()):
                return True
            time.sleep(0.2)
        return False

    def load(self, path):
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        node = data.get('mission') or data.get('/mission') or {}
        params = {k: v for k, v in flatten(node.get('ros__parameters') or {}).items() if k.startswith('victim.')}
        if not params:
            return f'{path}: mission.ros__parameters.victim 없음'
        names = sorted(params)
        got = self.call(GetParameters, '/mission/get_parameters', GetParameters.Request(names=names))
        if got is None:
            return '/mission 파라미터 못 읽음 (미션 노드 없음?)'
        msgs, skipped = [], []
        for n, cur in zip(names, got.values):
            if cur.type == ParameterType.PARAMETER_NOT_SET:
                skipped.append(n)               # 이 미션 노드에 없는 키 (예전 빌드)
                continue
            msgs.append(Parameter(name=n, value=to_value(params[n], cur.type)))
        res = self.call(SetParameters, '/mission/set_parameters', SetParameters.Request(parameters=msgs))
        if res is None:
            return '/mission 파라미터 못 씀'
        bad = [f'{m.name}: {r.reason}' for m, r in zip(msgs, res.results) if not r.successful]
        if bad:
            return '설정 거부: ' + '; '.join(bad)
        if skipped:
            print(f'  (미션 노드에 없는 키 무시: {", ".join(skipped)})')
        print(f'  설정 {len(msgs)}개 넣음 <- {path}')
        return None

    def get_param(self, node_name, name):
        """다른 노드의 파라미터 값 하나 (없으면 None)"""
        res = self.call(GetParameters, f'{node_name}/get_parameters', GetParameters.Request(names=[name]), 5.0)
        if res is None or not res.values:
            return None
        v = res.values[0]
        T = ParameterType
        return {T.PARAMETER_BOOL: v.bool_value, T.PARAMETER_INTEGER: v.integer_value,
                T.PARAMETER_DOUBLE: v.double_value, T.PARAMETER_STRING: v.string_value,
                T.PARAMETER_STRING_ARRAY: list(v.string_array_value)}.get(v.type)

    def set_bools(self, node_name, values):
        """파라미터를 하나씩 차례로 (realsense 는 한 요청에 둘을 넣으면 're-enable the stream' 만 하고 깊이를 안 켬)"""
        for k, v in values:
            req = SetParameters.Request(parameters=[
                Parameter(name=k, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v))])
            res = self.call(SetParameters, f'{node_name}/set_parameters', req, timeout=10.0)
            if res is None or not all(r.successful for r in res.results):
                return False
            time.sleep(1.0)         # 스트림 다시 켜는 동안
        return True

    def wait_status(self, after, timeout):
        """after 이후에 바뀐 다음 상태 (없으면 None)"""
        with self.cond:
            self.cond.wait_for(lambda: self.stamp > after, timeout=timeout)
            return (self.status, self.stamp) if self.stamp > after else (None, after)


def run_once(node, i, n):
    print(f'\n=== VICTIM 시험 {i}/{n} ===')
    t0 = time.time()
    res = node.call(Trigger, '/mission/step/victim', Trigger.Request())
    if res is None:
        return False, '/mission/step/victim 응답 없음', 0.0
    if not res.success:
        return False, f'시작 거부: {res.message} (다른 미션/GOTO 가 도는 중이면 끝난 뒤 또는 /mission/cancel)', 0.0
    last = t0
    started = False         # 이전 실행의 마지막 상태(남아 있는 succeeded 등)로 끝내지 않게, 진행 상태를 본 뒤부터 끝 판정
    while True:
        st, last = node.wait_status(last, 1.0)
        if st is None:
            continue
        word = st.split()[0] if st.strip() else ''
        final = word in ('succeeded', 'failed:', 'failed')
        if final and not started and time.time() - t0 < 2.0:
            continue
        started = True
        print(f'  [{time.time() - t0:6.1f}s] {st}', flush=True)
        if final:
            return word == 'succeeded', st, time.time() - t0


def main():
    ap = argparse.ArgumentParser(description='VICTIM 단계 시험 (bringup_luco 실행 중)')
    ap.add_argument('-n', type=int, default=1, help='몇 번 (매번 원점부터)')
    ap.add_argument('--yaml', default=None, help='설정 yaml (기본: 소스 params/victim_search.yaml)')
    ap.add_argument('--no-load', action='store_true', help='설정 안 넣음 (미션 노드 값 그대로)')
    ap.add_argument('--start-detector', action='store_true', help='victim_detector 가 없으면 여기서 띄움 (로봇 PC)')
    ap.add_argument('--no-check', action='store_true', help='카메라 깊이 토픽 확인 건너뜀')
    ap.add_argument('--no-depth-toggle', action='store_true', help='깊이가 꺼져 있어도 켜지 않음 (그냥 멈춤)')
    ap.add_argument('--pause', type=float, default=3.0, help='반복 사이 쉬는 초')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    sys.stdout.reconfigure(line_buffering=True)     # ros2 run 밑에서도 줄마다 바로 보이게
    rclpy.init()
    node = Tester()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    detector = None
    depth_on = []           # 이 스크립트가 깊이를 켠 카메라 노드 (끝나면 끔)
    stop = {'n': 0, 't': 0.0}

    def on_sigint(sig, frm):
        # 터미널 Ctrl+C 는 ros2 run 과 이 프로세스에 같이 가고 ros2 run 이 한 번 더 넘겨줌 -> 1.5 초 안의 것은 한 번으로
        now = time.time()
        if now - stop['t'] < 1.5:
            return
        stop['t'] = now
        stop['n'] += 1
        if stop['n'] > 1:
            print('\n바로 나감 (미션은 /mission/cancel 로 직접 멈출 것)', flush=True)
            os._exit(1)
        print('\nCtrl+C -> /mission/cancel (팔 접는 중일 수 있음, 잠시 뒤 한 번 더 누르면 바로 나감)', flush=True)
        threading.Thread(target=lambda: node.call(Trigger, '/mission/cancel', Trigger.Request()), daemon=True).start()
    signal.signal(signal.SIGINT, on_sigint)

    try:
        path = args.yaml or default_yaml()
        print('확인')
        if not node.has_service('/mission/step/victim', 5.0):
            print('  X /mission/step/victim 없음: 로봇의 미션 노드가 VICTIM 이전 빌드거나 안 떠 있음\n'
                  '    로봇에서 colcon build 후 bringup_luco 다시 켜기 (미션 노드는 mission.launch.py 로 떠야 함)')
            return 1
        print('  O 미션 노드 (/mission/step/victim)')
        if not args.no_load:
            err = node.load(os.path.abspath(os.path.expanduser(path)))
            if err:
                print(f'  X {err}')
                return 1
        with open(path) as f:
            det_cfg = ((yaml.safe_load(f) or {}).get('victim_detector') or {}).get('ros__parameters') or {}
        cams = det_cfg.get('cameras') or ['wrist', 'head']
        det_srv = f'/victim_detector/{cams[0]}/detect'
        if not node.has_service(det_srv, 3.0):
            if not args.start_detector:
                print('  X /victim_detector 없음: mission.launch.py 가 victim_detector:=true 로 떠야 함.\n'
                      '    임시로 여기서 띄우려면 (로봇 PC 에서) --start-detector')
                return 1
            py = os.path.expanduser('~/venvs/vision/bin/python')
            exe = os.path.join(get_package_prefix(PKG), 'lib', PKG, 'victim_detector.py')
            cmd = ([py] if os.path.exists(py) else []) + [exe, '--ros-args', '--params-file', path]
            print('  .. victim_detector 띄움: ' + ' '.join(cmd))
            detector = subprocess.Popen(cmd, start_new_session=True)
            if not node.has_service(det_srv, 20.0):
                print('  X victim_detector 가 안 뜸 (위 로그)')
                return 1
        print('  O victim_detector')
        if not args.no_check:
            switch = node.has_service('/depth_switch_node/get_parameters', 2.0)
            for cam in cams:
                cfg = det_cfg.get(cam) or {}
                topic = cfg.get('depth_topic') or ({'wrist': '/camera/camera', 'head': '/head/camera'}.get(
                    cam, f'/{cam}/camera') + '/aligned_depth_to_color/image_raw')
                cam_node = topic.split('/aligned_depth_to_color')[0]
                status = cfg.get('status_topic') or f'/victim_detector/{cam}/status'
                if not node.has_service(f'{cam_node}/get_parameters', 3.0):
                    print(f'  X {cam} 카메라 노드 {cam_node} 없음 (꺼졌거나 시작 때 죽음. bringup 로그에서 '
                          'realsense2_camera_node "process has died" 확인 -> bringup 다시 켜기)')
                    return 1
                if switch:
                    # depth_switch 가 깊이를 관리: 등록된 상태 토픽에 victim_detector 가 'running' 을 내면 켬
                    users = node.get_param('/depth_switch_node', f'{cam}.status_users') or []
                    if status in users:
                        print(f'  O {cam} 카메라 {cam_node}, 깊이는 검출할 때 depth_switch 가 켬 ({status})')
                        continue
                    print(f'  X {cam} 깊이를 켤 수 없음: depth_switch_node 가 깊이를 관리하는데 '
                          f'{cam}.status_users {users} 에 {status} 가 없음\n'
                          '    (이대로면 켜도 1~3 초 안에 다시 끔). lucoCV depth_switch_node 설정에 이 토픽을 넣어야 함')
                    return 1
                if node.get_param(cam_node, 'enable_depth'):
                    print(f'  O {cam} 깊이 켜져 있음 ({cam_node})')
                    continue
                # depth_switch 없음: 시험 동안만 직접 켜고 끝나면 끔 (realsense 4.x 실행 중 전환, 하나씩 차례로)
                if not args.no_depth_toggle and node.set_bools(cam_node, DEPTH_ON):
                    depth_on.append(cam_node)
                    if node.get_param(cam_node, 'enable_depth'):
                        print(f'  O {cam} 깊이 켬 ({cam_node}, 시험 끝나면 끔)')
                        continue
                print(f'  X {cam} 깊이 꺼져 있음 ({cam_node}). '
                      'ros2 launch luco3dnav_bringup cameras.launch.py depth:=true 로 켜거나 --no-check')
                return 1
        print('  RViz: rviz_luco 의 Victim 묶음 (검출 영상 = Victim Camera)')

        results = []
        for i in range(1, args.n + 1):
            ok, last, dt = run_once(node, i, args.n)
            results.append((ok, last, dt))
            if stop['n']:
                break
            if i < args.n:
                time.sleep(args.pause)
        print('\n=== 결과 ===')
        for i, (ok, last, dt) in enumerate(results, 1):
            print(f"  {i}: {'성공' if ok else '실패'} {dt:6.1f}s  {last}")
        good = sum(ok for ok, _, _ in results)
        print(f'  {good}/{len(results)} 성공' + (f', 평균 {sum(d for _, _, d in results) / len(results):.0f}s'
                                                if results else ''))
        return 0 if results and good == len(results) else 1
    finally:
        for cam_node in depth_on:
            ok = node.set_bools(cam_node, DEPTH_OFF)
            print(f"  {cam_node} 깊이 {'끔' if ok else '끄기 실패 (ros2 param set ' + cam_node + ' enable_depth false)'}")
        if detector is not None and detector.poll() is None:
            os.killpg(detector.pid, signal.SIGINT)
            try:
                detector.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(detector.pid, signal.SIGKILL)
        ex.shutdown()           # spin 스레드를 먼저 끝내야 종료 때 'terminate called ...' 로 죽지 않음
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
