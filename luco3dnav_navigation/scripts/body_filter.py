#!/usr/bin/env python3
"""로봇 몸체 상자 안의 점 제거 -> Nav2 costmap / collision_monitor 용 점군.

  /fastlio2/body_cloud (base_footprint 프레임) -> body_filter -> /fastlio2/body_cloud_nav

  VLP-16 은 라이다 중심 0.5 m 안 반사를 안 보냄. 라이다가 앞쪽(x +0.170)에 있어 뒤쪽 몸체 끝(x -0.37)은 이 원 밖이라 찍힐 수 있음.
  로봇 외곽(충돌 모델 x -0.35~0.29, y +-0.21) + margin 상자 안 점은 높이와 상관없이 버림 (기본 = 외곽 + 0.02 m).
  FAST-LIO 입력(/velodyne_points)은 건드리지 않음 (위치 추정용).
  파라미터: x_min x_max y_min y_max (base_footprint = base_link 의 xy), input, output,
          max_rate (Hz, 0 = 들어오는 대로), stride (n 점마다 하나, 1 = 전부), box (false = 상자 제거 안 함)

  GUI 용(gui_cloud, navigation.launch.py): body_cloud_nav -> /fastlio2/gui_cloud, 2 Hz, 점 1/2, 상자 제거 없음.
  GUI(노트북)가 WiFi 로 body_cloud_nav 를 직접 받으면 보내는 쪽 publish 가 막혀 body_cloud_nav 가 1 s 넘게 늦었고
  collision_monitor 가 "source 오래됨"으로 계속 세워 로봇이 출발/정지를 반복했음 (2026-12-16).
  -> WiFi 로 나가는 건 이 별도 프로세스만 막히게 함.

  기울기 보정 (level, 2026-12-18): 로컬 costmap/collision_monitor 는 odom 프레임(휠, 항상 수평)에서 높이를 봐서
  턱/가감속으로 차체가 기울면 먼 바닥이 들려 장애물로 찍힘 (1도 -> 3 m 앞 약 5 cm).
  FAST-LIO 자세(TF world_frame -> base_footprint, IMU 융합, 클라우드와 같은 시각)에서 roll/pitch 를 꺼내
  "빠르게 변한 부분"(현재 - 최근 level_window 초 중앙값)만큼 점군을 반대로 돌림. 경사로처럼 오래(창의 절반 넘게)
  기운 건 바닥으로 보고 그대로 둠 (전부 보정하면 경사로 위에서 앞 경사면이 장애물로 보임).
  저역통과 대신 중앙값: 짧은 턱이 기준을 끌고 가지 않아 턱 지난 뒤 반대로 과보정하지 않음. 보정량은 level_max_deg 로 자름.
  디버그: ~/tilt (Vector3Stamped, deg) x=보정 roll, y=보정 pitch, z=FAST-LIO pitch 원값
  파라미터: level (기본 true), world_frame (lio_world), level_window (2.0 s), level_max_deg (8.0), tf_timeout (0.05 s)
"""
import time

import collections
import math

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Vector3Stamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2


class BodyFilter(Node):
    def __init__(self):
        super().__init__('body_filter')
        p = self.declare_parameter
        # 2026-11-30: 외곽 + 0.2 m -> 2026-12-18: 외곽 그대로 -> 외곽 + 0.05 m -> 2026-12-21: 외곽 + 0.02 m.
        # 0.05 면 몸에 붙은 의자가 안 보여 MPPI 가 7 초간 밀고 감 (2026-12-19 bag), 0 이면 5 cm 칸 경계 겹침으로 자주 멈춤.
        # 외곽 그대로면 몸에 붙은 점이 5 cm 칸으로 외곽과 겹쳐 MPPI 가 "이미 충돌" -> Optimizer fail 로 멈춤 (2026-12-19 bag).
        # FAST-LIO lio.yaml lidar_body_box 는 외곽 그대로 (위치 추정용 점은 많을수록 좋음)
        self.x0, self.x1 = p('x_min', -0.39).value, p('x_max', 0.33).value
        self.y0, self.y1 = p('y_min', -0.25).value, p('y_max', 0.25).value
        self.max_rate = p('max_rate', 0.0).value
        self.stride = max(1, int(p('stride', 1).value))
        self.box = p('box', True).value
        self.last_t = 0.0
        self.level = p('level', True).value
        self.world = p('world_frame', 'lio_world').value
        self.window = max(0.2, p('level_window', 2.0).value)
        self.max_tilt = math.radians(p('level_max_deg', 8.0).value)
        self.tf_timeout = Duration(seconds=p('tf_timeout', 0.05).value)
        self.hist = collections.deque()   # (t, roll, pitch) 최근 window 초
        if self.level:
            self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
            self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self, spin_thread=True)
            self.tilt_pub = self.create_publisher(Vector3Stamped, '~/tilt', 10)
            self.get_logger().info(f'기울기 보정: {self.world} 자세, 기준 = 최근 {self.window} s 중앙값, 최대 '
                                   f'{math.degrees(self.max_tilt):.0f} 도')
        self.pub = self.create_publisher(PointCloud2, p('output', '/fastlio2/body_cloud_nav').value, 10)
        self.create_subscription(PointCloud2, p('input', '/fastlio2/body_cloud').value, self.cb,
                                 qos_profile_sensor_data)
        self.dtype = None
        if self.box:
            self.get_logger().info(f'몸체 상자 x {self.x0}~{self.x1}, y {self.y0}~{self.y1} m 안의 점 제거')
        if self.max_rate > 0 or self.stride > 1:
            self.get_logger().info(f'최대 {self.max_rate} Hz, 점 1/{self.stride}')

    def cb(self, msg):
        now = time.monotonic()
        if self.max_rate > 0 and now - self.last_t < 1.0 / self.max_rate:
            return
        self.last_t = now
        if self.dtype is None:
            self.dtype = pc2.dtype_from_fields(msg.fields, point_step=msg.point_step)
        a = np.frombuffer(msg.data, dtype=self.dtype, count=msg.width * msg.height)
        if self.box:
            x, y = a['x'], a['y']
            a = a[~((x > self.x0) & (x < self.x1) & (y > self.y0) & (y < self.y1))]
        b = a[::self.stride]
        if self.level and b.shape[0]:
            b = self.level_points(msg, b)
        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, int(b.shape[0])
        out.fields, out.is_bigendian, out.point_step = msg.fields, msg.is_bigendian, msg.point_step
        out.row_step = msg.point_step * out.width
        out.is_dense = msg.is_dense
        out.data = b.tobytes()
        self.pub.publish(out)

    def level_points(self, msg, b):
        """FAST-LIO roll/pitch 중 빠른 변화분만큼 점군을 수평으로 되돌림. TF 없으면 그대로."""
        frame = msg.header.frame_id
        try:
            tf = self.tf_buf.lookup_transform(self.world, frame, Time.from_msg(msg.header.stamp),
                                              self.tf_timeout)
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'기울기 보정 건너뜀 ({self.world}->{frame}): {e}',
                                   throttle_duration_sec=5.0)
            return b
        q = tf.transform.rotation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.hist and not (0.0 < t - self.hist[-1][0] < 1.0):
            self.hist.clear()                   # 시간 튐 / 1 s 넘게 끊김: 기준 다시 쌓기
        self.hist.append((t, roll, pitch))
        while t - self.hist[0][0] > self.window:
            self.hist.popleft()
        h = np.array(self.hist)
        cr = max(-self.max_tilt, min(self.max_tilt, roll - float(np.median(h[:, 1]))))
        cp = max(-self.max_tilt, min(self.max_tilt, pitch - float(np.median(h[:, 2]))))
        d = Vector3Stamped()
        d.header = msg.header
        d.vector.x, d.vector.y, d.vector.z = math.degrees(cr), math.degrees(cp), math.degrees(pitch)
        self.tilt_pub.publish(d)
        if abs(cr) < 1e-4 and abs(cp) < 1e-4:
            return b
        # base_footprint 점 -> 수평: R = Ry(cp) Rx(cr)  (ZYX 자세에서 yaw 뺀 부분)
        sr, c_r, sp, c_p = math.sin(cr), math.cos(cr), math.sin(cp), math.cos(cp)
        R = np.array([[c_p, sp * sr, sp * c_r],
                      [0.0, c_r, -sr],
                      [-sp, c_p * sr, c_p * c_r]], dtype=np.float64)
        b = b.copy()
        xyz = np.stack([b['x'], b['y'], b['z']]).astype(np.float64)
        x, y, z = R @ xyz
        b['x'], b['y'], b['z'] = x, y, z
        return b


def main():
    rclpy.init()
    n = BodyFilter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
