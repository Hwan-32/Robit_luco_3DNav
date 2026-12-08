#!/usr/bin/env python3
"""로봇 몸체 상자 안의 점 제거 -> Nav2 costmap / collision_monitor 용 점군.

  /fastlio2/body_cloud (base_footprint 프레임) -> body_filter -> /fastlio2/body_cloud_nav

  라이다 min_range(0.5 m)는 라이다 중심 원이라, 라이다가 앞쪽(x +0.125)에 있어 뒤쪽 몸체 끝(x -0.37)이 경계에 걸려 찍힘.
  로봇 외곽(충돌 모델 x -0.35~0.29, y +-0.21) + margin 상자 안 점은 높이와 상관없이 버림.
  FAST-LIO 입력(/velodyne_points)은 건드리지 않음 (위치 추정용).
  파라미터: x_min x_max y_min y_max (base_footprint = base_link 의 xy), input, output
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2


class BodyFilter(Node):
    def __init__(self):
        super().__init__('body_filter')
        p = self.declare_parameter
        # 2026-11-30: 외곽 + 0.2 m
        self.x0, self.x1 = p('x_min', -0.55).value, p('x_max', 0.49).value
        self.y0, self.y1 = p('y_min', -0.41).value, p('y_max', 0.41).value
        self.pub = self.create_publisher(PointCloud2, p('output', '/fastlio2/body_cloud_nav').value, 10)
        self.create_subscription(PointCloud2, p('input', '/fastlio2/body_cloud').value, self.cb,
                                 qos_profile_sensor_data)
        self.dtype = None
        self.get_logger().info(f'몸체 상자 x {self.x0}~{self.x1}, y {self.y0}~{self.y1} m 안의 점 제거')

    def cb(self, msg):
        if self.dtype is None:
            self.dtype = pc2.dtype_from_fields(msg.fields, point_step=msg.point_step)
        a = np.frombuffer(msg.data, dtype=self.dtype, count=msg.width * msg.height)
        x, y = a['x'], a['y']
        keep = ~((x > self.x0) & (x < self.x1) & (y > self.y0) & (y < self.y1))
        b = a[keep]
        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, int(b.shape[0])
        out.fields, out.is_bigendian, out.point_step = msg.fields, msg.is_bigendian, msg.point_step
        out.row_step = msg.point_step * out.width
        out.is_dense = msg.is_dense
        out.data = b.tobytes()
        self.pub.publish(out)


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
