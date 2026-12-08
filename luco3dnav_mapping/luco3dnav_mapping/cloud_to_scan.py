"""3D 점군 -> 2D LaserScan (2D 위치 추정 AMCL 용). localization.launch.py mode:=2d 가 띄움.

  ros2 run luco3dnav_mapping cloud_to_scan --ros-args -p cloud_topic:=/fastlio2/body_cloud -p scan_topic:=/scan

입력은 바닥 높이 프레임(base_footprint)의 점군 (FAST-LIO body_cloud: 디스큐된 한 스캔). 높이 min_height ~ max_height 점만
골라 방위각 칸(기본 0.5 도)마다 가장 가까운 거리를 낸다. 2D 지도(grid.pgm)의 장애물 높이대(0.15 ~ 0.8 m)와 맞출 것.
"""
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        dp = self.declare_parameter
        self.zmin = dp('min_height', 0.15).value
        self.zmax = dp('max_height', 0.8).value
        self.rmin = dp('range_min', 0.3).value
        self.rmax = dp('range_max', 20.0).value
        self.n = int(round(360.0 / dp('angle_increment_deg', 0.5).value))
        self.pub = self.create_publisher(LaserScan, dp('scan_topic', '/scan').value, 10)
        self.create_subscription(PointCloud2, dp('cloud_topic', '/fastlio2/body_cloud').value, self.cb, 10)

    def cb(self, m):
        p = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True)
        p = p[(p[:, 2] > self.zmin) & (p[:, 2] < self.zmax)]
        r = np.hypot(p[:, 0], p[:, 1])
        keep = (r > self.rmin) & (r < self.rmax)
        p, r = p[keep], r[keep]
        k = np.clip(((np.arctan2(p[:, 1], p[:, 0]) + np.pi) / (2 * np.pi) * self.n).astype(int), 0, self.n - 1)
        rng = np.full(self.n, np.inf, np.float32)
        np.minimum.at(rng, k, r.astype(np.float32))
        s = LaserScan()
        s.header = m.header
        s.angle_increment = 2 * np.pi / self.n
        s.angle_min, s.angle_max = -np.pi, np.pi - s.angle_increment
        s.range_min, s.range_max = float(self.rmin), float(self.rmax)
        s.ranges = rng.tolist()
        self.pub.publish(s)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
