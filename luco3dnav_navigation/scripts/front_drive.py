#!/usr/bin/env python3
"""로봇 정면 = 카메라가 보는 쪽. 수동 조작과 GUI 표시는 정면(base_front) 기준, Nav2 는 그대로 라이다 쪽(base_footprint +x)을 앞세워 달린다.

Nav2 를 안 바꾸는 이유: 카메라 쪽 약 60도는 팔에 가려 라이다에 안 보임 (2026-12-09 실측).

  /front/cmd_vel     -> cmd_out (기본 /drive_guard/cmd_vel)          + 전진 = 카메라 쪽. GUI: cmd_vel_topic:=/front/cmd_vel
  /front/joy_cmd_vel -> joy_out (기본 /drive_guard/joy_cmd_vel)      조이스틱 (luco_bringup 이 luco_joy 출력을 여기로 리맵)
  /plan              -> /front/plan                                  자세 방향만 정면 기준으로. GUI: plan_topic:=/front/plan
  TF base_footprint -> base_front (yaw 180도)                        GUI: base_frame:=base_front
"""
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


class FrontDrive(Node):
    def __init__(self):
        super().__init__('front_drive')
        p = self.declare_parameter
        self.relay('/front/cmd_vel', p('cmd_out', '/drive_guard/cmd_vel').value)
        self.relay('/front/joy_cmd_vel', p('joy_out', '/drive_guard/joy_cmd_vel').value)
        self.plan_pub = self.create_publisher(Path, '/front/plan', 1)
        self.create_subscription(Path, '/plan', self.on_plan, 1)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'base_footprint', 'base_front'
        t.transform.rotation.z, t.transform.rotation.w = 1.0, 0.0
        self.tf = StaticTransformBroadcaster(self)
        self.tf.sendTransform(t)

    def relay(self, src, dst):
        pub = self.create_publisher(TwistStamped, dst, 10)

        def cb(m):                          # 180도 돌려도 회전(angular.z)은 그대로
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x, m.twist.linear.y = -m.twist.linear.x, -m.twist.linear.y
            pub.publish(m)
        self.create_subscription(TwistStamped, src, cb, 10)

    def on_plan(self, m):
        for s in m.poses:                   # q * Rz(180)
            q = s.pose.orientation
            q.x, q.y, q.z, q.w = q.y, -q.x, q.w, -q.z
        self.plan_pub.publish(m)


def main():
    rclpy.init()
    n = FrontDrive()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
