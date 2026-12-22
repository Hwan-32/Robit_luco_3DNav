"""LED (아두이노 USB 시리얼, '1' = 켜기 / '0' = 끄기) 제어 노드. 2026-12-22

  아두이노 스케치: arduino_led/led_serial (D13 -> 저항 -> LED). 포트를 열면 아두이노가 리셋돼 LED 가 꺼지므로
  포트는 계속 열어 둔다 (끊기면 다시 열고 마지막 상태를 다시 보냄).

  켜고 끄는 때
    주행 모드 (/teleop_mode = drive, 미션 중 아님): DualSense toggle_button (기본 3 = □) 누를 때마다 토글
      (만들기 = 모드 전환, OPTIONS = 단계 건너뛰기, △·십자키 = 손목 팬 이라 안 씀)
    미션 (/task_planner/state 가 IDLE / DONE / FAILED 가 아님): 시작할 때 끔, 조이스틱 토글 안 받음
    4단계 비전 인식 (/victim_box/status = starting / running ..): 켬. 끝나면 (succeeded / failed / waiting_start) 끔
    손으로: ros2 service call /led/set std_srvs/srv/SetBool "{data: true}"

  발행: /led/state (std_msgs/String on | off, 마지막 값 유지)
"""
import glob
import time

import rclpy
import serial
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool

IDLE_PLANNER = {'', 'IDLE', 'DONE', 'FAILED'}


class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        p = self.declare_parameter
        # auto: /dev/serial/by-id/usb-Arduino* (ttyACM 번호는 바뀔 수 있음), 맥이면 /dev/cu.usbmodem*
        self.port_param = p('port', 'auto').value
        self.baud = p('baud', 9600).value
        self.boot_wait = p('boot_wait', 2.0).value        # 포트 연 뒤 아두이노 부팅 기다림 (s)
        self.button = p('toggle_button', 3).value         # joy_node 원시 번호 (luco_joy joy_format.hpp)
        self.planner_timeout = p('planner_timeout', 1.5).value   # /task_planner/state(10 Hz) 가 끊기면 미션 아님

        self.on = False
        self.ser = None
        self.ready_at = 0.0             # 이 시각 뒤에 보냄 (부팅 대기)
        self.sent = None                # 아두이노에 마지막으로 보낸 값
        self.retry_at = 0.0
        self.mode = 'drive'
        self.prev_pressed = True        # 처음부터 눌려 있던 것은 누른 것으로 안 봄
        self.planner = ''
        self.planner_t = 0.0
        self.vision_running = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/led/state', latched)
        self.create_subscription(Joy, p('joy_topic', '/joy_orig').value, self.on_joy,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, '/teleop_mode', self.on_mode, latched)
        self.create_subscription(String, '/task_planner/state', self.on_planner, 10)
        self.create_subscription(String, '/victim_box/status', self.on_vision, latched)
        self.create_service(SetBool, '/led/set', self.on_set)
        self.create_timer(0.1, self.tick)
        self.publish()
        self.get_logger().info(f'LED: 포트 {self.port_param}, 토글 버튼 {self.button} (주행 모드, 미션 아닐 때), '
                               '4단계 비전 인식 중 켬')

    # ---- 입력 ----
    def mission_active(self):
        return time.monotonic() - self.planner_t < self.planner_timeout and self.planner not in IDLE_PLANNER

    def on_joy(self, msg):
        pressed = 0 <= self.button < len(msg.buttons) and msg.buttons[self.button] == 1
        rising, self.prev_pressed = pressed and not self.prev_pressed, pressed
        if not rising or self.mode != 'drive':
            return
        if self.mission_active():
            self.get_logger().info(f'미션 중 ({self.planner}) -> 조이스틱 토글 안 받음')
            return
        self.set(not self.on, '조이스틱')

    def on_mode(self, msg):
        self.mode = msg.data

    def on_planner(self, msg):
        was = self.mission_active()
        self.planner, self.planner_t = msg.data.strip(), time.monotonic()
        if not was and self.mission_active():
            self.set(False, f'미션 시작 ({self.planner})')

    def on_vision(self, msg):
        running = msg.data.startswith(('starting', 'running'))
        if running != self.vision_running:
            self.vision_running = running
            self.set(running, f'비전 인식 {"시작" if running else "끝"} ({msg.data[:40]})')

    def on_set(self, req, res):
        self.set(req.data, '서비스')
        res.success, res.message = True, 'on' if self.on else 'off'
        return res

    def set(self, on, why):
        if on != self.on:
            self.get_logger().info(f'LED {"켬" if on else "끔"}: {why}')
        self.on = on
        self.publish()
        self.tick()

    def publish(self):
        self.state_pub.publish(String(data='on' if self.on else 'off'))

    # ---- 시리얼 ----
    def find_port(self):
        if self.port_param != 'auto':
            return self.port_param
        found = sorted(glob.glob('/dev/serial/by-id/usb-Arduino*')) or sorted(glob.glob('/dev/cu.usbmodem*'))
        return found[0] if found else None

    def tick(self):
        now = time.monotonic()
        if self.ser is None:
            if now < self.retry_at:
                return
            self.retry_at = now + 2.0
            port = self.find_port()
            if port is None:
                return
            try:
                self.ser = serial.Serial(port, self.baud, timeout=0, write_timeout=0.5)
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'{port} 못 엶: {e}', throttle_duration_sec=10.0)
                return
            self.get_logger().info(f'{port} 연결')
            self.ready_at, self.sent = now + self.boot_wait, None
        if now < self.ready_at:
            return
        try:
            self.ser.reset_input_buffer()
            if self.sent != self.on:
                self.ser.write(b'1' if self.on else b'0')
                self.sent = self.on
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'시리얼 끊김: {e} -> 다시 연결')
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


def main():
    rclpy.init()
    node = LedNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None:
            node.ser.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
