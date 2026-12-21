#!/usr/bin/env python3
"""victim box 검출 -> map 좌표 위치 + 정면(옆면) 방향. mission.py 의 VICTIM 단계가 부름.

  서비스 ~/<카메라>/detect (std_srvs/Trigger): 그 카메라의 새 프레임 n_frames 장으로 검출.
    응답 message = JSON {"camera", "cam_xy": [x, y], "frames": 장 수,
                         "dets": [{"score", "xy": [x, y], "range", "n_pts",
                                   "face": {"c": [x, y], "n": [nx, ny], "width", "pts"} | null}]}
    (map 좌표. face 는 카메라에 가장 가까운 옆면, n 은 바깥(카메라 쪽) 법선)
  ~/markers (RViz): 상자 위치 구 + 면 법선 화살표.
  ~/debug/compressed, ~/<카메라>/debug/compressed: 마지막 검출 프레임 (마스크 + 점수). 카메라별은 GUI 손목/헤드 칸용

카메라 (cameras 파라미터, 기본 wrist / head): <이름>.color_topic, .depth_topic(color 에 정렬된 깊이), .info_topic,
  .optical_frame (URDF 프레임. realsense frame_id 는 URDF 와 안 이어져 있음), .camera_offset (optical 원점 -> 컬러 렌즈, m)
  깊이 필요: cameras.launch.py depth:=true (align_depth).
구독은 detect 를 처음 부를 때 만들고 idle_unsubscribe 초 동안 안 부르면 끊음 (평소에는 영상 대역폭 안 씀).
구독하는 동안 <카메라>.status_topic (기본 /victim_detector/<카메라>/status) 에 'running' -> lucoCV depth_switch_node 가
깊이를 켬 (그 노드의 <카메라>.status_users 에 이 토픽이 들어 있어야 함). 끊으면 'idle'.

모델: lucoCV box_openvino_model (supply_box / victim_box, YOLO 세그). 추론 코드는 lucoCV box_pose/detector.py 를 옮겨 옴.
openvino 는 ~/venvs/vision 에 있으면 mission.launch.py 가 그 python 으로 띄움.
"""
import json
import os
import re
import sys
import threading
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import victim_geometry as vg  # noqa: E402


# ---------------- YOLO 세그 (lucoCV box_pose/detector.py 와 같음) ----------------
def read_meta(folder):
    text = (folder / 'metadata.yaml').read_text(encoding='utf-8')
    names = {int(i): n.strip().strip('\'"') for i, n in re.findall(r'^\s+(\d+):\s*(.+)$', text, re.M)}
    m = re.search(r'imgsz:\s*\n\s*-\s*(\d+)', text)
    return names, int(m.group(1)) if m else 640


class YoloSeg:
    def __init__(self, folder, device='AUTO'):
        import openvino as ov
        folder = Path(folder).expanduser()
        if not folder.is_dir():
            raise RuntimeError(f'모델 폴더 없음: {folder}')
        xml = next(folder.glob('*.xml'))
        self.names, self.size = read_meta(folder)
        core = ov.Core()
        self.model = core.compile_model(core.read_model(xml), device)
        self.nc = len(self.names)

    def __call__(self, img, conf):
        """BGR -> [(class_id, score, bool 마스크)]"""
        h, w = img.shape[:2]
        s = self.size / max(h, w)
        nw, nh = round(w * s), round(h * s)
        px, py = (self.size - nw) // 2, (self.size - nh) // 2
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        res = self.model(x)
        out, proto = res[0][0], res[1][0]
        nm = proto.shape[0]
        if out.ndim == 2 and out.shape[1] == 6 + nm:       # YOLO26 (NMS 없음)
            rows = [(r[:4], r[4], int(r[5]), r[6:]) for r in out if r[4] >= conf]
        else:                                              # 이전 YOLO: NMS
            o = out.T
            scores = o[:, 4:4 + self.nc]
            cls, sc = scores.argmax(1), scores.max(1)
            keep = sc >= conf
            o, cls, sc = o[keep], cls[keep], sc[keep]
            b = [[cx - bw / 2, cy - bh / 2, bw, bh] for cx, cy, bw, bh in o[:, :4]]
            idx = np.array(cv2.dnn.NMSBoxes(b, sc.tolist(), conf, 0.5)).flatten() if b else []
            rows = [((b[i][0], b[i][1], b[i][0] + b[i][2], b[i][1] + b[i][3]),
                     sc[i], int(cls[i]), o[i, 4 + self.nc:]) for i in idx]
        dets = []
        mh, mw = proto.shape[1:]
        flat = proto.reshape(nm, -1)
        for (x1, y1, x2, y2), score, cls_id, coef in rows:
            m = (1 / (1 + np.exp(-(coef @ flat)))).reshape(mh, mw).astype(np.float32)
            m = cv2.resize(m, (self.size, self.size), interpolation=cv2.INTER_LINEAR)
            box = np.zeros_like(m)
            box[max(0, int(y1)):int(y2) + 1, max(0, int(x1)):int(x2) + 1] = 1
            mask = cv2.resize((m * box)[py:py + nh, px:px + nw], (w, h)) > 0.5
            dets.append((cls_id, float(score), mask))
        return dets


def color_to_bgr(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()


def depth_to_array(msg):
    if msg.encoding not in ('16UC1', 'mono16'):
        raise ValueError(f'16UC1 깊이가 필요함: {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
    return a[:, :msg.width]


def tf_to_matrix(tf):
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class Camera:
    """한 카메라: 필요할 때만 구독, 요청 뒤 새 프레임 n 장 모으기"""

    def __init__(self, node, name):
        self.node, self.name = node, name
        dp = lambda k, v: node.declare_parameter(f'{name}.{k}', v).value  # noqa: E731
        ns = {'wrist': '/camera/camera', 'head': '/head/camera'}.get(name, f'/{name}/camera')
        self.color_topic = dp('color_topic', f'{ns}/color/image_raw')
        self.depth_topic = dp('depth_topic', f'{ns}/aligned_depth_to_color/image_raw')
        self.info_topic = dp('info_topic', f'{ns}/color/camera_info')
        self.optical_frame = dp('optical_frame', f'{name}_camera_optical_frame')
        # box_pose.yaml 의 헤드 값 (D435 컬러 렌즈는 카메라 가운데에서 왼쪽). 손목도 같은 D435 라 같게 둠
        self.offset = np.array(dp('camera_offset', [-0.0325, 0.0, -0.0023]), dtype=float)
        # 깊이 요청: lucoCV depth_switch_node 는 깊이 쓰는 노드가 없으면 enable_depth 를 계속 끔.
        # 구독하는 동안 이 토픽에 'running' (마지막 값 유지) -> depth_switch 의 <카메라>.status_users 에 이 토픽이 있으면 켜 줌
        self.status_topic = dp('status_topic', f'/victim_detector/{name}/status')
        self.status_pub = node.create_publisher(
            String, self.status_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status_pub.publish(String(data='idle'))
        self.since = 0.0
        self.K = None
        self.subs = None
        self.last_use = 0.0
        self.lock = threading.Lock()
        self.frames, self.want = [], 0
        self.enough = threading.Event()

    def subscribe(self):
        if self.subs is not None:
            return
        n = self.node
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)   # realsense 기본 발행과 같게
        info = n.create_subscription(CameraInfo, self.info_topic, self.on_info, qos, callback_group=n.sub_group)
        c = message_filters.Subscriber(n, Image, self.color_topic, qos_profile=qos, callback_group=n.sub_group)
        d = message_filters.Subscriber(n, Image, self.depth_topic, qos_profile=qos, callback_group=n.sub_group)
        sync = message_filters.ApproximateTimeSynchronizer([c, d], 5, 0.05)
        sync.registerCallback(self.on_images)
        self.subs = (info, c, d, sync)
        self.since = time.time()
        self.status_pub.publish(String(data='running victim_detector'))
        n.get_logger().info(f'{self.name}: 구독 시작 {self.color_topic}, {self.depth_topic} '
                            f'(깊이 요청 {self.status_topic} running)')

    def unsubscribe(self):
        if self.subs is None:
            return
        info, c, d, _ = self.subs
        self.node.destroy_subscription(info)
        for s in (c, d):
            self.node.destroy_subscription(s.sub)
        self.subs = None
        self.status_pub.publish(String(data='idle'))
        self.node.get_logger().info(f'{self.name}: 구독 끊음 (안 씀, 깊이 요청 끝)')

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def on_images(self, color, depth):
        with self.lock:
            if self.want <= 0:
                return
            self.frames.append((color, depth))
            if len(self.frames) >= self.want:
                self.want = 0
                self.enough.set()

    def collect(self, n, timeout, warmup=0.0):
        """warmup: 막 구독을 시작했으면(깊이가 이제 켜지는 중) 이만큼 더 기다림"""
        self.last_use = time.time()
        self.subscribe()
        timeout += max(0.0, warmup - (time.time() - self.since))
        with self.lock:
            self.frames, self.want = [], n
            self.enough.clear()
        self.enough.wait(timeout)
        with self.lock:
            self.want = 0
            return list(self.frames)


class VictimDetector(Node):
    def __init__(self):
        super().__init__('victim_detector')
        dp = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        model_dir = dp('model_dir', '') or os.path.join(
            os.environ.get('LUCO_MODEL_DIR', os.path.expanduser('~/luco_ws/model')), 'box_openvino_model')
        self.conf = dp('conf', 0.5)
        self.class_name = dp('class_name', 'victim_box')
        self.map_frame = dp('map_frame', 'map')
        self.base_frame = dp('base_frame', 'base_footprint')
        self.n_frames = dp('n_frames', 3)
        self.frame_timeout = dp('frame_timeout', 3.0)
        self.min_depth = dp('min_depth', 0.2)
        self.max_depth = dp('max_depth', 5.0)
        self.stride = dp('stride', 2)
        self.erode = dp('mask_erode_px', 4)
        self.z_min = dp('z_min', 0.03)      # 바닥(base_footprint z) 위 이 높이부터 (바닥 점 빼기)
        self.z_max = dp('z_max', 1.0)
        self.face_tol = dp('face_tol', 0.02)
        self.min_face_pts = dp('min_face_pts', 30)
        # 둘러볼 때 각도 사이(팔 이동)에 끊기지 않게 넉넉히. 끊으면 depth_switch 가 깊이를 끔
        self.idle_unsub = dp('idle_unsubscribe', 20.0)
        self.depth_warmup = dp('depth_warmup', 6.0)     # 구독(깊이 요청) 뒤 깊이가 켜질 때까지 더 기다림
        names = dp('cameras', ['wrist', 'head'])

        self.sub_group = ReentrantCallbackGroup()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 1)
        # 마지막 검출 프레임: 마스크 + 점수/거리/정면 (RViz Image, 원격은 압축만). 검출 부를 때만 나감
        self.debug_pub = self.create_publisher(CompressedImage, '~/debug/compressed', 1)
        # 카메라별 (luco_monitor 가 손목 / 헤드 칸에 검출할 때마다 잠깐 띄움)
        self.cam_debug_pubs = {n: self.create_publisher(CompressedImage, f'~/{n}/debug/compressed', 1) for n in names}
        try:
            self.model = YoloSeg(model_dir, dp('device', 'AUTO'))
        except Exception as e:     # noqa: BLE001  openvino 없음 / 모델 없음 -> 서비스가 이유를 돌려줌
            self.model, self.model_error = None, f'모델 못 읽음: {e}'
            self.get_logger().error(self.model_error)
        else:
            self.model_error = None
            # lucoCV 모델 이름은 번호가 붙음 (01_victim_box) -> 앞 번호를 떼고도 비교
            ids = [i for i, n in self.model.names.items()
                   if n == self.class_name or re.sub(r'^\d+_', '', n) == self.class_name]
            self.class_id = ids[0] if ids else None
            if self.class_id is None:
                self.model_error = f'모델에 {self.class_name} 없음 ({self.model.names})'
                self.get_logger().error(self.model_error)
        self.cams = {n: Camera(self, n) for n in names}
        work = MutuallyExclusiveCallbackGroup()       # 추론은 한 번에 하나
        for n in names:
            self.create_service(Trigger, f'~/{n}/detect', lambda req, res, n=n: self.on_detect(n, res),
                                callback_group=work)
        self.create_timer(1.0, self.idle_check, callback_group=self.sub_group)
        self.get_logger().info(f'준비: {self.class_name}, 카메라 {names}, 서비스 ~/<카메라>/detect')

    def idle_check(self):
        for c in self.cams.values():
            if c.subs is not None and time.time() - c.last_use > self.idle_unsub:
                c.unsubscribe()

    def lookup(self, frame, stamp):
        try:
            return tf_to_matrix(self.tf.lookup_transform(self.map_frame, frame, Time.from_msg(stamp),
                                                         timeout=Duration(seconds=0.3)))
        except TransformException:   # 영상 시각의 TF 가 아직 없으면 최신 값 (팔/몸체는 멈춰서 찍음)
            return tf_to_matrix(self.tf.lookup_transform(self.map_frame, frame, Time()))

    def on_detect(self, name, res):
        try:
            res.success, res.message = True, json.dumps(self.detect(name))
        except Exception as e:     # noqa: BLE001
            res.success, res.message = False, str(e)
            self.get_logger().warn(f'{name} 검출 실패: {e}')
        return res

    def detect(self, name):
        if self.model_error:
            raise RuntimeError(self.model_error)
        cam = self.cams[name]
        frames = cam.collect(self.n_frames, self.frame_timeout, self.depth_warmup)
        if not frames:
            raise RuntimeError(f'{name}: 영상 안 들어옴 ({cam.color_topic} / {cam.depth_topic}). 카메라 노드가 살아 있는지, '
                               f'깊이가 켜졌는지 (depth_switch_node 의 {name}.status_users 에 {cam.status_topic})')
        if cam.K is None:
            raise RuntimeError(f'{name}: camera_info 없음 ({cam.info_topic})')
        kernel = np.ones((3, 3), np.uint8)
        dets, cam_xy = [], None
        last = None
        for color, depth in frames:
            frame_dets = []
            T = self.lookup(cam.optical_frame, color.header.stamp)
            T[:3, 3] += T[:3, :3] @ cam.offset
            base = self.lookup(self.base_frame, color.header.stamp)
            cam_xy = T[:2, 3]
            img, dep = color_to_bgr(color), depth_to_array(depth)
            if dep.shape != img.shape[:2]:
                raise RuntimeError(f'{name}: 깊이 크기 {dep.shape} != 컬러 {img.shape[:2]} (align_depth 확인)')
            found = self.model(img, self.conf)
            for cls_id, score, mask in found:
                if cls_id != self.class_id:
                    frame_dets.append((self.model.names.get(cls_id, str(cls_id)), score, mask, None))
                    continue
                if self.erode > 0:
                    mask = cv2.erode(mask.astype(np.uint8), kernel, iterations=self.erode).astype(bool)
                pts = vg.deproject(mask, dep, cam.K, 0.001, self.min_depth, self.max_depth, self.stride)
                if len(pts) == 0:
                    frame_dets.append((self.class_name, score, mask, '깊이 없음'))
                    continue
                pts = pts @ T[:3, :3].T + T[:3, 3]
                z0 = base[2, 3]
                est = vg.estimate(pts, cam_xy, z0 + self.z_min, z0 + self.z_max, self.face_tol, self.min_face_pts)
                if est is None:
                    frame_dets.append((self.class_name, score, mask, '점 부족'))
                    continue
                f = est['face']
                frame_dets.append((self.class_name, score, mask, est))
                dets.append({'score': score, 'xy': est['xy'].tolist(), 'n_pts': est['n_pts'],
                             'range': float(np.linalg.norm(est['xy'] - cam_xy)),
                             'face': None if f is None else {'c': f['c'].tolist(), 'n': f['n'].tolist(),
                                                             'width': f['width'], 'pts': f['pts']}})
            last = (color.header, img, frame_dets)
        self.publish_markers(dets)
        if last is not None:
            self.publish_debug(name, *last)
        return {'camera': name, 'cam_xy': None if cam_xy is None else cam_xy.tolist(),
                'frames': len(frames), 'dets': dets}

    def publish_debug(self, cam, header, img, frame_dets):
        out = img.copy()
        for label, score, mask, est in frame_dets:
            victim = label == self.class_name and isinstance(est, dict)
            color = (0, 220, 0) if victim else (0, 160, 255) if label == self.class_name else (150, 150, 150)
            out[mask] = (0.5 * out[mask] + 0.5 * np.array(color)).astype(np.uint8)
            ys, xs = np.nonzero(mask)
            if len(xs) == 0:
                continue
            x0, y0 = int(xs.min()), max(12, int(ys.min()) - 6)
            text = f'{label} {score:.2f}'
            if victim:
                f = est['face']
                text += f" {est['n_pts']}pt"
                if f is not None:
                    text += f" face {f['width']:.2f}m {np.degrees(np.arctan2(f['n'][1], f['n'][0])):.0f}deg"
                else:
                    text += ' face ?'
            elif isinstance(est, str):
                text += ' ' + {'점 부족': 'few pts', '깊이 없음': 'no depth'}.get(est, est)   # putText 는 한글 못 씀
            cv2.putText(out, text, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(out, text, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        n = sum(1 for d in frame_dets if d[0] == self.class_name and isinstance(d[3], dict))
        cv2.putText(out, f'{cam}: victim {n}', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(out, f'{cam}: victim {n}', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        ok, jpg = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            msg = CompressedImage(header=header, format='jpeg', data=jpg.tobytes())
            self.debug_pub.publish(msg)
            if cam in self.cam_debug_pubs:
                self.cam_debug_pubs[cam].publish(msg)

    def publish_markers(self, dets):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        now = self.get_clock().now().to_msg()
        for i, d in enumerate(dets):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, now
            m.ns, m.id, m.type = 'victim', 2 * i, Marker.SPHERE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = d['xy'][0], d['xy'][1], 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.r, m.color.g, m.color.a = 1.0, 0.3, 0.8
            arr.markers.append(m)
            if d['face']:
                a = Marker()
                a.header = m.header
                a.ns, a.id, a.type = 'victim', 2 * i + 1, Marker.ARROW
                c, n = d['face']['c'], d['face']['n']
                a.points = [Point(x=c[0], y=c[1], z=0.15), Point(x=c[0] + 0.4 * n[0], y=c[1] + 0.4 * n[1], z=0.15)]
                a.scale.x, a.scale.y, a.scale.z = 0.03, 0.06, 0.08
                a.color.g, a.color.b, a.color.a = 1.0, 0.2, 0.9
                arr.markers.append(a)
        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = VictimDetector()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
