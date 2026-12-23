"""victim box 위치 / 정면 계산 (numpy 만, ROS 없이 시험 가능). victim_detector.py 와 mission.py 가 씀.

좌표: 점은 map (x, y, z). 상자 옆면은 수직이라 위에서 보면 선분 -> XY 에서 직선 RANSAC 으로 면을 찾음.
면 법선 n 은 카메라 쪽(바깥)을 향하게 맞춤. 접근 목표 = 면 가운데 + n * standoff, 로봇 정면(카메라 쪽)이 -n.
"""
import math

import numpy as np


def deproject(mask, depth, K, depth_scale=0.001, min_d=0.2, max_d=5.0, stride=2):
    """세그 마스크 안 깊이 픽셀 -> optical 좌표 점 (N, 3) [오른쪽, 아래, 앞]. depth 는 color 에 정렬된 영상"""
    m = mask[::stride, ::stride]
    d = depth[::stride, ::stride].astype(np.float32) * depth_scale
    v, u = np.nonzero(m & (d > min_d) & (d < max_d))
    if len(u) == 0:
        return np.zeros((0, 3))
    z = d[v, u]
    u, v = u * stride, v * stride
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)


def ransac_line(xy, tol=0.02, iters=150, rng=None):
    """XY 점들에서 직선 하나. (점 p0, 방향 d(단위), 인라이어 bool) 또는 None"""
    n = len(xy)
    if n < 2:
        return None
    rng = rng or np.random.default_rng(0)
    best, best_cnt = None, 0
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        d = xy[j] - xy[i]
        L = np.hypot(*d)
        if L < 0.03:
            continue
        d = d / L
        off = xy - xy[i]
        dist = np.abs(off[:, 0] * d[1] - off[:, 1] * d[0])
        inl = dist < tol
        cnt = int(inl.sum())
        if cnt > best_cnt:
            best, best_cnt = inl, cnt
    if best is None:
        return None
    # 인라이어로 다시 맞춤 (PCA)
    pts = xy[best]
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    d = vt[0] / np.linalg.norm(vt[0])
    off = xy - c
    inl = np.abs(off[:, 0] * d[1] - off[:, 1] * d[0]) < tol
    return c, d, inl


def find_faces(xy, cam_xy, tol=0.02, min_pts=30, min_width=0.08, max_faces=3):
    """XY 점에서 옆면(선분) 들. [{'c': 면 가운데, 'n': 바깥 법선, 'width', 'pts', 'dist': 카메라까지}]"""
    faces = []
    rest = xy
    rng = np.random.default_rng(0)
    for _ in range(max_faces):
        if len(rest) < min_pts:
            break
        r = ransac_line(rest, tol=tol, rng=rng)
        if r is None:
            break
        c, d, inl = r
        if inl.sum() < min_pts:
            break
        pts = rest[inl]
        t = (pts - c) @ d
        lo, hi = np.percentile(t, 2), np.percentile(t, 98)     # 끝 몇 점은 잡음
        width = hi - lo
        mid = c + d * (lo + hi) / 2
        n = np.array([-d[1], d[0]])
        if n @ (np.asarray(cam_xy) - mid) < 0:                # 카메라 쪽을 향하게
            n = -n
        if width >= min_width:
            faces.append({'c': mid, 'n': n, 'width': float(width), 'pts': int(inl.sum()),
                          # 면 가운데까지 (직선까지 수직 거리로 하면 비스듬히 스친 옆면이 0 에 가까워져 뽑힘)
                          'dist': float(np.linalg.norm(np.asarray(cam_xy) - mid))})
        rest = rest[~inl]
    return faces


def front_face(faces, cam_xy):
    """'정면' 으로 쓸 면: 카메라에 가장 가까운 면 (열린 상자 안쪽 벽도 카메라를 향하므로 가까운 것 = 바깥 면).
    거리가 비슷하면(5 cm 안) 카메라를 더 정면으로 보는 면"""
    if not faces:
        return None
    dmin = min(f['dist'] for f in faces)
    near = [f for f in faces if f['dist'] <= dmin + 0.05]

    def facing(f):
        v = np.asarray(cam_xy) - f['c']
        return float(f['n'] @ v / max(1e-6, np.linalg.norm(v)))
    return max(near, key=facing)


def estimate(points, cam_xy, z_min, z_max, face_tol=0.02, min_face_pts=30):
    """map 점 (N, 3) -> {'xy': 상자 쪽 중앙값, 'face': 정면 또는 None, 'n_pts'} 또는 None (점 부족)"""
    if len(points) == 0:
        return None
    p = points[(points[:, 2] > z_min) & (points[:, 2] < z_max)]
    if len(p) < min_face_pts:
        return None
    xy = p[:, :2]
    faces = find_faces(xy, cam_xy, tol=face_tol, min_pts=min_face_pts)
    return {'xy': np.median(xy, axis=0), 'face': front_face(faces, cam_xy), 'faces': faces, 'n_pts': len(p)}


def approach_goal(target_xy, normal, standoff):
    """상자 면 앞 standoff 지점. (x, y, front_yaw): front_yaw = 로봇 정면(카메라 쪽)이 상자를 볼 때 방향"""
    n = np.asarray(normal, dtype=float)
    n = n / max(1e-9, np.linalg.norm(n))
    x, y = np.asarray(target_xy, dtype=float) + n * standoff
    return float(x), float(y), math.atan2(-n[1], -n[0])


def dominant_face(faces, tol_deg=20.0):
    """여러 번 본 면 중 가장 많이 지지받는 방향 (모서리에서 보면 프레임마다 다른 면을 고를 수 있어 평균 내면 대각선이 됨).
    (법선, 면 가운데) 또는 (None, None)"""
    if not faces:
        return None, None
    ns = np.array([f['n'] for f in faces], dtype=float)
    w = np.array([f['pts'] for f in faces], dtype=float)
    cos_tol = math.cos(math.radians(tol_deg))
    support = [(w * (ns @ n > cos_tol)).sum() for n in ns]
    sel = ns @ ns[int(np.argmax(support))] > cos_tol
    n = (ns[sel] * w[sel, None]).sum(axis=0)
    n /= np.linalg.norm(n)
    return n, np.median([faces[i]['c'] for i in np.nonzero(sel)[0]], axis=0)


def cluster(dets, radius=0.5):
    """검출 [{'xy', 'score', 'face'...}] 를 위치로 묶음 -> 묶음 목록 (많이 본 순).
    묶음: {'xy': 중앙값, 'hits', 'score': 평균, 'normal': 면 법선 평균 또는 None,
           'face_c': 면 가운데 중앙값 또는 None, 'members'}"""
    groups = []
    for d in dets:
        xy = np.asarray(d['xy'])
        for g in groups:
            if np.linalg.norm(g['sum'] / g['hits'] - xy) < radius:
                g['sum'] += xy
                g['hits'] += 1
                g['members'].append(d)
                break
        else:
            groups.append({'sum': xy.copy(), 'hits': 1, 'members': [d]})
    out = []
    for g in groups:
        m = g['members']
        normal, face_c = dominant_face([d['face'] for d in m if d.get('face')])
        out.append({'xy': np.median([d['xy'] for d in m], axis=0), 'hits': g['hits'],
                    'score': float(np.mean([d['score'] for d in m])), 'normal': normal,
                    'face_c': face_c, 'members': m})
    out.sort(key=lambda g: (g['hits'], g['score']), reverse=True)
    return out


def box_from_group(group, depth=0.0):
    """묶음(cluster) -> 상자 윗면 사각형 {'c': 중심, 'n': 본 면 법선, 'half': (면 쪽 반폭, 법선 쪽 반깊이)} 또는 None.
    면 폭 = 본 면 폭 중앙값, 깊이 = 수직인 면을 봤으면 그 폭, 아니면 depth (0 이면 정사각형으로 봄)"""
    n, c = group.get('normal'), group.get('face_c')
    if n is None or c is None:
        return None
    n = np.asarray(n, dtype=float)
    faces = [d['face'] for d in group['members'] if d.get('face')]
    para = [f['width'] for f in faces if abs(np.asarray(f['n']) @ n) > 0.9]
    perp = [f['width'] for f in faces if abs(np.asarray(f['n']) @ n) < 0.4]
    w = float(np.median(para)) if para else 0.3
    d = float(np.median(perp)) if perp else (depth if depth > 0.0 else w)
    return {'c': np.asarray(c, dtype=float) - n * d / 2, 'n': n, 'half': (w / 2, d / 2)}


def box_faces(box):
    """상자 네 면 [(면 가운데, 바깥 법선)], 0 번 = 본 면, 1 = 왼쪽(+90도), 2 = 뒤, 3 = 오른쪽"""
    n = box['n']
    t = np.array([-n[1], n[0]])
    hw, hd = box['half']
    return [(box['c'] + n * hd, n), (box['c'] + t * hw, t), (box['c'] - n * hd, -n), (box['c'] - t * hw, -t)]


def approach_clearance(obst_xy, box, anchor, normal, d_far, d_near, footprint, margin=0.1):
    """면 앞 접근 길(로봇 중심이 면에서 d_far -> d_near, 정면이 상자)을 로봇 외곽이 쓸고 가는 사각형에서
    가장 가까운 장애물까지 거리 (m, 장애물 없으면 inf). 상자 자체(사각형 + margin) 안 점은 뺌.
    footprint = (xmin, xmax, ymin, ymax) base_footprint 기준 (정면 = -x 가 상자 쪽, +x = 법선 쪽)"""
    p = np.asarray(obst_xy, dtype=float).reshape(-1, 2)
    if len(p) == 0:
        return float('inf')
    bn = box['n']
    bt = np.array([-bn[1], bn[0]])
    hw, hd = box['half']
    rel = p - box['c']
    inside = (np.abs(rel @ bt) < hw + margin) & (np.abs(rel @ bn) < hd + margin)
    p = p[~inside]
    if len(p) == 0:
        return float('inf')
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    t = np.array([-n[1], n[0]])
    rel = p - np.asarray(anchor, dtype=float)
    u, v = rel @ n, rel @ t
    xmin, xmax, ymin, ymax = footprint
    du = np.maximum.reduce([d_near + xmin - u, np.zeros_like(u), u - (d_far + xmax)])
    dv = np.maximum.reduce([ymin - v, np.zeros_like(v), v - ymax])
    return float(np.hypot(du, dv).min())


def choose_face(obst_xy, box, d_far, d_near, footprint, clear_ok, margin=0.1, robot_xy=None):
    """접근할 면 고르기: 본 면(0 번) 앞이 clear_ok 이상 비었으면 그대로. 아니면 clear_ok 이상인 면 중
    접근 지점이 로봇에서 가까운 면 (robot_xy 없으면 번호 순), 그런 면이 없으면 가장 빈 면 (본 면보다 나을 때만).
    (번호, [면마다 여유 m]) 반환"""
    faces = box_faces(box)
    clear = [approach_clearance(obst_xy, box, a, n, d_far, d_near, footprint, margin) for a, n in faces]
    if clear[0] >= clear_ok:
        return 0, clear
    ok = [k for k in range(len(faces)) if clear[k] >= clear_ok]
    if ok:
        if robot_xy is None:
            return ok[0], clear
        return min(ok, key=lambda k: np.linalg.norm(faces[k][0] + faces[k][1] * d_far - np.asarray(robot_xy))), clear
    best = int(np.argmax(clear))
    return (best if clear[best] > clear[0] else 0), clear


def next_face(clear, faces, tried, clear_ok, min_clear, d_far, robot_xy=None):
    """접근에 실패한 뒤 다음에 가 볼 면 번호 또는 None. tried = 이미 가 본 면.
    clear_ok 이상인 면 중 접근 지점이 로봇에서 가까운 면, 없으면 min_clear 이상인 면 중 가장 빈 면.
    clear 가 None (costmap 안 옴) 이면 여유를 모르므로 로봇에서 가까운 면"""
    left = [k for k in range(len(faces)) if k not in tried]
    if clear is not None:
        left = [k for k in left if clear[k] >= min_clear]
        ok = [k for k in left if clear[k] >= clear_ok]
        if left and not ok:
            return max(left, key=lambda k: clear[k])
        left = ok
    if not left:
        return None
    if robot_xy is None:
        return left[0]
    return min(left, key=lambda k: np.linalg.norm(faces[k][0] + faces[k][1] * d_far - np.asarray(robot_xy)))


def footprint_clearance(obst_xy, pose, footprint):
    """로봇 (x, y, yaw) 외곽에서 가장 가까운 장애물까지 거리 (m, 없으면 inf)"""
    p = np.asarray(obst_xy, dtype=float).reshape(-1, 2)
    if len(p) == 0:
        return float('inf')
    c, s = math.cos(pose[2]), math.sin(pose[2])
    b = (p - np.asarray(pose[:2], dtype=float)) @ np.array([[c, -s], [s, c]])
    xmin, xmax, ymin, ymax = footprint
    du = np.maximum.reduce([xmin - b[:, 0], np.zeros(len(b)), b[:, 0] - xmax])
    dv = np.maximum.reduce([ymin - b[:, 1], np.zeros(len(b)), b[:, 1] - ymax])
    return float(np.hypot(du, dv).min())


def strip_box(obst_xy, box, margin=0.1, slack=0.25, gap=0.08):
    """장애물 점에서 상자 자신을 뺌. 멀리서 잰 상자 위치는 20 cm 쯤 어긋날 수 있어 사각형 + margin 만으로는
    상자 자신이 장애물로 남아 네 면이 다 막힌 것으로 나옴 (2026-12-23). 추정 사각형 + margin 에 걸친 덩어리
    (gap 안으로 이어진 점들)가 상자만 한 크기 (변 + slack 이하) 면 덩어리째 상자로 봄. 더 크면 (벽, 테이블에 붙음) 사각형 안만"""
    p = np.asarray(obst_xy, dtype=float).reshape(-1, 2)
    if len(p) == 0:
        return p
    n = box['n']
    rel = p - box['c']
    a, b = np.abs(rel @ np.array([-n[1], n[0]])), np.abs(rel @ n)
    hw, hd = box['half']
    inside = (a < hw + margin) & (b < hd + margin)
    drop = inside.copy()
    todo = list(np.nonzero(inside)[0])
    seen = np.zeros(len(p), dtype=bool)
    limit = 2 * max(hw, hd) + slack
    while todo:
        i = todo.pop()
        if seen[i]:
            continue
        blob, stack = [], [i]
        seen[i] = True
        while stack:
            j = stack.pop()
            blob.append(j)
            near = np.nonzero(~seen & (np.abs(p - p[j]).max(axis=1) < gap))[0]
            seen[near] = True
            stack.extend(near)
        q = p[blob]
        if np.linalg.norm(q.max(axis=0) - q.min(axis=0)) <= limit * 1.3:
            drop[blob] = True
    return p[~drop]


def approach_blocker(obst_xy, anchor, normal, d_far, d_near, footprint):
    """접근 길에서 가장 가까운 장애물 점 (로그용) 또는 None"""
    p = np.asarray(obst_xy, dtype=float).reshape(-1, 2)
    if len(p) == 0:
        return None
    n = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
    t = np.array([-n[1], n[0]])
    rel = p - np.asarray(anchor, dtype=float)
    u, v = rel @ n, rel @ t
    xmin, xmax, ymin, ymax = footprint
    du = np.maximum.reduce([d_near + xmin - u, np.zeros_like(u), u - (d_far + xmax)])
    dv = np.maximum.reduce([ymin - v, np.zeros_like(v), v - ymax])
    return p[int(np.argmin(np.hypot(du, dv)))]


def lidar_box_counts(xy, z, lidar_xy, lidar_z, box_xy, half=0.15, reach=0.45):
    """라이다 한 장에서 상자 자리에 대한 증거 (맞은 점, 뚫고 지나간 빔, 앞에서 막힌 빔) 수.
    xy (N, 2) map, z (N,) 바닥 위 높이, lidar_xy map, lidar_z 바닥 위. 상자 추정이 20 cm 쯤 어긋날 수 있어 reach 는 넉넉히"""
    xy, z = np.asarray(xy, dtype=float), np.asarray(z, dtype=float)
    o, b = np.asarray(lidar_xy, dtype=float), np.asarray(box_xy, dtype=float)
    hits = int(((np.linalg.norm(xy - b, axis=1) < reach) & (z > 0.07) & (z < 0.6)).sum())
    d = np.linalg.norm(b - o)
    if d < 0.3:
        return hits, 0, 0
    u = (b - o) / d
    rel = xy - o
    along, side = rel @ u, rel @ np.array([-u[1], u[0]])
    ok = along > 0.05
    k = d / np.where(ok, along, 1.0)
    at = lidar_z + (z - lidar_z) * k                # 이 빔이 상자 거리에서 지나는 높이
    aim = ok & (np.abs(side * k) < half) & (at > 0.07) & (at < 0.22)      # 상자가 있었으면 맞았을 빔
    return hits, int((aim & (along > d + reach)).sum()), int((aim & (along < d - reach)).sum())


def lidar_box_state(counts, min_hits=5, min_pass=10):
    """최근 몇 장의 lidar_box_counts 목록 -> 'here' (뭔가 있음, 상자인지는 모름) / 'empty' (빔이 그 자리를 뚫고 지나감 =
    비었다는 직접 증거) / 'unknown' (앞이 가렸거나 빔이 모자람). 조금이라도 맞은 점이 있으면 empty 로 안 봄"""
    if not counts:
        return 'unknown'
    h, p, b = (sum(c[i] for c in counts) for i in range(3))
    if h >= min_hits:
        return 'here'
    return 'empty' if p >= min_pass and b < 0.3 * (p + b) and h <= 1 else 'unknown'
