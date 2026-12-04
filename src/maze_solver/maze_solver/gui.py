"""Desktop window for the maze solver (PyQt5): maze cells + SLAM map + lidar, camera, sensors, controls.

Parameter `mode`: flood (mode 1, /maze_solver) or frontier (mode 2, /maze_explorer)."""
import json
import math
import signal
import sys

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QMainWindow,
                             QPushButton, QSizePolicy, QVBoxLayout, QWidget)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .record import FfmpegWriter, RunClip

BG, PANEL, LINE, TEXT, MUTED = '#0f1216', '#171b21', '#2a313b', '#e6e9ee', '#8b95a3'
ACCENT, OK, WARN, BAD = '#4cc2ff', '#3ecf8e', '#f5b942', '#ff5d5d'
START_COLOR, GOAL_COLOR = '#ff3b3b', '#2ee66b'
PHASE = {'idle': ('대기', MUTED), 'sensing': ('벽 확인', ACCENT), 'turning': ('회전', ACCENT),
         'driving': ('이동', ACCENT), 'paused': ('일시정지', WARN), 'done': ('도착', OK), 'failed': ('실패', BAD),
         'exploring': ('프런티어 탐색', ACCENT), 'to_goal': ('도착점으로 이동', OK),
         'returning': ('출발점 복귀', WARN), 'resetting': ('맵 초기화', WARN)}
FRONTIER = '#b48cff'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RosSide(Node):
    def __init__(self):
        super().__init__('maze_gui')
        self.mode = self.declare_parameter('mode', 'flood').value
        self.record = self.declare_parameter('record', '').value  # mp4 path: record this window for one run
        self.state = None
        self.plan = []
        self.green_px = 0
        self.map_img = None      # (QImage, info)
        self.scan_pts = []
        self.scan_dirs = {}
        self.frame = None
        self.odom = None
        self.frame_count = 0
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.lidar_yaw = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        ns = '/maze_explorer' if self.mode == 'frontier' else '/maze_solver'
        self.ns = ns
        self.create_subscription(String, f'{ns}/state', self.on_state, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        names = ('start', 'pause', 'restart') if self.mode == 'frontier' else ('start', 'pause', 'reset', 'replay', 'restart')
        self.srv_clients = {n: self.create_client(Trigger, f'{ns}/{n}') for n in names}

    def call(self, name, done):
        cli = self.srv_clients[name]
        if not cli.service_is_ready():
            return done(False, f'{self.ns} 노드가 없습니다')
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: done(f.result().success, f.result().message))

    def on_state(self, msg):
        self.state = json.loads(msg.data)

    def on_plan(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.plan = pts[::max(1, len(pts) // 300)]

    def on_odom(self, msg):
        self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_map(self, msg):
        i = msg.info
        a = np.asarray(msg.data, np.int16).reshape(i.height, i.width)
        img = np.full(a.shape, 22, np.uint8)
        img[(a >= 0) & (a < 25)] = 38
        occ = a >= 25
        img[occ] = (90 + np.clip(a[occ], 25, 100)).astype(np.uint8)
        img = np.ascontiguousarray(img[::-1])
        q = QImage(img.data, img.shape[1], img.shape[0], img.shape[1], QImage.Format_Grayscale8).copy()
        self.map_img = (q, i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height)

    def lookup(self, target, source):
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def on_scan(self, msg):
        if self.lidar_yaw is None:
            m = self.lookup('base_footprint', msg.header.frame_id)
            if m is None:
                return
            self.lidar_yaw = m[2]
        r = np.asarray(msg.ranges, np.float32)
        ang = msg.angle_min + np.arange(len(r), dtype=np.float32) * msg.angle_increment
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        base = np.arctan2(np.sin(ang + self.lidar_yaw), np.cos(ang + self.lidar_yaw))
        dirs = {}
        for name, deg in (('front', 0), ('left', 90), ('back', 180), ('right', -90)):
            sel = ok & (np.abs(np.arctan2(np.sin(base - math.radians(deg)), np.cos(base - math.radians(deg))))
                        <= math.radians(10))
            dirs[name] = float(r[sel].min()) if sel.any() else None
        dirs['min'] = float(r[ok].min()) if ok.any() else None
        self.scan_dirs = dirs
        p = self.lookup('map', msg.header.frame_id)
        if p is not None:
            x0, y0, th = p
            self.scan_pts = list(zip((x0 + r[ok] * np.cos(ang[ok] + th)).tolist(),
                                     (y0 + r[ok] * np.sin(ang[ok] + th)).tolist()))

    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        fmt = QImage.Format_RGB888 if msg.encoding == 'rgb8' else QImage.Format_BGR888
        if self.mode == 'frontier':
            # outline what the explorer treats as the green goal (same HSV range as explorer.py)
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            img = np.ascontiguousarray(img.reshape(msg.height, msg.width, 3))
            hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8' else cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, (45, 120, 60), (85, 255, 255))
            self.green_px = int(cv2.countNonZero(mask))
            if self.green_px:
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                color = (255, 230, 0) if msg.encoding == 'rgb8' else (0, 230, 255)
                cv2.drawContours(img, contours, -1, color, 3)
            self.frame = QImage(img.data, msg.width, msg.height, msg.width * 3, fmt).copy()
        else:
            self.frame = QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt).copy()
        self.frame_count += 1


class MazeView(QWidget):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.setMinimumSize(520, 520)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def paintEvent(self, _):
        st, ros = self.ros.state, self.ros
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#0b0d10'))
        rows, cols, cell = (st['rows'], st['cols'], st['cell']) if st else (4, 4, 0.5)
        # world bounds of the maze: x [-cell/2, (cols-0.5)*cell], y [-(rows-0.5)*cell, cell/2]
        x0, x1 = -cell / 2 - 0.1, (cols - 0.5) * cell + 0.1
        y0, y1 = -(rows - 0.5) * cell - 0.1, cell / 2 + 0.1
        s = min(self.width() / (x1 - x0), self.height() / (y1 - y0))
        ox = (self.width() - (x1 - x0) * s) / 2
        oy = (self.height() - (y1 - y0) * s) / 2

        def w2s(x, y):
            return QPointF(ox + (x - x0) * s, oy + (y1 - y) * s)

        # SLAM map underneath
        if ros.map_img:
            img, res, mx, my, w, h = ros.map_img
            tl = w2s(mx, my + h * res)
            p.setOpacity(0.9)
            p.drawImage(QRectF(tl.x(), tl.y(), w * res * s, h * res * s), img)
            p.setOpacity(1.0)
        if st:
            font = QFont(); font.setPointSize(max(8, int(s * cell * 0.09)))
            p.setFont(font)
            for r in range(rows):
                for c in range(cols):
                    cx, cy = c * cell, -r * cell
                    rect = QRectF(w2s(cx - cell / 2, cy + cell / 2), w2s(cx + cell / 2, cy - cell / 2))
                    if st['visited'][r][c]:
                        p.fillRect(rect.adjusted(3, 3, -3, -3), QColor(76, 194, 255, 28))
                    # start = red, goal = green
                    mark = (START_COLOR, '출발 S') if (r, c) == (0, 0) else \
                        (GOAL_COLOR, '도착 G') if [r, c] == st['goal'] else None
                    if mark:
                        fill = QColor(mark[0]); fill.setAlpha(70)
                        p.fillRect(rect.adjusted(3, 3, -3, -3), fill)
                        p.setPen(QPen(QColor(mark[0]), 2))
                        p.setBrush(Qt.NoBrush)
                        p.drawRect(rect.adjusted(4, 4, -4, -4))
                    d = st['dist'][r][c]
                    p.setPen(QColor(MUTED))
                    p.drawText(rect.adjusted(8, 6, -8, -6), Qt.AlignRight | Qt.AlignTop, '∞' if d is None else str(d))
                    if mark:
                        p.setPen(QColor(mark[0]))
                        p.drawText(rect.adjusted(8, 6, -8, -6), Qt.AlignLeft | Qt.AlignTop, mark[1])
            # walls: known wall = bright, unknown = faint dotted, open = nothing
            for r in range(rows):
                for c in range(cols):
                    cx, cy = c * cell, -r * cell
                    h = cell / 2
                    seg = {0: ((cx - h, cy + h), (cx + h, cy + h)), 1: ((cx + h, cy + h), (cx + h, cy - h)),
                           2: ((cx - h, cy - h), (cx + h, cy - h)), 3: ((cx - h, cy + h), (cx - h, cy - h))}
                    for d in range(4):
                        v = st['walls'][r][c][d]
                        if v == 0:
                            continue
                        if v == 1:
                            p.setPen(QPen(QColor(WARN), 5, Qt.SolidLine, Qt.RoundCap))
                        else:
                            p.setPen(QPen(QColor(60, 68, 80), 1, Qt.DotLine))
                        a, b = seg[d]
                        p.drawLine(w2s(*a), w2s(*b))
            # shortest known path
            if st['best']:
                path = QPainterPath(w2s(0, 0))
                for r, c in st['best']:
                    path.lineTo(w2s(c * cell, -r * cell))
                p.setPen(QPen(QColor(OK), 3, Qt.DashLine))
                p.setBrush(Qt.NoBrush)
                p.drawPath(path)
            # trail
            if len(st['trail']) > 1:
                path = QPainterPath(w2s(*st['trail'][0]))
                for x, y in st['trail'][1:]:
                    path.lineTo(w2s(x, y))
                p.setPen(QPen(QColor(ACCENT), 2))
                p.setBrush(Qt.NoBrush)
                p.drawPath(path)
            if st['target'] and st['phase'] in ('turning', 'driving', 'sensing'):
                tr, tc = st['target']
                p.setPen(QPen(QColor(WARN), 2))
                p.drawEllipse(w2s(tc * cell, -tr * cell), cell * s * 0.12, cell * s * 0.12)
        # lidar
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#ff4d6d'))
        for x, y in ros.scan_pts:
            q = w2s(x, y)
            p.drawRect(QRectF(q.x() - 1.5, q.y() - 1.5, 3, 3))
        # robot
        pose = st and st['pose']
        if pose:
            c = w2s(pose[0], pose[1])
            p.save()
            p.translate(c)
            p.rotate(-math.degrees(pose[2]))
            k = s
            p.setPen(QPen(QColor(ACCENT), 2))
            p.setBrush(QColor(76, 194, 255, 60))
            p.drawRect(QRectF(-0.06 * k, -0.06 * k, 0.12 * k, 0.12 * k))
            p.setBrush(QColor(ACCENT))
            p.drawPolygon(QPolygonF([QPointF(0.1 * k, 0), QPointF(0.02 * k, 0.045 * k), QPointF(0.02 * k, -0.045 * k)]))
            p.restore()
        p.end()


class FrontierView(QWidget):
    """Mode 2: SLAM map, frontiers, chosen target, Nav2 path, trail, start/goal tiles, lidar, robot."""

    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.setMinimumSize(520, 520)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def paintEvent(self, _):
        st, ros = self.ros.state, self.ros
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#0b0d10'))
        # view = known map area (grows while exploring), at least 2.4 m around the start
        xs, ys = [-0.4, 2.0], [-2.0, 0.4]
        if ros.map_img:
            _, res, mx, my, w, h = ros.map_img
            xs += [mx, mx + w * res]
            ys += [my, my + h * res]
        x0, x1, y0, y1 = min(xs) - 0.1, max(xs) + 0.1, min(ys) - 0.1, max(ys) + 0.1
        s = min(self.width() / (x1 - x0), self.height() / (y1 - y0))
        ox = (self.width() - (x1 - x0) * s) / 2
        oy = (self.height() - (y1 - y0) * s) / 2

        def w2s(x, y):
            return QPointF(ox + (x - x0) * s, oy + (y1 - y) * s)

        def square(x, y, size, color, alpha, label_text=None):
            c = QColor(color); c.setAlpha(alpha)
            r = QRectF(w2s(x - size / 2, y + size / 2), w2s(x + size / 2, y - size / 2))
            p.fillRect(r, c)
            p.setPen(QPen(QColor(color), 2)); p.setBrush(Qt.NoBrush); p.drawRect(r)
            if label_text:
                p.setPen(QColor(color)); p.drawText(r.adjusted(5, 3, -5, -3), Qt.AlignLeft | Qt.AlignTop, label_text)

        if ros.map_img:
            img, res, mx, my, w, h = ros.map_img
            tl = w2s(mx, my + h * res)
            p.drawImage(QRectF(tl.x(), tl.y(), w * res * s, h * res * s), img)
        # 0.5 m reference grid
        p.setPen(QPen(QColor(40, 46, 56), 1, Qt.DotLine))
        gx = math.floor(x0 / 0.5) * 0.5
        while gx <= x1:
            p.drawLine(w2s(gx, y0), w2s(gx, y1)); gx += 0.5
        gy = math.floor(y0 / 0.5) * 0.5
        while gy <= y1:
            p.drawLine(w2s(x0, gy), w2s(x1, gy)); gy += 0.5
        if st:
            if st['start']:
                square(st['start'][0], st['start'][1], 0.44, START_COLOR, 60, '출발')
            if st['tile']:
                square(st['tile']['x'], st['tile']['y'], 0.44, GOAL_COLOR, 70, '도착 (카메라 추정)')
            # frontier cells and clusters
            p.setPen(Qt.NoPen); p.setBrush(QColor(FRONTIER))
            for x, y in st['frontier_pts']:
                q = w2s(x, y); p.drawRect(QRectF(q.x() - 1.5, q.y() - 1.5, 3, 3))
            for i, c in enumerate(st['frontiers']):
                q = w2s(*c['goal'])
                p.setPen(QPen(QColor(FRONTIER), 2)); p.setBrush(QColor(180, 140, 255, 50))
                p.drawEllipse(q, 9, 9)
                p.setPen(QColor(TEXT)); p.drawText(QRectF(q.x() - 9, q.y() - 9, 18, 18), Qt.AlignCenter, str(i + 1))
            for x, y in st['blacklist']:
                q = w2s(x, y); p.setPen(QPen(QColor(BAD), 2))
                p.drawLine(q + QPointF(-6, -6), q + QPointF(6, 6)); p.drawLine(q + QPointF(-6, 6), q + QPointF(6, -6))
        # Nav2 plan
        if len(ros.plan) > 1 and st and st['target']:
            path = QPainterPath(w2s(*ros.plan[0]))
            for x, y in ros.plan[1:]:
                path.lineTo(w2s(x, y))
            p.setPen(QPen(QColor(OK), 2, Qt.DashLine)); p.setBrush(Qt.NoBrush); p.drawPath(path)
        if st and len(st['trail']) > 1:
            path = QPainterPath(w2s(*st['trail'][0]))
            for x, y in st['trail'][1:]:
                path.lineTo(w2s(x, y))
            p.setPen(QPen(QColor(ACCENT), 2)); p.setBrush(Qt.NoBrush); p.drawPath(path)
        if st and st['target']:
            q = w2s(*st['target'])
            p.setPen(QPen(QColor(WARN), 3)); p.setBrush(Qt.NoBrush); p.drawEllipse(q, 13, 13)
        p.setPen(Qt.NoPen); p.setBrush(QColor('#ff4d6d'))
        for x, y in ros.scan_pts:
            q = w2s(x, y); p.drawRect(QRectF(q.x() - 1.5, q.y() - 1.5, 3, 3))
        pose = st and st['pose']
        if pose:
            p.save(); p.translate(w2s(pose[0], pose[1])); p.rotate(-math.degrees(pose[2]))
            p.setPen(QPen(QColor(ACCENT), 2)); p.setBrush(QColor(76, 194, 255, 60))
            p.drawRect(QRectF(-0.06 * s, -0.06 * s, 0.12 * s, 0.12 * s))
            p.setBrush(QColor(ACCENT))
            p.drawPolygon(QPolygonF([QPointF(0.1 * s, 0), QPointF(0.02 * s, 0.045 * s), QPointF(0.02 * s, -0.045 * s)]))
            p.restore()
        p.end()


def label(text='—', color=TEXT, size=10, bold=False):
    l = QLabel(text)
    l.setStyleSheet(f'color:{color}; font-size:{size}pt; {"font-weight:600;" if bold else ""}')
    return l


class Card(QFrame):
    def __init__(self, title):
        super().__init__()
        self.setStyleSheet(f'QFrame#card {{ background:{PANEL}; border:1px solid {LINE}; border-radius:10px; }}')
        self.setObjectName('card')
        self.box = QVBoxLayout(self)
        self.box.setContentsMargins(12, 10, 12, 12)
        t = label(title.upper(), MUTED, 8, True)
        self.box.addWidget(t)


class Window(QMainWindow):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.last_frames, self.cam_hz = 0, 0.0
        self.frontier = ros.mode == 'frontier'
        self.setWindowTitle('Pinky Maze — 모드 2 프런티어 탐색' if self.frontier else 'Pinky Maze — 모드 1 플러드필')
        self.resize(1280, 780)
        self.setStyleSheet(f'QMainWindow, QWidget {{ background:{BG}; color:{TEXT}; }}'
                           f'QPushButton {{ background:#1d222a; border:1px solid {LINE}; border-radius:7px;'
                           f' padding:8px 14px; font-size:10pt; }} QPushButton:hover {{ border-color:#3c4654; }}')
        root = QWidget(); self.setCentralWidget(root)
        lay = QHBoxLayout(root); lay.setContentsMargins(14, 14, 14, 14); lay.setSpacing(14)

        if self.frontier:
            left = Card('모드 2 · SLAM 맵 · 프런티어 · Nav2 경로 · 라이다')
            self.view = FrontierView(ros)
            items = (('출발', START_COLOR), ('도착(카메라)', GOAL_COLOR), ('프런티어', FRONTIER), ('현재 목표', WARN),
                     ('Nav2 경로', OK), ('지나온 궤적', ACCENT), ('라이다', '#ff4d6d'))
            note = '번호 = 가까운 순서 · ✕ = 갈 수 없어 제외'
        else:
            left = Card('모드 1 · 미로 · 발견한 벽 · 플러드필 거리 · SLAM 맵 · 라이다')
            self.view = MazeView(ros)
            items = (('출발', START_COLOR), ('도착', GOAL_COLOR), ('확인된 벽', WARN),
                     ('지나온 궤적', ACCENT), ('최단 경로', OK), ('라이다', '#ff4d6d'))
            note = '숫자 = 도착점까지 칸 수 (모르는 벽은 열려 있다고 가정)'
        left.box.addWidget(self.view, 1)
        legend = QHBoxLayout()
        for text, color in items:
            legend.addWidget(label(f'■ {text}', color, 9))
        legend.addWidget(label(note, MUTED, 9))
        legend.addStretch()
        left.box.addLayout(legend)
        lay.addWidget(left, 3)

        right = QVBoxLayout(); right.setSpacing(14)
        cam = Card('전방 카메라')
        self.cam = QLabel(); self.cam.setMinimumSize(400, 225); self.cam.setAlignment(Qt.AlignCenter)
        self.cam.setStyleSheet('background:#0b0d10; border-radius:8px;')
        cam.box.addWidget(self.cam)
        right.addWidget(cam)

        status = Card('상태')
        self.phase = label('—', ACCENT, 16, True)
        self.msg = label('—', TEXT, 10); self.msg.setWordWrap(True)
        status.box.addWidget(self.phase); status.box.addWidget(self.msg)
        g = QGridLayout(); g.setVerticalSpacing(4)
        self.vals = {}
        first = [('frontiers', '프런티어 / 제외'), ('moves', '주행 거리 · Nav2 목표 수'), ('elapsed', '경과 시간'),
                 ('green', '카메라 초록 픽셀')] if self.frontier else \
                [('cell', '현재 칸 → 목표 칸'), ('moves', '이동 칸 수'), ('elapsed', '경과 시간')]
        rows = first + [
                ('pose', '위치 (SLAM map)'), ('vel', '속도 v / ω'),
                ('lidar', '라이다 앞 / 좌 / 뒤 / 우'), ('lmin', '라이다 최소 거리'), ('cam', '카메라')]
        for i, (k, t) in enumerate(rows):
            g.addWidget(label(t, MUTED, 10), i, 0)
            self.vals[k] = label('—', TEXT, 10)
            self.vals[k].setAlignment(Qt.AlignRight)
            g.addWidget(self.vals[k], i, 1)
        status.box.addLayout(g)
        right.addWidget(status)

        ctl = Card('조작')
        b = QHBoxLayout()
        restart = QPushButton('⟲ 처음부터 다시 시작')
        restart.setToolTip('출발점으로 돌아간 뒤 SLAM 맵을 지우고 처음부터 다시 탐색' if self.frontier
                           else '출발점으로 돌아간 뒤 벽 정보를 지우고 처음부터 다시 탐색')
        restart.setStyleSheet(f'background:#3a1a1a; border:1px solid {START_COLOR}; color:#ffd0d0;'
                              ' font-size:11pt; font-weight:600; padding:10px;')
        restart.clicked.connect(lambda: self.ros.call('restart', self.on_reply))
        ctl.box.addWidget(restart)
        buttons = (('▶ 시작', 'start'), ('❚❚ 일시정지', 'pause')) if self.frontier else \
            (('▶ 시작', 'start'), ('❚❚ 일시정지', 'pause'), ('↺ 벽 정보 초기화', 'reset'), ('⚑ 최단 경로 다시 달리기', 'replay'))
        for text, name in buttons:
            btn = QPushButton(text)
            btn.clicked.connect(lambda _, n=name: self.ros.call(n, self.on_reply))
            b.addWidget(btn)
        ctl.box.addLayout(b)
        self.reply = label('', MUTED, 9)
        ctl.box.addWidget(self.reply)
        right.addWidget(ctl)
        right.addStretch()
        lay.addLayout(right, 2)

        self.timer = QTimer(self); self.timer.timeout.connect(self.tick); self.timer.start(30)
        self.slow = QTimer(self); self.slow.timeout.connect(self.measure); self.slow.start(1000)
        self.clip = self.writer = None
        if ros.record:
            self.clip, self.rec_size = RunClip(30), (1280, 780)
            self.setFixedSize(*self.rec_size)
            self.rec_timer = QTimer(self); self.rec_timer.timeout.connect(self.record_frame); self.rec_timer.start(15)

    def record_frame(self):
        """Grab this window once per 1/30 s of simulation time while the run is on (see record.py)."""
        st = self.ros.state
        n = self.clip.frames_due(self.ros.get_clock().now().nanoseconds * 1e-9, st and st['phase'])
        if n:
            if self.writer is None:
                self.writer = FfmpegWriter(self.ros.record, *self.rec_size, 30)
                self.ros.get_logger().info('recording window')
            img = self.grab().toImage().scaled(*self.rec_size).convertToFormat(QImage.Format_RGB888)
            w, h = img.width(), img.height()
            arr = np.frombuffer(img.constBits().asstring(img.bytesPerLine() * h), np.uint8)
            self.writer.write(arr.reshape(h, img.bytesPerLine())[:, :w * 3].reshape(h, w, 3), n)
        if self.clip.finished and self.writer is not None:
            self.writer.close()
            self.writer = None
            self.rec_timer.stop()
            self.ros.get_logger().info(f'saved {self.ros.record} ({self.clip.duration:.1f} s)')

    def on_reply(self, ok, message):
        self.reply.setText(('✓ ' if ok else '✗ ') + message)

    def measure(self):
        self.cam_hz = self.ros.frame_count - self.last_frames
        self.last_frames = self.ros.frame_count

    def tick(self):
        for _ in range(20):
            rclpy.spin_once(self.ros, timeout_sec=0)
        st, v = self.ros.state, self.vals
        if st:
            name, color = PHASE.get(st['phase'], (st['phase'], TEXT))
            if self.frontier:
                self.phase.setText(name)
                v['frontiers'].setText(f"{len(st['frontiers'])}개 / {len(st['blacklist'])}개")
                v['moves'].setText(f"{st['travelled']:.2f} m · {st['goals']}회")
            else:
                mode = {'replay': '최단 경로 주행', 'return': '출발점 복귀'}.get(st['mode'], '탐색')
                self.phase.setText(f'{mode} · {name}')
                v['cell'].setText(f"{tuple(st['cur']) if st['cur'] else '—'} → {tuple(st['target']) if st['target'] else '—'}")
                v['moves'].setText(str(st['moves']))
            self.phase.setStyleSheet(f'color:{color}; font-size:16pt; font-weight:600;')
            self.msg.setText(st['msg'])
            v['elapsed'].setText('—' if st['elapsed'] is None else f"{st['elapsed']:.1f} s")
            pz = st['pose']
            v['pose'].setText('—' if not pz else f'{pz[0]:.2f}, {pz[1]:.2f}, {math.degrees(pz[2]):.0f}°')
        if self.ros.odom:
            v['vel'].setText(f'{self.ros.odom[0]:.2f} m/s / {self.ros.odom[1]:.2f} rad/s')
        d = self.ros.scan_dirs
        if d:
            f = lambda x: '—' if x is None else f'{x:.2f}'
            v['lidar'].setText(' / '.join(f(d[k]) for k in ('front', 'left', 'back', 'right')))
            mn = d['min']
            v['lmin'].setText(f(mn))
            v['lmin'].setStyleSheet(f"color:{BAD if mn is not None and mn < 0.12 else TEXT}; font-size:10pt;")
        v['cam'].setText(f'{self.cam_hz:.0f} Hz')
        if self.frontier:
            v['green'].setText(f'{self.ros.green_px} px' + (' (감지)' if self.ros.green_px >= 120 else ''))
            v['green'].setStyleSheet(f"color:{GOAL_COLOR if self.ros.green_px >= 120 else TEXT}; font-size:10pt;")
        if self.ros.frame is not None:
            self.cam.setPixmap(QPixmap.fromImage(self.ros.frame).scaled(
                self.cam.width(), self.cam.height(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
        self.view.update()


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    ros = RosSide()
    w = Window(ros)
    w.show()
    # Ctrl+C / launch shutdown: Python runs the handler on the next QTimer tick
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    code = app.exec_()
    if w.writer is not None:
        w.writer.close()
    ros.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
