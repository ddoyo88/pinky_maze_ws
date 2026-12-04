"""Maze dashboard: one ROS node + a small HTTP server (stdlib only, no Flask).

HTTP API
  GET  /                  dashboard page
  GET  /api/state         robot, sensors, Nav2, topic rates (JSON, poll ~10 Hz)
  GET  /api/map.png       occupancy grid as PNG (row 0 = top = max y)
  GET  /stream.mjpg       front camera as MJPEG
  POST /api/cmd_vel       {"v": m/s, "w": rad/s}   (send at ~10 Hz while held; stops after 0.4 s)
  POST /api/stop
  POST /api/goal          {"x", "y", "yaw"}        Nav2 NavigateToPose in the map frame
  POST /api/cancel
  POST /api/initial_pose  {"x", "y", "yaw"}        /initialpose for AMCL
  POST /api/initial_pose_gt                        /initialpose from /ground_truth (simulator only;
                                                   assumes the map frame matches the sim world)
  POST /api/save_map      {"name"}                 map_saver_cli -> <map_dir>/<name>.yaml/.pgm
"""
import json
import math
import re
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

WHEEL_RADIUS = 0.028
MAX_V, MAX_W = 0.25, 1.5
TELEOP_TIMEOUT = 0.4
NAV_STATUS = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled',
              GoalStatus.STATUS_ABORTED: 'aborted'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_z(yaw):
    return {'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)}


def r3(v):
    return None if v is None or not math.isfinite(v) else round(v, 3)


class RateMeter:
    """Messages per second over the last 2 s (wall clock)."""

    def __init__(self):
        self.stamps = deque(maxlen=400)
        self.last = None

    def tick(self):
        self.last = time.monotonic()
        self.stamps.append(self.last)

    def hz(self):
        now = time.monotonic()
        while self.stamps and now - self.stamps[0] > 2.0:
            self.stamps.popleft()
        return round(len(self.stamps) / 2.0, 1)

    def age(self):
        return None if self.last is None else round(time.monotonic() - self.last, 1)


class Dashboard(Node):
    def __init__(self):
        super().__init__('maze_dashboard')
        self.declare_parameter('port', 8080)
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('map_dir', '')
        share = Path(get_package_share_directory('maze_dashboard'))
        self.web_dir = share / 'web'
        map_dir = self.get_parameter('map_dir').value
        # install/maze_dashboard/share/maze_dashboard -> workspace root is 4 levels up
        self.map_dir = Path(map_dir).expanduser() if map_dir else share.parents[3] / 'maps'

        self.lock = threading.Lock()
        self.rates = {k: RateMeter() for k in ('scan', 'odom', 'camera', 'joint_states', 'map', 'plan')}
        self.odom = self.gt = self.wheels = self.scan = None
        self.path = []
        self.map_msg, self.map_version, self.map_png = None, 0, (None, b'')
        self.frame = None
        self.frame_cond = threading.Condition()
        self.frame_id = 0
        self.cmd = {'v': 0.0, 'w': 0.0}
        self.last_cmd_time = 0.0
        self.teleop_active = False
        self.nav = {'status': 'idle', 'goal': None, 'distance': None, 'eta': None, 'recoveries': 0, 'time': None}
        self.goal_handle = None
        self.goal_seq = 0
        self.events = deque(maxlen=30)
        self.lidar_yaw = None  # rplidar_link yaw on base_footprint

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(PoseStamped, '/ground_truth', self.on_gt, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(PathMsg, '/plan', self.on_plan, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(0.1, self.teleop_watchdog)
        self.log('대시보드 시작')

    # ---------------------------------------------------------------- helpers
    def log(self, text):
        with self.lock:
            self.events.appendleft({'t': time.strftime('%H:%M:%S'), 'msg': text})
        self.get_logger().info(text)

    def lookup(self, target, source):
        """(x, y, yaw) of `source` in `target`, or None."""
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def fixed_frame(self):
        return 'map' if self.tf.can_transform('map', 'base_footprint', Time()) else 'odom'

    # ---------------------------------------------------------------- callbacks
    def on_scan(self, msg):
        self.rates['scan'].tick()
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(len(r), dtype=np.float32) * msg.angle_increment
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        if self.lidar_yaw is None:
            mount = self.lookup('base_footprint', msg.header.frame_id)
            if mount is None:
                return
            self.lidar_yaw = mount[2]
        base_ang = np.arctan2(np.sin(ang + self.lidar_yaw), np.cos(ang + self.lidar_yaw))

        def toward(deg, half=10):
            sel = valid & (np.abs(np.arctan2(np.sin(base_ang - math.radians(deg)),
                                             np.cos(base_ang - math.radians(deg)))) <= math.radians(half))
            return float(r[sel].min()) if sel.any() else None

        summary = {'n': int(valid.sum()), 'front': toward(0), 'left': toward(90),
                   'back': toward(180), 'right': toward(-90), 'min': None, 'min_deg': None, 'pts': []}
        if valid.any():
            i = int(np.argmin(np.where(valid, r, np.inf)))
            summary['min'], summary['min_deg'] = float(r[i]), round(math.degrees(base_ang[i]))
        # points in the fixed frame for the map overlay
        frame = self.fixed_frame()
        pose = self.lookup(frame, msg.header.frame_id)
        if pose is not None:
            x0, y0, th = pose
            rv, av = r[valid], ang[valid]
            px = x0 + rv * np.cos(av + th)
            py = y0 + rv * np.sin(av + th)
            summary['pts'] = np.round(np.column_stack((px, py)), 3).tolist()
            summary['frame'] = frame
        with self.lock:
            self.scan = summary

    def on_odom(self, msg):
        self.rates['odom'].tick()
        p, tw = msg.pose.pose, msg.twist.twist
        with self.lock:
            self.odom = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation),
                         'v': tw.linear.x, 'w': tw.angular.z}

    def on_gt(self, msg):
        p = msg.pose
        with self.lock:
            self.gt = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation)}

    def on_joints(self, msg):
        self.rates['joint_states'].tick()
        named = dict(zip(msg.name, range(len(msg.name))))
        if 'l_wheel_joint' not in named or 'r_wheel_joint' not in named:
            return
        li, ri = named['l_wheel_joint'], named['r_wheel_joint']
        vel = list(msg.velocity) or [0.0] * len(msg.name)
        with self.lock:
            self.wheels = {'l_pos': msg.position[li], 'r_pos': msg.position[ri],
                           'l_vel': vel[li], 'r_vel': vel[ri]}

    def on_image(self, msg):
        self.rates['camera'].tick()
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        with self.frame_cond:
            self.frame = img
            self.frame_id += 1
            self.frame_cond.notify_all()

    def on_map(self, msg):
        self.rates['map'].tick()
        with self.lock:
            self.map_msg = msg
            self.map_version += 1

    def on_plan(self, msg):
        self.rates['plan'].tick()
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        step = max(1, len(pts) // 300)
        with self.lock:
            self.path = [[round(x, 3), round(y, 3)] for x, y in pts[::step]]

    # ---------------------------------------------------------------- teleop
    def drive(self, v, w):
        v = max(-MAX_V, min(MAX_V, float(v)))
        w = max(-MAX_W, min(MAX_W, float(w)))
        if not self.teleop_active and self.nav['status'] == 'active':
            self.cancel_goal('수동 조작으로 Nav2 목표 취소')
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd_pub.publish(t)
        with self.lock:
            self.cmd = {'v': v, 'w': w}
            self.last_cmd_time = time.monotonic()
            self.teleop_active = True

    def stop(self):
        self.cmd_pub.publish(Twist())
        with self.lock:
            self.cmd = {'v': 0.0, 'w': 0.0}
            self.teleop_active = False

    def teleop_watchdog(self):
        if self.teleop_active and time.monotonic() - self.last_cmd_time > TELEOP_TIMEOUT:
            self.stop()

    # ---------------------------------------------------------------- Nav2
    def send_goal(self, x, y, yaw):
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            return False, 'Nav2(navigate_to_pose)가 실행 중이 아닙니다'
        if self.teleop_active:
            self.stop()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        q = quat_z(float(yaw))
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = q['z'], q['w']
        with self.lock:
            self.goal_seq += 1
            seq = self.goal_seq
            self.nav = {'status': 'sending', 'goal': {'x': x, 'y': y, 'yaw': yaw}, 'distance': None,
                        'eta': None, 'recoveries': 0, 'time': None}
        future = self.nav_client.send_goal_async(goal, feedback_callback=lambda fb: self.on_feedback(seq, fb))
        future.add_done_callback(lambda f: self.on_goal_response(seq, f))
        self.log(f'Nav2 목표 전송 ({x:.2f}, {y:.2f})')
        return True, 'ok'

    def on_goal_response(self, seq, future):
        handle = future.result()
        if seq != self.goal_seq:
            return
        if not handle.accepted:
            with self.lock:
                self.nav['status'] = 'rejected'
            self.log('Nav2가 목표를 거부했습니다')
            return
        self.goal_handle = handle
        with self.lock:
            self.nav['status'] = 'active'
        handle.get_result_async().add_done_callback(lambda f: self.on_result(seq, f))

    def on_feedback(self, seq, fb):
        if seq != self.goal_seq:
            return
        f = fb.feedback
        with self.lock:
            self.nav.update(distance=f.distance_remaining,
                            eta=f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec * 1e-9,
                            recoveries=f.number_of_recoveries,
                            time=f.navigation_time.sec + f.navigation_time.nanosec * 1e-9)

    def on_result(self, seq, future):
        if seq != self.goal_seq:
            return
        status = NAV_STATUS.get(future.result().status, 'unknown')
        with self.lock:
            self.nav['status'] = status
        self.goal_handle = None
        self.log({'succeeded': '목표 도착', 'canceled': '목표 취소됨', 'aborted': '경로 실패 (aborted)'}
                 .get(status, f'Nav2 종료: {status}'))

    def cancel_goal(self, reason='목표 취소 요청'):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.log(reason)
            return True
        return False

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        q = quat_z(float(yaw))
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q['z'], q['w']
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05
        cov[35] = 0.07
        msg.pose.covariance = cov
        self.init_pub.publish(msg)
        self.log(f'초기 위치 설정 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def save_map(self, name):
        if not re.fullmatch(r'[A-Za-z0-9_\-]{1,64}', name or ''):
            return False, '맵 이름은 영문/숫자/_/- 만 사용할 수 있습니다'
        if self.map_msg is None:
            return False, '/map 토픽이 없습니다 (SLAM 또는 map_server 필요)'
        self.map_dir.mkdir(parents=True, exist_ok=True)
        target = self.map_dir / name
        sim = 'true' if self.get_parameter('use_sim_time').value else 'false'
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(target),
               '--ros-args', '-p', f'use_sim_time:={sim}']
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        except subprocess.TimeoutExpired:
            return False, '맵 저장 시간 초과'
        ok = (target.with_suffix('.yaml')).exists() and 'saved successfully' in (out.stdout + out.stderr)
        self.log(f'맵 저장 {"성공" if ok else "실패"}: {target}.yaml')
        return ok, f'{target}.yaml' if ok else (out.stderr or out.stdout)[-300:]

    # ---------------------------------------------------------------- HTTP views
    def state(self):
        frame = self.fixed_frame()
        pose = self.lookup(frame, 'base_footprint')
        with self.lock:
            m = self.map_msg
            s = {
                't': self.get_clock().now().nanoseconds * 1e-9,
                'frame': frame,
                'pose': None if pose is None else {'x': r3(pose[0]), 'y': r3(pose[1]), 'yaw': r3(pose[2])},
                'odom': None if self.odom is None else {k: r3(v) for k, v in self.odom.items()},
                'gt': None if self.gt is None else {k: r3(v) for k, v in self.gt.items()},
                'wheels': None if self.wheels is None else {
                    **{k: r3(v) for k, v in self.wheels.items()},
                    'l_mps': r3(self.wheels['l_vel'] * WHEEL_RADIUS),
                    'r_mps': r3(self.wheels['r_vel'] * WHEEL_RADIUS)},
                'scan': self.scan,
                'path': self.path,
                'nav': {**self.nav, 'distance': r3(self.nav['distance']), 'eta': r3(self.nav['eta']),
                        'time': r3(self.nav['time'])},
                'cmd': self.cmd,
                'teleop': self.teleop_active,
                'map': None if m is None else {
                    'version': self.map_version, 'w': m.info.width, 'h': m.info.height,
                    'res': m.info.resolution, 'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y},
                'rates': {k: v.hz() for k, v in self.rates.items()},
                'ages': {k: v.age() for k, v in self.rates.items()},
                'events': list(self.events),
                'limits': {'v': MAX_V, 'w': MAX_W},
            }
        return s

    def map_png_bytes(self):
        with self.lock:
            m, version = self.map_msg, self.map_version
            if m is None:
                return None
            if self.map_png[0] == version:
                return self.map_png[1]
        a = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        # dark theme: unknown = near background, free = dark grey, occupied = light (brighter = more certain)
        img = np.full(a.shape, 24, np.uint8)
        img[(a >= 0) & (a < 25)] = 46
        occ = a >= 25
        img[occ] = (110 + np.clip(a[occ], 25, 100) * 1.1).astype(np.uint8)
        ok, buf = cv2.imencode('.png', img[::-1])          # row 0 = top
        data = buf.tobytes() if ok else b''
        with self.lock:
            self.map_png = (version, data)
        return data

    def next_frame(self, last_id, timeout=1.0):
        with self.frame_cond:
            if self.frame_id == last_id:
                self.frame_cond.wait(timeout)
            return self.frame_id, self.frame


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def send_bytes(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, obj, code=200):
            self.send_bytes(code, json.dumps(obj, ensure_ascii=False).encode(), 'application/json; charset=utf-8')

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                return self.send_bytes(200, (node.web_dir / 'index.html').read_bytes(), 'text/html; charset=utf-8')
            if path == '/api/state':
                return self.send_json(node.state())
            if path == '/api/map.png':
                data = node.map_png_bytes()
                return self.send_bytes(200, data, 'image/png') if data else self.send_json({'error': 'no map'}, 404)
            if path == '/stream.mjpg':
                return self.stream()
            self.send_json({'error': 'not found'}, 404)

        def stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            last = -1
            try:
                while rclpy.ok():
                    last, img = node.next_frame(last)
                    if img is None:
                        continue
                    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if not ok:
                        continue
                    jpg = buf.tobytes()
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass
            self.close_connection = True

        def do_POST(self):
            path = self.path.split('?')[0]
            length = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
            except json.JSONDecodeError:
                return self.send_json({'ok': False, 'msg': 'bad json'}, 400)
            try:
                if path == '/api/cmd_vel':
                    node.drive(body.get('v', 0.0), body.get('w', 0.0))
                    return self.send_json({'ok': True})
                if path == '/api/stop':
                    node.stop()
                    node.cancel_goal('정지 버튼: Nav2 목표 취소')
                    return self.send_json({'ok': True})
                if path == '/api/goal':
                    ok, msg = node.send_goal(float(body['x']), float(body['y']), float(body.get('yaw', 0.0)))
                    return self.send_json({'ok': ok, 'msg': msg})
                if path == '/api/cancel':
                    return self.send_json({'ok': node.cancel_goal()})
                if path == '/api/initial_pose':
                    node.set_initial_pose(float(body['x']), float(body['y']), float(body.get('yaw', 0.0)))
                    return self.send_json({'ok': True})
                if path == '/api/initial_pose_gt':
                    gt = node.gt
                    if gt is None:
                        return self.send_json({'ok': False, 'msg': '/ground_truth 없음 (시뮬레이터 전용)'})
                    node.set_initial_pose(gt['x'], gt['y'], gt['yaw'])
                    return self.send_json({'ok': True})
                if path == '/api/save_map':
                    ok, msg = node.save_map(str(body.get('name', '')))
                    return self.send_json({'ok': ok, 'msg': msg})
            except (KeyError, ValueError) as e:
                return self.send_json({'ok': False, 'msg': f'bad request: {e}'}, 400)
            self.send_json({'error': 'not found'}, 404)

    return Handler


def main():
    rclpy.init()
    node = Dashboard()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    host, port = node.get_parameter('host').value, node.get_parameter('port').value
    server = ThreadingHTTPServer((host, port), make_handler(node))
    server.daemon_threads = True
    node.get_logger().info(f'Dashboard: http://localhost:{port}  (maps -> {node.map_dir})')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
