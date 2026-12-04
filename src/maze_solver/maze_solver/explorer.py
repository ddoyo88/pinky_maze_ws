"""Mode 2: frontier exploration with SLAM + Nav2, stopping on the green goal tile seen by the camera.

Nothing about the maze is known in advance (no grid, size or goal position).

Loop (1 Hz, plus Nav2 results):
  1. From the SLAM map, frontier cells = known-free cells next to unknown cells (cells right next to a
     wall are ignored: lidar gaps along walls are not real openings). Connected frontier cells form a
     cluster; tiny clusters are dropped.
  2. Each cluster gets a goal cell (its most open cell the robot fits in) and a cost = path length over
     known-free space from the robot (BFS). The cheapest cluster becomes the target -> Nav2 goal.
  3. When the target area has been seen (cluster gone) or Nav2 finishes, pick the next one.
     Nav2 failures blacklist the spot.
  4. The camera looks for green; green pixels are projected onto the floor (camera TF + intrinsics).
     Once seen, the robot drives to the tile and stops on it.
  5. No frontiers left and no tile -> done (whole maze seen, goal not found).

Topics / services
  pub  /maze_explorer/state   std_msgs/String (JSON, 5 Hz)
  srv  /maze_explorer/start   std_srvs/Trigger   start or resume
  srv  /maze_explorer/pause   std_srvs/Trigger
  srv  /maze_explorer/restart std_srvs/Trigger   drive back to the start pose, reset SLAM, explore again
"""
import json
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from slam_toolbox.srv import Reset
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rot_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        p = self.declare_parameter
        self.autostart = p('autostart', True).value
        self.start_delay = p('start_delay', 3.0).value
        self.robot_radius = p('robot_radius', 0.08).value      # clearance needed for goals and BFS
        self.wall_ignore = p('wall_ignore', 0.06).value        # frontier cells this close to a wall are ignored
        self.min_cluster = p('min_cluster', 0.10).value        # m of frontier length
        self.goal_px = p('goal_min_pixels', 120).value         # green pixels needed to trust a detection
        self.goal_reached = p('goal_reached', 0.12).value
        self.blind_radius = p('blind_radius', 0.12).value      # frontier cells this close to the robot are ignored

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.state_pub = self.create_publisher(String, '/maze_explorer/state', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.slam_reset = self.create_client(Reset, '/slam_toolbox/reset')
        self.clear_clients = [self.create_client(ClearEntireCostmap, f'/{n}/clear_entirely_{n}')
                              for n in ('global_costmap', 'local_costmap')]
        for name, cb in (('start', self.srv_start), ('pause', self.srv_pause), ('restart', self.srv_restart)):
            self.create_service(Trigger, f'/maze_explorer/{name}', cb)

        self.map = None
        self.scan_hits = np.zeros((0, 2))  # latest lidar hits in the map frame
        self.K = None
        self.last_image_time = 0.0
        self.start_pose = None
        self.ready_since = None
        self.reset_run()
        self.create_timer(1.0, self.plan_step)
        self.create_timer(0.1, self.track)
        self.create_timer(0.05, self.spin_step)
        self.create_timer(0.2, self.publish_state)

    # ------------------------------------------------------------------ run state
    def reset_run(self):
        self.phase = 'idle'          # idle | exploring | to_goal | returning | resetting | paused | done | failed
        self.msg = '출발 대기'
        self.frontiers = []          # [{'goal': [x, y], 'n': cells, 'cost': m}]
        self.frontier_pts = []
        self.target = None           # [x, y] current Nav2 goal
        self.target_kind = None      # frontier | tile | start
        self.target_since = 0.0
        self.goal_handle = None
        self.goal_seq = 0
        self.blacklist = []
        self.fails = []              # [x, y] of failed Nav2 goals; 2 failures near a spot -> blacklist
        self.empty_checks = 0
        self.spun = False            # looked around once since the last frontier goal
        self.spin_until = None
        self.tile = None             # {'x', 'y', 'px', 't'}
        self.tile_fails = 0
        self.trail = []
        self.travelled = 0.0
        self.goals_sent = 0
        self.started_at = None
        self.finished_at = None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg):
        self.map = msg

    def on_scan(self, msg):
        t = self.lookup('map', msg.header.frame_id)
        if t is None:
            return
        r = np.asarray(msg.ranges, np.float32)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r >= msg.range_min) & (r < 3.0)
        th = yaw_of(t.rotation) + ang[ok]
        self.scan_hits = np.column_stack((t.translation.x + r[ok] * np.cos(th), t.translation.y + r[ok] * np.sin(th)))

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[2], msg.k[5])  # f, cx, cy (fx == fy)

    def lookup(self, target, source):
        try:
            return self.tf.lookup_transform(target, source, Time()).transform
        except Exception:
            return None

    def pose(self):
        t = self.lookup('map', 'base_footprint')
        return None if t is None else (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def on_image(self, msg):
        now = self.now()
        if self.K is None or now - self.last_image_time < 0.2 or msg.encoding not in ('rgb8', 'bgr8'):
            return
        self.last_image_time = now
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8' else cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (45, 120, 60), (85, 255, 255))
        vs, us = np.nonzero(mask)
        if len(us) < self.goal_px:
            return
        cam = self.lookup('map', msg.header.frame_id)
        if cam is None:
            return
        f, cx, cy = self.K
        step = max(1, len(us) // 400)
        u, v = us[::step].astype(np.float64), vs[::step].astype(np.float64)
        # MuJoCo camera looks along the link's +x; image right = -y, image down = -z
        d = np.stack([np.ones_like(u), -(u - cx) / f, -(v - cy) / f])
        d = rot_matrix(cam.rotation) @ d
        o = np.array([cam.translation.x, cam.translation.y, cam.translation.z])
        ok = d[2] < -1e-3
        s = (0.003 - o[2]) / d[2, ok]
        pts = o[:2, None] + d[:2, ok] * s
        near = np.hypot(pts[0] - o[0], pts[1] - o[1]) < 3.0
        if near.sum() < 10:
            return
        x, y = float(np.median(pts[0, near])), float(np.median(pts[1, near]))
        first = self.tile is None
        self.tile = {'x': x, 'y': y, 'px': int(len(us)), 't': now}
        if first:
            self.get_logger().info(f'green tile seen near ({x:.2f}, {y:.2f}), {len(us)} px')

    # ------------------------------------------------------------------ frontiers
    def find_frontiers(self, pose):
        m = self.map
        info = m.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        a = np.asarray(m.data, np.int16).reshape(info.height, info.width)
        # the map only covers what has been seen: pad with unknown so openings at its edge count as frontiers
        a = np.pad(a, 1, constant_values=-1)
        ox, oy = ox - res, oy - res
        # walls in the latest scan count too: right after start/reset the SLAM map holds only a scan or two
        if len(self.scan_hits):
            hc = ((self.scan_hits[:, 0] - ox) / res).astype(int)
            hr = ((self.scan_hits[:, 1] - oy) / res).astype(int)
            inside = (hr >= 0) & (hr < a.shape[0]) & (hc >= 0) & (hc < a.shape[1])
            a[hr[inside], hc[inside]] = 100
        free = (a >= 0) & (a < 25)
        occ = a >= 65
        unknown = a < 0
        k = lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        near_unknown = cv2.dilate(unknown.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        near_wall = cv2.dilate(occ.astype(np.uint8), k(max(1, round(self.wall_ignore / res)))) > 0
        frontier = free & near_unknown & ~near_wall
        # the lidar cannot see within range_min (5 cm) of itself: unknown cells under the robot are its own
        # blind spot, not unexplored space. Keep this small: a larger radius hides a real opening the
        # robot is standing at.
        yy, xx = np.ogrid[:a.shape[0], :a.shape[1]]
        prr, prc = (pose[1] - oy) / res, (pose[0] - ox) / res
        frontier &= (yy - prr) ** 2 + (xx - prc) ** 2 > (self.blind_radius / res) ** 2
        # where the robot fits: free and at least robot_radius from walls
        clearance = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * res
        passable = free & (clearance >= self.robot_radius)

        # path length from the robot over passable cells (BFS, 8-connected)
        rr, rc = int((pose[1] - oy) / res), int((pose[0] - ox) / res)
        dist = np.full(a.shape, np.inf)
        if not (0 <= rr < a.shape[0] and 0 <= rc < a.shape[1]):
            return [], []
        if not passable[rr, rc]:  # robot hugging a wall: start from the nearest passable cell
            ys, xs = np.nonzero(passable)
            if len(ys) == 0:
                return [], []
            i = np.argmin((ys - rr) ** 2 + (xs - rc) ** 2)
            rr, rc = int(ys[i]), int(xs[i])
        dist[rr, rc] = 0
        q = deque([(rr, rc)])
        H, W = a.shape
        steps = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        while q:
            r, c = q.popleft()
            d0 = dist[r, c]
            for dr, dc, w in steps:
                nr, nc = r + dr, c + dc
                if 0 <= nr < H and 0 <= nc < W and passable[nr, nc] and dist[nr, nc] > d0 + w:
                    dist[nr, nc] = d0 + w
                    q.append((nr, nc))

        # lidar rays that graze an opening leave free cells sprinkled among unknown ones: group frontier
        # cells up to 2 cells apart so such an opening counts as one cluster instead of many tiny ones
        n, labels = cv2.connectedComponents(cv2.dilate(frontier.astype(np.uint8), np.ones((3, 3), np.uint8)),
                                            connectivity=8)
        labels[~frontier] = 0
        clusters = []
        for i in range(1, n):
            ys, xs = np.nonzero(labels == i)
            if len(ys) * res < self.min_cluster:
                continue
            # goal: a reachable cell of the cluster, or the reachable cell nearest to it
            reach = np.isfinite(dist[ys, xs])
            if reach.any():
                cand_y, cand_x = ys[reach], xs[reach]
            else:
                # frontier itself too close to walls: use reachable cells within 0.15 m of the cluster
                cy, cx = ys.mean(), xs.mean()
                win = max(1, round(0.15 / res))
                y0, y1 = int(max(0, cy - win)), int(min(H, cy + win + 1))
                x0, x1 = int(max(0, cx - win)), int(min(W, cx + win + 1))
                sub = np.isfinite(dist[y0:y1, x0:x1])
                if not sub.any():
                    continue
                sy, sx = np.nonzero(sub)
                cand_y, cand_x = sy + y0, sx + x0
            best = np.argmax(clearance[cand_y, cand_x] - 0.002 * dist[cand_y, cand_x])
            gy, gx = int(cand_y[best]), int(cand_x[best])
            goal = [ox + (gx + 0.5) * res, oy + (gy + 0.5) * res]
            if any(math.hypot(goal[0] - bx, goal[1] - by) < 0.2 for bx, by in self.blacklist):
                continue
            path = dist[gy, gx] * res
            clusters.append({'goal': [round(goal[0], 3), round(goal[1], 3)], 'n': int(len(ys)),
                             'cost': round(path - 0.5 * min(len(ys) * res, 0.4), 3),
                             'centre': [round(ox + (xs.mean() + 0.5) * res, 3), round(oy + (ys.mean() + 0.5) * res, 3)]})
        clusters.sort(key=lambda c: c['cost'])
        fy, fx = np.nonzero(frontier)
        stride = max(1, len(fy) // 800)
        pts = [[round(ox + (x + 0.5) * res, 3), round(oy + (y + 0.5) * res, 3)] for y, x in zip(fy[::stride], fx[::stride])]
        return clusters, pts

    # ------------------------------------------------------------------ Nav2
    def send_goal(self, xy, kind, pose):
        if not self.nav.server_is_ready():
            self.msg = 'Nav2 대기 중'
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(xy[0]), float(xy[1])
        yaw = math.atan2(xy[1] - pose[1], xy[0] - pose[0]) if kind != 'start' else self.start_pose[2]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_seq += 1
        seq = self.goal_seq
        self.target, self.target_kind, self.target_since = list(xy), kind, self.now()
        self.goals_sent += 1
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal_response(seq, f))
        return True

    def on_goal_response(self, seq, fut):
        handle = fut.result()
        if seq != self.goal_seq:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.on_nav_done(seq, GoalStatus.STATUS_ABORTED)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_nav_done(seq, f.result().status))

    def cancel_goal(self):
        self.goal_seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.target = None

    def on_nav_done(self, seq, status):
        if seq != self.goal_seq:
            return
        self.goal_handle = None
        ok = status == GoalStatus.STATUS_SUCCEEDED
        kind, target = self.target_kind, self.target
        self.target = None
        if self.phase == 'returning':
            if ok:
                self.begin_reset()
            else:
                self.phase, self.msg = 'failed', '출발점으로 복귀 실패'
            return
        if kind == 'tile':
            pose = self.pose()
            if pose and self.tile and math.hypot(pose[0] - self.tile['x'], pose[1] - self.tile['y']) < 0.2:
                return self.finish(True)
            if not ok:
                self.tile_fails += 1
                if self.tile_fails >= 3:  # the detection was probably wrong: forget it and explore
                    self.tile, self.tile_fails, self.phase = None, 0, 'exploring'
        elif kind == 'frontier' and ok and target:
            # reached it; if it is still a frontier, going there shows nothing new -> don't pick it again
            if any(math.hypot(c['goal'][0] - target[0], c['goal'][1] - target[1]) < 0.25 for c in self.frontiers):
                self.blacklist.append(target)
        elif kind == 'frontier' and not ok and target and status != GoalStatus.STATUS_CANCELED:
            near = [f for f in self.fails if math.hypot(f[0] - target[0], f[1] - target[1]) < 0.2]
            self.fails.append(target)
            if near:
                self.blacklist.append(target)
                self.msg = f'경로 2회 실패 → ({target[0]:.2f}, {target[1]:.2f}) 제외'
            else:
                self.msg = f'경로 실패 → ({target[0]:.2f}, {target[1]:.2f}) 한 번 더 시도'
        if self.phase in ('exploring', 'to_goal'):
            self.plan_step()

    # ------------------------------------------------------------------ main logic
    def plan_step(self):
        pose = self.pose()
        if pose is None or self.map is None:
            return
        if self.start_pose is None:
            self.start_pose = pose
        if self.phase == 'idle' and self.autostart and self.nav.server_is_ready():
            if self.ready_since is None:
                self.ready_since = self.now()
                self.msg = f'{self.start_delay:.0f}초 후 자동 출발'
            elif self.now() - self.ready_since >= self.start_delay:
                self.autostart = False
                self.srv_start(None, Trigger.Response())
        if self.phase in ('exploring', 'to_goal', 'idle', 'paused', 'done'):
            self.frontiers, self.frontier_pts = self.find_frontiers(pose)
        if self.phase not in ('exploring', 'to_goal'):
            return

        if self.tile is not None:
            self.spin_until = None
            if self.phase != 'to_goal':
                self.phase = 'to_goal'
                self.cancel_goal()
            d = math.hypot(pose[0] - self.tile['x'], pose[1] - self.tile['y'])
            if d < self.goal_reached:
                return self.finish(True)
            moved = self.target is None or math.hypot(self.target[0] - self.tile['x'], self.target[1] - self.tile['y']) > 0.08
            if moved:
                self.send_goal([self.tile['x'], self.tile['y']], 'tile', pose)
            self.msg = f"초록 도착점 발견 ({self.tile['x']:.2f}, {self.tile['y']:.2f}) → 이동, 남은 거리 {d:.2f} m"
            return

        # keep the current frontier target while it is still a frontier and not stuck
        if self.target is not None and self.target_kind == 'frontier':
            alive = any(math.hypot(c['goal'][0] - self.target[0], c['goal'][1] - self.target[1]) < 0.25
                        for c in self.frontiers)
            if alive and self.now() - self.target_since < 20.0:
                return
            if alive:  # 20 s without getting there
                self.blacklist.append(self.target)
        if self.spin_until is not None:
            if not self.frontiers:
                return
            self.spin_until = None  # spinning revealed something: go there
            self.cmd_pub.publish(Twist())
        if not self.frontiers:
            # the map updates about once a second: only act after 3 empty checks in a row
            self.empty_checks += 1
            self.msg = f'남은 프런티어 없음 · 확인 {self.empty_checks}/3'
            if self.empty_checks < 3:
                return
            self.cancel_goal()
            if not self.spun:
                # the lidar may have seen an opening only edge-on (e.g. right after the start): turn once
                # on the spot and look again before deciding everything has been seen
                self.spun, self.empty_checks = True, 0
                self.spin_until = self.now() + 2 * math.pi / 0.8 + 1.0
                self.msg = '프런티어 없음 → 제자리 한 바퀴 돌며 다시 확인'
                self.get_logger().info(self.msg)
                return
            return self.finish(False)
        self.empty_checks = 0
        self.spun = False
        best = self.frontiers[0]
        self.send_goal(best['goal'], 'frontier', pose)
        self.msg = (f"프런티어 {len(self.frontiers)}개 → 가장 가까운 곳 ({best['goal'][0]:.2f}, {best['goal'][1]:.2f}), "
                    f"경로 {best['cost'] + 0.5 * min(best['n'] * self.map.info.resolution, 0.4):.2f} m")

    def spin_step(self):
        if self.spin_until is None:
            return
        if self.phase not in ('exploring', 'to_goal') or self.now() >= self.spin_until:
            self.spin_until = None
            self.cmd_pub.publish(Twist())
            return
        cmd = Twist()
        cmd.angular.z = 0.8
        self.cmd_pub.publish(cmd)

    def track(self):
        pose = self.pose()
        if pose is None or self.phase not in ('exploring', 'to_goal', 'returning'):
            return
        if self.trail:
            step = math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1])
            if step < 0.02:
                return
            self.travelled += step
        self.trail.append([round(pose[0], 3), round(pose[1], 3)])
        if self.phase == 'to_goal' and self.tile and \
                math.hypot(pose[0] - self.tile['x'], pose[1] - self.tile['y']) < self.goal_reached:
            self.finish(True)

    def finish(self, found):
        self.cancel_goal()
        self.phase = 'done' if found else 'failed'
        self.finished_at = self.now()
        took = self.finished_at - (self.started_at or self.finished_at)
        self.msg = (f'도착! 초록 타일 위 · {took:.1f}초, {self.travelled:.2f} m 주행, 목표 {self.goals_sent}회'
                    if found else f'미로를 다 탐색했지만 초록 도착점을 찾지 못함 ({took:.1f}초)')
        self.get_logger().info(self.msg)

    # ------------------------------------------------------------------ services
    def srv_start(self, req, res):
        if self.phase in ('idle', 'paused', 'failed'):
            if self.started_at is None:
                self.started_at = self.now()
            self.phase = 'to_goal' if self.tile else 'exploring'
            self.msg = '탐색 시작'
            self.plan_step()
            res.success, res.message = True, 'started'
        else:
            res.success, res.message = False, f'phase={self.phase}'
        return res

    def srv_pause(self, req, res):
        if self.phase in ('exploring', 'to_goal'):
            self.cancel_goal()
            self.phase, self.msg = 'paused', '일시정지'
            res.success = True
        else:
            res.success = False
        res.message = self.phase
        return res

    def srv_restart(self, req, res):
        pose = self.pose()
        if pose is None or self.start_pose is None:
            res.success, res.message = False, '위치를 아직 모릅니다'
            return res
        self.cancel_goal()
        self.autostart = False
        if math.hypot(pose[0] - self.start_pose[0], pose[1] - self.start_pose[1]) < 0.1:
            self.begin_reset()
        else:
            self.phase, self.msg = 'returning', '출발점으로 복귀 중 (지금까지 만든 맵 사용)'
            self.send_goal(self.start_pose[:2], 'start', pose)
        res.success, res.message = True, '처음부터 다시: 출발점 복귀 → SLAM 맵 초기화 → 재탐색'
        return res

    def begin_reset(self):
        """At the start pose: wipe the SLAM map and explorer memory, then explore from scratch."""
        self.phase, self.msg = 'resetting', 'SLAM 맵 초기화 중'
        if not self.slam_reset.service_is_ready():
            self.phase, self.msg = 'failed', '/slam_toolbox/reset 서비스가 없습니다'
            return
        self.slam_reset.call_async(Reset.Request()).add_done_callback(lambda _: self.after_reset())

    def after_reset(self):
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())
        start = self.start_pose
        self.reset_run()
        self.start_pose = start
        self.map = None  # wait for the fresh map
        self.started_at = self.now()
        self.phase, self.msg = 'exploring', '처음부터 다시 탐색 시작'
        self.get_logger().info(self.msg)

    # ------------------------------------------------------------------ state
    def publish_state(self):
        pose = self.pose()
        end = self.finished_at if self.phase in ('done', 'failed') else self.now()
        state = {
            'phase': self.phase, 'msg': self.msg,
            'pose': None if pose is None else [round(v, 3) for v in pose],
            'start': None if self.start_pose is None else [round(v, 3) for v in self.start_pose],
            'frontiers': self.frontiers[:30], 'frontier_pts': self.frontier_pts,
            'target': self.target, 'target_kind': self.target_kind,
            'blacklist': self.blacklist,
            'tile': self.tile,
            'trail': self.trail[-3000:],
            'travelled': round(self.travelled, 2), 'goals': self.goals_sent,
            'elapsed': None if self.started_at is None else round(end - self.started_at, 1),
        }
        self.state_pub.publish(String(data=json.dumps(state, ensure_ascii=False)))


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
