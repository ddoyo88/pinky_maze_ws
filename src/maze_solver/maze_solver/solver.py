"""Cell-based maze solver (micromouse-style flood fill) for the Pinky robot.

The robot does not know the walls. It starts in cell (0, 0) at the map origin facing +x; the maze is
`rows` x `cols` cells of `cell` metres extending to +x (columns) and -y (rows). At each cell centre it
stops, reads the lidar in the four world directions, records the walls, recomputes the flood fill
(distance in cells to the goal, unknown walls assumed open) and moves to the neighbour with the
smallest distance. Pose comes from TF map -> base_footprint (SLAM), not from simulator ground truth.

Topics / services
  pub  /cmd_vel                    geometry_msgs/Twist
  pub  /maze_solver/state          std_msgs/String (JSON, 5 Hz)
  srv  /maze_solver/start          std_srvs/Trigger   start or resume
  srv  /maze_solver/pause          std_srvs/Trigger
  srv  /maze_solver/reset          std_srvs/Trigger   forget walls (robot stays where it is)
  srv  /maze_solver/replay         std_srvs/Trigger   after solving: back to start, then shortest path
"""
import json
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

# direction index: 0 N(+y, row-1), 1 E(+x, col+1), 2 S(-y, row+1), 3 W(-x, col-1)
DR = (-1, 0, 1, 0)
DC = (0, 1, 0, -1)
DIR_ANGLE = (math.pi / 2, 0.0, -math.pi / 2, math.pi)
DIR_NAME = 'NESW'
UNKNOWN, OPEN, WALL = -1, 0, 1
INF = 10 ** 6
START = (0, 0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MazeSolver(Node):
    def __init__(self):
        super().__init__('maze_solver')
        p = self.declare_parameter
        self.rows = p('rows', 4).value
        self.cols = p('cols', 4).value
        self.cell = p('cell', 0.5).value
        self.goal = (p('goal_row', 3).value, p('goal_col', 3).value)
        self.autostart = p('autostart', True).value
        self.start_delay = p('start_delay', 3.0).value
        self.v_max = p('max_linear', 0.15).value
        self.w_max = p('max_angular', 1.2).value
        self.wall_threshold = p('wall_threshold', 0.4).value  # m from cell centre; wall face is at cell/2 - 2.5 cm

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/maze_solver/state', 10)
        for name, cb in (('start', self.srv_start), ('pause', self.srv_pause),
                         ('reset', self.srv_reset), ('replay', self.srv_replay),
                         ('restart', self.srv_restart)):
            self.create_service(Trigger, f'/maze_solver/{name}', cb)

        self.scan = None
        self.scan_time = None
        self.lidar_yaw = None
        self.ready_since = None
        self.reset_knowledge()
        self.create_timer(0.05, self.step)
        self.create_timer(0.2, self.publish_state)
        self.get_logger().info(f'maze {self.rows}x{self.cols} cells of {self.cell} m, goal {self.goal}')

    # ------------------------------------------------------------------ knowledge
    def reset_knowledge(self):
        self.walls = np.full((self.rows, self.cols, 4), UNKNOWN, np.int8)
        for r in range(self.rows):
            self.walls[r, 0, 3] = self.walls[r, self.cols - 1, 1] = WALL
        for c in range(self.cols):
            self.walls[0, c, 0] = self.walls[self.rows - 1, c, 2] = WALL
        self.visited = np.zeros((self.rows, self.cols), np.int16)
        self.dist = self.flood(self.goal)
        self.trail = []            # [x, y] map positions
        self.cell_path = []        # visited cell sequence
        self.phase = 'idle'        # idle | sensing | turning | driving | done | failed | paused
        self.mode = 'explore'      # explore | return (to start, then fresh explore) | replay
        self.route = deque()
        self.replay_back = 0
        self.resume_phase = None
        self.target = None         # (r, c)
        self.heading = None        # target direction index
        self.cur = None            # current cell
        self.settle_until = None
        self.started_at = None
        self.finished_at = None
        self.moves = 0
        self.best = []
        self.msg = '출발 대기'

    def set_wall(self, r, c, d, value):
        self.walls[r, c, d] = value
        nr, nc = r + DR[d], c + DC[d]
        if 0 <= nr < self.rows and 0 <= nc < self.cols:
            self.walls[nr, nc, (d + 2) % 4] = value

    def flood(self, target, unknown_open=True):
        dist = np.full((self.rows, self.cols), INF, np.int32)
        dist[target] = 0
        q = deque([target])
        while q:
            r, c = q.popleft()
            for d in range(4):
                w = self.walls[r, c, d]
                if w == WALL or (w == UNKNOWN and not unknown_open):
                    continue
                nr, nc = r + DR[d], c + DC[d]
                if 0 <= nr < self.rows and 0 <= nc < self.cols and dist[nr, nc] > dist[r, c] + 1:
                    dist[nr, nc] = dist[r, c] + 1
                    q.append((nr, nc))
        return dist

    def route_between(self, a, b):
        """Shortest route over walls known to be open, as a list of cells after `a`."""
        dist = self.flood(b, unknown_open=False)
        if dist[a] >= INF:
            return None
        route, cur = [], a
        while cur != b:
            r, c = cur
            cur = min(((r + DR[d], c + DC[d]) for d in range(4) if self.walls[r, c, d] == OPEN),
                      key=lambda n: dist[n])
            route.append(cur)
        return route

    # ------------------------------------------------------------------ sensing
    def on_scan(self, msg):
        if self.lidar_yaw is None:
            try:
                t = self.tf.lookup_transform('base_footprint', msg.header.frame_id, Time())
            except Exception:
                return
            self.lidar_yaw = yaw_of(t.transform.rotation)
        self.scan = msg
        self.scan_time = self.get_clock().now()

    def range_toward(self, world_angle, yaw, half_deg=6.0):
        s = self.scan
        r = np.asarray(s.ranges, np.float32)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        want = wrap(world_angle - yaw - self.lidar_yaw)  # angle in the lidar frame
        sel = np.abs(np.arctan2(np.sin(ang - want), np.cos(ang - want))) <= math.radians(half_deg)
        vals = r[sel]
        vals = vals[np.isfinite(vals) & (vals >= s.range_min)]
        return float(np.median(vals)) if len(vals) else float('inf')

    def sense(self, pose):
        r, c = self.cur
        found = []
        for d in range(4):
            dist = self.range_toward(DIR_ANGLE[d], pose[2])
            value = WALL if dist < self.wall_threshold else OPEN
            if self.walls[r, c, d] == UNKNOWN or self.walls[r, c, d] != value:
                self.set_wall(r, c, d, value)
            found.append(f'{DIR_NAME[d]}:{"벽" if value == WALL else "열림"}')
        return ' '.join(found)

    # ------------------------------------------------------------------ pose / motion
    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def centre(self, rc):
        return rc[1] * self.cell, -rc[0] * self.cell

    def cell_of(self, x, y):
        return int(round(-y / self.cell)), int(round(x / self.cell))

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ services
    def srv_start(self, req, res):
        if self.phase in ('idle', 'paused', 'failed'):
            if self.started_at is None:
                self.started_at = self.now()
            self.phase = self.resume_phase if self.phase == 'paused' and self.resume_phase else 'sensing'
            self.resume_phase = None
            self.settle_until = self.now() + 0.3
            self.msg = '탐색 중' if self.mode == 'explore' else '최단 경로 주행 중'
            res.success, res.message = True, 'started'
        else:
            res.success, res.message = False, f'phase={self.phase}'
        return res

    def srv_pause(self, req, res):
        if self.phase in ('sensing', 'turning', 'driving'):
            self.resume_phase = self.phase
            self.phase = 'paused'
            self.send()
            self.msg = '일시정지'
            res.success = True
        else:
            res.success = False
        res.message = self.phase
        return res

    def srv_reset(self, req, res):
        self.send()
        self.reset_knowledge()
        self.msg = '초기화됨 (벽 정보 삭제)'
        res.success, res.message = True, 'reset'
        return res

    def srv_replay(self, req, res):
        if self.phase != 'done' or self.cur is None:
            res.success, res.message = False, '먼저 도착점까지 탐색해야 합니다'
            return res
        start = self.cell_path[0] if self.cell_path else (0, 0)
        back = self.route_between(self.cur, start) or []
        run = self.route_between(start, self.goal) or []
        self.route = deque(back + run)
        self.replay_back = len(back)
        self.mode = 'replay'
        self.phase = 'sensing'
        self.settle_until = self.now()
        self.started_at = self.now()
        self.moves = 0
        self.msg = f'출발점으로 복귀 ({len(back)}칸) 후 최단 경로 {len(run)}칸 주행'
        res.success, res.message = True, self.msg
        return res

    def srv_restart(self, req, res):
        """Go back to the start cell (sensing walls on the way), then forget everything and explore again."""
        self.send()
        self.autostart = False
        if self.cur == START and self.phase in ('idle', 'done', 'failed', 'paused'):
            self.begin_fresh_run()
        else:
            self.mode = 'return'
            self.route.clear()
            self.phase = 'sensing'
            self.resume_phase = None
            self.settle_until = self.now() + 0.3
            self.msg = '출발점으로 복귀 중'
        res.success, res.message = True, '처음부터 다시: ' + ('바로 출발' if self.mode == 'explore' else '출발점으로 복귀 후 재탐색')
        return res

    def begin_fresh_run(self):
        """At the start cell: forget walls, trail and timing, then explore toward the goal."""
        self.send()
        self.reset_knowledge()
        self.cur = START
        self.phase = 'sensing'
        self.settle_until = self.now() + 0.3
        self.started_at = self.now()
        self.msg = '처음부터 다시 탐색 시작'
        self.get_logger().info(self.msg)

    # ------------------------------------------------------------------ main loop
    def step(self):
        pose = self.pose()
        if pose is None or self.scan is None:
            self.ready_since = None
            return
        if self.cur is None:
            self.cur = self.cell_of(pose[0], pose[1])
        if self.phase == 'idle' and self.autostart:
            if self.ready_since is None:
                self.ready_since = self.now()
                self.msg = f'{self.start_delay:.0f}초 후 자동 출발'
            elif self.now() - self.ready_since >= self.start_delay:
                self.autostart = False
                self.srv_start(None, Trigger.Response())
        if self.phase in ('sensing', 'turning', 'driving'):
            if not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) > 0.02:
                self.trail.append([round(pose[0], 3), round(pose[1], 3)])
        getattr(self, f'do_{self.phase}', lambda p: None)(pose)

    def do_sensing(self, pose):
        self.send()
        now = self.now()
        if now < self.settle_until or self.scan_time is None or self.scan_time.nanoseconds * 1e-9 < self.settle_until:
            return  # wait for a scan taken after the robot stopped
        r, c = self.cur
        if not self.cell_path or self.cell_path[-1] != self.cur:
            self.cell_path.append(self.cur)
        self.visited[r, c] += 1
        if self.mode in ('explore', 'return'):
            dest = self.goal if self.mode == 'explore' else START
            seen = self.sense(pose)
            self.dist = self.flood(dest)
            if self.cur == dest:
                if self.mode == 'return':
                    return self.begin_fresh_run()
                return self.finish(pose)
            if self.dist[r, c] >= INF:
                self.phase = 'failed'
                self.msg = '도착점으로 가는 길이 없습니다' if self.mode == 'explore' else '출발점으로 가는 길이 없습니다'
                return
            options = [d for d in range(4) if self.walls[r, c, d] != WALL]
            best = min(self.dist[r + DR[d], c + DC[d]] for d in options)
            choices = [d for d in options if self.dist[r + DR[d], c + DC[d]] == best]
            facing = round(wrap(pose[2]) / (math.pi / 2)) % 4  # 0=E,1=N,2=W,3=S in angle order
            facing = {0: 1, 1: 0, 2: 3, 3: 2}[facing]
            # prefer straight, then a 90° turn, then turning back; then less-visited cells
            choices.sort(key=lambda d: ((d - facing) % 4 == 2, d != facing,
                                        self.visited[r + DR[d], c + DC[d]]))
            d = choices[0]
            prefix = '' if self.mode == 'explore' else '출발점으로 복귀 · '
            self.msg = f'{prefix}칸 ({r},{c}) {seen} → {DIR_NAME[d]} (거리 {best})'
            self.target = (r + DR[d], c + DC[d])
        else:
            if self.replay_back == 0:   # at the start cell: time the shortest run from here
                self.started_at, self.moves = now, 0
                self.msg = f'최단 경로 주행 중 ({len(self.route)}칸)'
            self.replay_back -= 1
            if not self.route:
                return self.finish(pose)
            self.target = self.route.popleft()
            d = next(k for k in range(4) if (r + DR[k], c + DC[k]) == self.target)
        self.heading = d
        self.phase = 'turning'

    def do_turning(self, pose):
        err = wrap(DIR_ANGLE[self.heading] - pose[2])
        if abs(err) < 0.03:
            self.send()
            self.phase = 'driving'
            return
        w = max(-self.w_max, min(self.w_max, 2.5 * err))
        if abs(w) < 0.25:
            w = math.copysign(0.25, err)
        self.send(0.0, w)

    def do_driving(self, pose):
        tx, ty = self.centre(self.target)
        dx, dy = tx - pose[0], ty - pose[1]
        along = dx * math.cos(DIR_ANGLE[self.heading]) + dy * math.sin(DIR_ANGLE[self.heading])
        if along < 0.015:
            self.send()
            self.cur = self.target
            self.moves += 1
            self.phase = 'sensing'
            self.settle_until = self.now() + 0.25
            return
        front = self.range_toward(pose[2], pose[2], half_deg=4)
        if front < 0.09:  # something right in front: stop and re-sense
            self.send()
            self.msg = f'전방 {front:.2f} m: 정지 후 다시 확인'
            self.cur = self.cell_of(pose[0], pose[1])
            self.phase = 'sensing'
            self.settle_until = self.now() + 0.25
            return
        # aim at a point on the cell line a bit ahead to stay centred in the corridor
        look = min(0.15, along)
        ax = tx - math.cos(DIR_ANGLE[self.heading]) * (along - look)
        ay = ty - math.sin(DIR_ANGLE[self.heading]) * (along - look)
        err = wrap(math.atan2(ay - pose[1], ax - pose[0]) - pose[2])
        v = min(self.v_max, 0.8 * along + 0.04) * max(0.0, math.cos(err))
        self.send(v, max(-self.w_max, min(self.w_max, 3.0 * err)))

    def finish(self, pose):
        self.send()
        self.phase = 'done'
        self.finished_at = self.now()
        self.best = self.route_between((0, 0), self.goal) or []
        took = self.finished_at - (self.started_at or self.finished_at)
        if self.mode == 'explore':
            self.msg = f'도착! {self.moves}칸 이동, {took:.1f}초. 확인된 최단 경로 {len(self.best)}칸'
        else:
            self.msg = f'최단 경로 주행 완료: {took:.1f}초'
        self.get_logger().info(self.msg)

    # ------------------------------------------------------------------ state
    def publish_state(self):
        pose = self.pose()
        now = self.now()
        end = self.finished_at if self.phase == 'done' else now
        state = {
            'rows': self.rows, 'cols': self.cols, 'cell': self.cell, 'goal': list(self.goal),
            'phase': self.phase, 'mode': self.mode, 'msg': self.msg,
            'cur': list(self.cur) if self.cur else None, 'target': list(self.target) if self.target else None,
            'walls': self.walls.tolist(),
            'dist': [[None if v >= INF else int(v) for v in row] for row in self.dist],
            'visited': self.visited.tolist(),
            'trail': self.trail[-2000:],
            'best': [list(c) for c in self.best],
            'moves': self.moves,
            'elapsed': None if self.started_at is None else round(end - self.started_at, 1),
            'pose': None if pose is None else [round(v, 3) for v in pose],
        }
        self.state_pub.publish(String(data=json.dumps(state, ensure_ascii=False)))


def main():
    rclpy.init()
    node = MazeSolver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
