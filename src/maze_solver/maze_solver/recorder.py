"""Record a MuJoCo video of one run: the simulator's own scene, rendered offscreen from a fixed camera.

The robot pose comes from /ground_truth and the wheel angles from /joint_states, so the picture is what the
simulator holds. Its trail (blue) and the current Nav2 target (yellow) are drawn into the scene.

  ros2 run maze_solver record_mujoco --ros-args -p use_sim_time:=true -p output:=/abs/out.mp4
"""
import json
import math
from pathlib import Path

import cv2
import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .record import FfmpegWriter, RunClip


class MujocoRecorder(Node):
    def __init__(self):
        super().__init__('mujoco_recorder')
        p = self.declare_parameter
        scene = p('scene', str(Path.home() / '.cache/pinky_mujoco/scene.xml')).value
        self.output = p('output', 'mujoco_run.mp4').value
        self.fps = p('fps', 30).value
        self.w, self.h = p('width', 1280).value, p('height', 720).value
        state_topic = p('state_topic', '/maze_explorer/state').value
        self.title = p('title', 'Pinky Pro - mode 2 frontier exploration (MuJoCo)').value

        self.model = mujoco.MjModel.from_xml_path(scene)
        self.model.vis.quality.offsamples = 8
        self.model.vis.quality.shadowsize = 4096
        self.model.vis.global_.offwidth = max(self.model.vis.global_.offwidth, self.w)
        self.model.vis.global_.offheight = max(self.model.vis.global_.offheight, self.h)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.base_z = float(self.data.qpos[2])
        self.renderer = mujoco.Renderer(self.model, self.h, self.w)
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[1] = 0  # collision shapes
        self.cam = mujoco.MjvCamera()
        self.cam.lookat[:] = [0.75, -0.80, 0.0]
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 3.4, 115, -58

        self.pose = None
        self.state = {}
        self.trail = []
        self.clip = RunClip(self.fps)
        self.writer = None
        self.create_subscription(PoseStamped, '/ground_truth', self.on_truth, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(String, state_topic, self.on_state, 10)
        self.create_timer(1.0 / self.fps, self.tick)
        self.get_logger().info(f'waiting for the run to start -> {self.output}')

    def on_truth(self, msg):
        q = msg.pose.orientation
        p = msg.pose.position
        self.pose = (p.x, p.y, q.z, q.w)
        if self.clip.t0 is not None and not self.clip.finished and \
                (not self.trail or math.hypot(p.x - self.trail[-1][0], p.y - self.trail[-1][1]) > 0.02):
            self.trail.append((p.x, p.y))

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            try:
                self.data.qpos[self.model.joint(name).qposadr[0]] = pos
            except KeyError:
                pass

    def on_state(self, msg):
        self.state = json.loads(msg.data)

    def add_geom(self, kind, size, pos, rgba, mat=None):
        scn = self.renderer.scene
        if scn.ngeom >= scn.maxgeom:
            return None
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, kind, np.asarray(size, float), np.asarray(pos, float),
                            np.eye(3).flatten() if mat is None else mat, np.asarray(rgba, np.float32))
        scn.ngeom += 1
        return g

    def render(self):
        x, y, qz, qw = self.pose
        self.data.qpos[0:3] = [x, y, self.base_z]
        self.data.qpos[3:7] = [qw, 0.0, 0.0, qz]
        mujoco.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera=self.cam, scene_option=self.opt)
        pts = self.trail + [(x, y)]
        for a, b in zip(pts[:-1], pts[1:]):
            g = self.add_geom(mujoco.mjtGeom.mjGEOM_CAPSULE, [0.01, 0, 0], [0, 0, 0], [0.15, 0.45, 1.0, 0.9])
            if g is None:
                break
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.01, [a[0], a[1], 0.01], [b[0], b[1], 0.01])
        target = self.state.get('target')
        if target and self.state.get('phase') in ('exploring', 'to_goal'):
            self.add_geom(mujoco.mjtGeom.mjGEOM_CYLINDER, [0.05, 0.004, 0], [target[0], target[1], 0.006],
                          [1.0, 0.85, 0.1, 0.8])
        img = self.renderer.render()
        return self.overlay(img)

    def overlay(self, img):
        img = np.ascontiguousarray(img)
        s = self.state
        phase = s.get('phase', '')
        label = {'exploring': 'exploring frontiers', 'to_goal': 'green tile found -> going there',
                 'done': 'arrived on the green tile', 'failed': 'goal not found'}.get(phase, phase)
        lines = [self.title,
                 f't = {self.clip.duration:5.1f} s   travelled {s.get("travelled", 0):.2f} m   '
                 f'Nav2 goals {s.get("goals", 0)}   {label}']
        cv2.rectangle(img, (0, 0), (self.w, 66), (20, 24, 30), -1)
        for i, text in enumerate(lines):
            cv2.putText(img, text, (16, 28 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7 if i == 0 else 0.62,
                        (235, 235, 235) if i == 0 else (150, 210, 255), 1 + (i == 0), cv2.LINE_AA)
        return img

    def tick(self):
        if self.pose is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        n = self.clip.frames_due(t, self.state.get('phase'))
        if n:
            if self.writer is None:
                self.writer = FfmpegWriter(self.output, self.w, self.h, self.fps)
                self.get_logger().info('recording')
            self.writer.write(self.render(), n)
        if self.clip.finished and self.writer is not None:
            self.writer.close()
            self.writer = None
            self.get_logger().info(f'saved {self.output} ({self.clip.duration:.1f} s)')
            raise SystemExit


def main():
    rclpy.init()
    node = MujocoRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node.writer is not None:
            node.writer.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
