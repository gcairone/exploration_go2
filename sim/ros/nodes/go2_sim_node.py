#!/usr/bin/env python3
"""Simulated Unitree Go2 + Livox Mid-360 as ONE ROS2 node, behaving like the physical robot.

Inside: MuJoCo physics, low-level controller (gait + MPC + WBC, torque level), Mid-360 ray-cast model with
post-processing, IMU model. Outside (ROS2 interface, what the robot exposes):
  sub  /cmd_vel               geometry_msgs/Twist       body-frame vx, vy, wz (zeroed after `cmd_timeout` s of silence)
  pub  /livox/lidar           livox_ros_driver2/CustomMsg  10 Hz, per-point offset_time (ns), reflectivity, line
  pub  /livox/imu             sensor_msgs/Imu            200 Hz, linear_acceleration in g (like the Livox driver)
  pub  /clock                 rosgraph_msgs/Clock        simulated time (run every other node with use_sim_time:=true)
  pub  /tf_static             base_link -> livox_frame   (mount pose)
  pub  /ground_truth/odom     nav_msgs/Odometry          world -> livox_frame, ONLY for evaluation
Parameters: maze (maze .txt or world .json from make_worlds.py; a .json carries its own start pose), start_row, start_col, start_yaw, rtf (1.0 = real time, 0 = as fast as possible), cmd_timeout,
            lidar_pos [x,y,z], lidar_rpy [r,p,y], wall_height (m, 2.4), ceiling (true)
"""
import pathlib, struct, sys, threading, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg

SIM = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM / "core"))
from go2_sim import Go2Sim                                    # noqa: E402
from world import read_maze, maze_edit, compose, cell_xy      # noqa: E402
import worlds                                                 # noqa: E402
from mid360 import SensorRig, LidarCfg, add_imu_site, rot_rpy  # noqa: E402

G = 9.81
POINT = np.dtype([("offset_time", "<u4"), ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                  ("reflectivity", "u1"), ("tag", "u1"), ("line", "u1"), ("pad", "u1")])   # CDR stride 20


def stamp(t_ns):
    return Time(sec=int(t_ns // 10**9), nanosec=int(t_ns % 10**9))


class Go2SimNode(Node):
    def __init__(self):
        super().__init__("go2_sim")
        from rcl_interfaces.msg import ParameterDescriptor
        P = lambda n, d: self.declare_parameter(n, d, ParameterDescriptor(dynamic_typing=True))   # `rtf:=0` / `start_row:=32` arrive as ints
        maze = P("maze", str(SIM / "mazes/maze.txt")).value
        r, c = float(P("start_row", 7.5).value), float(P("start_col", 6).value)   # fractional = between cell centres
        yaw = float(P("start_yaw", 0.0).value)
        wall_h = float(P("wall_height", 2.4).value); ceiling = bool(P("ceiling", True).value)
        self.rtf = float(P("rtf", 1.0).value); self.cmd_timeout = float(P("cmd_timeout", 0.5).value)
        lcfg = LidarCfg(pos=tuple(P("lidar_pos", [0.0, 0.0, 0.10]).value), rpy=tuple(P("lidar_rpy", [0.0, 0.0, 0.0]).value))
        if maze.endswith(".json"):                 # box world (worlds.py): geometry, ceilings and start pose come from the spec
            spec = worlds.load(maze); x, y, yaw = spec["start"]; wedit = worlds.spec_edit(spec)
        else:
            rows = read_maze(maze); x, y = cell_xy(r, c); wedit = maze_edit(rows, wall_h, ceiling)
        self.sim = Go2Sim(world_edit=compose(wedit, add_imu_site(cfg=lcfg)), start=(x, y, yaw))
        self.rig = SensorRig(self.sim, lcfg)
        self.sim.advance(1.5)                      # let the robot settle before sensors start
        self.rig.next_tick = self.sim.data.time + self.rig.tick; self.rig._buf = []; self.rig._poses = []; self.rig._t0 = None
        self.cmd = (0.0, 0.0, 0.0); self.cmd_t = -1e9; self.lcfg = lcfg
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.pub_lidar = self.create_publisher(CustomMsg, "/livox/lidar", 5)
        self.pub_imu = self.create_publisher(Imu, "/livox/imu", 400)
        self.pub_clock = self.create_publisher(Clock, "/clock", 50)
        self.pub_gt = self.create_publisher(Odometry, "/ground_truth/odom", 20)
        self.publish_static_tf(lcfg)
        self.stats = dict(scans=0, wall0=time.time(), t0=self.sim.data.time, maxtilt=0.0)
        self.run = True
        self.thread = threading.Thread(target=self.loop, daemon=True); self.thread.start()
        self.get_logger().info(f"go2_sim ready: start cell ({r},{c}) -> ({x:.2f},{y:.2f}), rtf={self.rtf}")

    def publish_static_tf(self, lcfg):
        q = np.zeros(4); import mujoco; mujoco.mju_mat2Quat(q, rot_rpy(*lcfg.rpy).ravel())
        tf = TransformStamped(); tf.header.frame_id = "base_link"; tf.child_frame_id = "livox_frame"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, lcfg.pos)
        tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = map(float, q)
        self.static_tf = StaticTransformBroadcaster(self); self.static_tf.sendTransform(tf)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z); self.cmd_t = self.sim.data.time

    # ---- message builders -------------------------------------------------------------------------------
    def lidar_msg(self, scan):
        n = len(scan["points"]); t0 = int(round(scan["t0"] * 1e9))
        h = CustomMsg(); h.header.stamp = stamp(t0); h.header.frame_id = "livox_frame"
        h.timebase = t0; h.point_num = n; h.lidar_id = 0
        arr = np.zeros(n, POINT); arr["offset_time"] = np.round(scan["dt"] * 1e9)
        arr["x"], arr["y"], arr["z"] = scan["points"].T
        arr["reflectivity"] = scan["intensity"].astype(np.uint8); arr["line"] = np.arange(n) % 4
        return serialize_message(h)[:-4] + struct.pack("<I", n) + arr.tobytes()   # CDR, sequence appended raw

    def imu_msg(self, t, acc, gyr):
        m = Imu(); m.header.stamp = stamp(int(round(t * 1e9))); m.header.frame_id = "livox_frame"
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, gyr)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, acc / G)   # g, as Livox
        return m

    def gt_msg(self, t):
        d = self.sim.data; s = self.rig.lidar.site
        R = d.site_xmat[s].reshape(3, 3); q = np.zeros(4); import mujoco; mujoco.mju_mat2Quat(q, R.ravel())
        m = Odometry(); m.header.stamp = stamp(int(round(t * 1e9))); m.header.frame_id = "world"; m.child_frame_id = "livox_frame"
        p = d.site_xpos[s]; m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, p)
        m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z = map(float, q)
        return m

    # ---- real-time loop ---------------------------------------------------------------------------------
    def loop(self):
        sim, rig = self.sim, self.rig; wall0 = time.time(); t0 = sim.data.time; last_cmd = None; last_log = time.time()
        clk = Clock()
        while self.run and rclpy.ok():
            t = sim.data.time
            cmd = self.cmd if t - self.cmd_t <= self.cmd_timeout else (0.0, 0.0, 0.0)
            if cmd != last_cmd: sim.set_cmd_vel(*cmd); last_cmd = cmd
            imu, scan = rig.step()
            if imu is None: continue
            t = sim.data.time
            clk.clock = stamp(int(round(t * 1e9))); self.pub_clock.publish(clk)
            self.pub_imu.publish(self.imu_msg(*imu))
            if scan is not None:
                self.pub_lidar.publish(self.lidar_msg(scan)); self.pub_gt.publish(self.gt_msg(t)); self.stats["scans"] += 1
            tilt = sim.tilt_deg(); self.stats["maxtilt"] = max(self.stats["maxtilt"], tilt)
            if tilt > 60 and self.run:
                self.get_logger().error(f"robot fell (tilt {tilt:.0f} deg) at t={t:.1f}s"); self.run = False
            if self.rtf > 0:                                     # pace to wall clock
                ahead = (t - t0) / self.rtf - (time.time() - wall0)
                if ahead > 0.0005: time.sleep(ahead)
            if time.time() - last_log > 5:
                el = time.time() - last_log; last_log = time.time()
                self.get_logger().info(f"t={t:.1f}s scans={self.stats['scans']} max_tilt={self.stats['maxtilt']:.1f} "
                                       f"cmd={tuple(round(c, 2) for c in cmd)}")


def main():
    rclpy.init(); node = Go2SimNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    node.run = False; rclpy.shutdown()


if __name__ == "__main__":
    main()
