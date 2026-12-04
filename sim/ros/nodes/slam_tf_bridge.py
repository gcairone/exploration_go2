#!/usr/bin/env python3
"""FAST-LIO /Odometry (camera_init -> body=livox_frame) -> the TF tree Nav2 expects.

  map -> odom            static identity (FAST-LIO has no loop closure: its odometry is already the global frame)
  map -> camera_init     static identity (frame of /cloud_registered)
  odom -> base_link      T_world_livox * inv(T_base_livox); base_link->livox_frame is the mount published by the robot
  /odom                  nav_msgs/Odometry with body-frame twist from finite differences (DWB needs the velocity)
"""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener


def mat(p, q):  # q = (x, y, z, w)
    x, y, z, w = q
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p; return T


def quat(R):
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1); w = s / 4; x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    else:
        i = np.argmax(np.diag(R)); j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k]); q = np.zeros(4); q[i] = s / 4; w = (R[k, j] - R[j, k]) / s
        q[j] = (R[j, i] + R[i, j]) / s; q[k] = (R[k, i] + R[i, k]) / s; x, y, z = q[:3]
    return np.array([x, y, z, w])


class Bridge(Node):
    def __init__(self):
        super().__init__("slam_tf_bridge")
        self.buf = Buffer(); self.listener = TransformListener(self.buf, self)
        self.tfb = TransformBroadcaster(self); self.stat = StaticTransformBroadcaster(self)
        self.T_livox_base = None; self.prev = None; self.vel = np.zeros(3)
        statics = []   # one call: with latched /tf_static a late joiner only gets the last message (rclpy Humble does not merge calls)
        for parent, child in (("map", "odom"), ("map", "camera_init")):
            t = TransformStamped(); t.header.frame_id = parent; t.child_frame_id = child; t.transform.rotation.w = 1.0; statics.append(t)
        self.stat.sendTransform(statics)
        self.pub = self.create_publisher(Odometry, "/odom", 20)
        self.create_subscription(Odometry, "/Odometry", self.on_odom, 50)

    def mount(self):
        try: t = self.buf.lookup_transform("base_link", "livox_frame", Time()).transform
        except Exception: return False
        T_base_livox = mat([t.translation.x, t.translation.y, t.translation.z], [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
        self.T_livox_base = np.linalg.inv(T_base_livox); return True

    def on_odom(self, m):
        if self.T_livox_base is None and not self.mount(): return
        p, q = m.pose.pose.position, m.pose.pose.orientation
        T = mat([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]) @ self.T_livox_base      # odom -> base_link
        qq = quat(T[:3, :3]); stamp = m.header.stamp; t = stamp.sec + stamp.nanosec * 1e-9
        tf = TransformStamped(); tf.header.stamp = stamp; tf.header.frame_id = "odom"; tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, T[:3, 3])
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, qq)
        self.tfb.sendTransform(tf)
        if self.prev is not None and t > self.prev[0]:
            dt = t - self.prev[0]; dT = np.linalg.inv(self.prev[1]) @ T          # motion in the previous base frame
            v = np.array([dT[0, 3], dT[1, 3], np.arctan2(dT[1, 0], dT[0, 0])]) / dt
            self.vel = 0.5 * self.vel + 0.5 * v                                   # light low-pass
        self.prev = (t, T)
        o = Odometry(); o.header.stamp = stamp; o.header.frame_id = "odom"; o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, T[:3, 3])
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = map(float, qq)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = map(float, self.vel)
        self.pub.publish(o)


def main():
    rclpy.init(); n = Bridge()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass


if __name__ == "__main__":
    main()
