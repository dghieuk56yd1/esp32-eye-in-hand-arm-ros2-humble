#!/usr/bin/env python3
"""Vật GIẢ: báo cho robot là có vật trên bàn, để tay chạy đủ các bước mà không cần vật và camera.
Runs instead of camera.sh and vision.sh: computes where an object at a given place on the table would be in the camera
picture, and publishes that as /vision/target, like YOLO does.   Start it with ./scripts/fake_object.sh"""
import math
import os
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose

from arm_ibvs.kinematics import Chain

CALIB = Path(__file__).resolve().parent.parent / "ros2_ws/src/arm_bringup/config/wrist_camera.yaml"
SPOTS = [(0.26, 0.03), (0.24, -0.04), (0.28, 0.00)]   # m from the base: forward, left. The next one after each grasp
# moving to and fro, for ALIGN_ONLY=1: metres forward, metres sideways, and which joints that tests
MOVES = {"ngang": (0.0, 0.07, "đế (J1)"), "doc": (0.05, 0.0, "vai, khuỷu, gập cổ tay (J2, J3, J5)"),
         "tron": (0.035, 0.07, "đế, vai, khuỷu, gập cổ tay")}
CENTRE, PERIOD = (0.25, 0.0), 20.0                    # m, s for one round: at most 2.2 cm/s
HEIGHT, SIZE, RATE = 0.02, 0.06, 15.0                 # m above the table, m, pictures per second


class FakeObject(Node):
    def __init__(self, spots, cls, move=None):
        super().__init__("fake_object")
        c = yaml.safe_load(CALIB.read_text())
        self.w, self.h, self.k = c["image_width"], c["image_height"], [float(v) for v in c["camera_matrix"]["data"]]
        self.spots, self.cls, self.i = spots, cls, 0
        self.move, self.t = move, 0.0                      # t: s that the object has been moving
        self.chain, self.q, self.state, self.shown = None, {}, "", None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(String, "/ibvs/state", self.on_state, 10)
        self.pub = self.create_publisher(Detection2D, "/vision/target", 10)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", qos_profile_sensor_data)
        self.create_timer(1.0 / RATE, self.step)
        self.tell()

    def tell(self):
        if self.move:
            self.get_logger().info(f"VẬT GIẢ '{self.cls}' chạy {self.move}, để thử {MOVES[self.move][2]}")
            return
        x, y = self.spots[self.i]
        side = "giữa" if abs(y) < 0.005 else f"{abs(y) * 100:.0f} cm bên {'trái' if y > 0 else 'phải'}"
        self.get_logger().info(f"VẬT GIẢ '{self.cls}': cách đế {x * 100:.0f} cm ra phía trước, {side}")

    def place(self):
        if not self.move:
            return self.spots[self.i]
        if self.state == "ALIGN" and self.shown:           # waits while the arm looks for it
            self.t += 1.0 / RATE
        forward, side, _ = MOVES[self.move]
        a = 2 * math.pi * self.t / PERIOD
        return CENTRE[0] + forward * (math.cos(a) - 1 if side else math.sin(a)), CENTRE[1] + side * math.sin(a)

    def on_urdf(self, msg):
        self.chain = Chain(msg.data, "base_link", "camera_optical_frame")

    def on_js(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def on_state(self, msg):
        if msg.data != self.state and msg.data == "RELEASE":   # "put away": the next object lies somewhere else
            self.i = (self.i + 1) % len(self.spots)
            self.tell()
        self.state = msg.data

    def step(self):
        info = CameraInfo(width=self.w, height=self.h, k=self.k)
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = "camera_optical_frame"
        self.pub_info.publish(info)
        if self.chain is None or not self.q:
            return
        cam = self.chain.fk(self.q)
        x, y, z = cam[:3, :3].T @ (np.array([*self.place(), HEIGHT]) - cam[:3, 3])
        u, v = (self.k[0] * x / z + self.k[2], self.k[4] * y / z + self.k[5]) if z > 0.03 else (-1.0, -1.0)
        seen = 0 < u < self.w and 0 < v < self.h
        if seen != self.shown:
            self.shown = seen
            self.get_logger().info("camera thấy vật giả" if seen else "vật giả ở ngoài hình camera")
        if not seen:
            return
        d = Detection2D(header=info.header)
        d.bbox.center.position.x, d.bbox.center.position.y = float(u), float(v)
        d.bbox.center.theta = math.nan                         # direction unknown: the wrist does not turn
        d.bbox.size_x = d.bbox.size_y = self.k[0] * SIZE / z
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id, hyp.hypothesis.score = self.cls, 1.0
        d.results.append(hyp)
        self.pub.publish(d)


def main():
    spots, move = SPOTS, None
    if len(sys.argv) == 2 and sys.argv[1] in MOVES:
        move = sys.argv[1]
    elif len(sys.argv) == 3:
        spots = [(float(sys.argv[1]), float(sys.argv[2]))]
        if not 0.18 <= math.hypot(*spots[0]) <= 0.32:
            sys.exit("!! Chỗ này ngoài tầm: vật phải cách đế từ 0.18 đến 0.32 m")
    elif len(sys.argv) != 1:
        sys.exit("!! Cách dùng: ./scripts/fake_object.sh [x y | ngang | doc | tron]   (x, y: mét), ví dụ: "
                 "./scripts/fake_object.sh 0.26 0.03")
    rclpy.init()
    node = FakeObject(spots, os.environ.get("CLS", "bottle"), move)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
