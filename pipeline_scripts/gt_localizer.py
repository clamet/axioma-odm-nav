#!/usr/bin/env python3
"""시뮬레이션 전용 '완벽한 위치추정' 노드 (AMCL 대체).

Gazebo의 실제 로봇 위치(ground truth)를 받아 map -> odom TF 를 계속 보정해서 발행한다.
EKF 오도메트리가 미끄러짐으로 틀어져도 Nav2는 항상 실제 위치를 알게 된다.
(odm_terrain.launch.py 는 static_map_odom:=false 로 띄워야 함: map->odom 발행자가 둘이면 충돌)

필요한 브리지 (다른 터미널):
  ros2 run ros_gz_bridge parameter_bridge \
    /world/ortho_world/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
    --ros-args -r /world/ortho_world/dynamic_pose/info:=/gt_poses
실행:
  python3 gt_localizer.py --ros-args -p use_sim_time:=true
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GtLocalizer(Node):
    def __init__(self):
        super().__init__('gt_localizer')
        self.model = self.declare_parameter('model', 'axioma').value
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.br = tf2_ros.TransformBroadcaster(self)
        self.gt = None
        self.seen = set()
        self.ticks = 0
        self.create_subscription(TFMessage, '/gt_poses', self.on_poses, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"'{self.model}' 의 Gazebo 실제 위치로 map->odom 을 보정합니다")

    def on_poses(self, msg):
        for t in msg.transforms:
            self.seen.add(t.child_frame_id)
            if t.child_frame_id == self.model:
                self.gt = t.transform

    def tick(self):
        self.ticks += 1
        if self.gt is None:
            if self.ticks % 100 == 0:
                self.get_logger().warn(
                    f"아직 '{self.model}' 위치를 못 받았습니다. /gt_poses 브리지 확인. "
                    f"받은 이름들: {sorted(self.seen)[:15]}")
            return
        try:
            ob = self.buf.lookup_transform('odom', 'base_footprint', Time())
        except Exception:
            return
        g, o = self.gt, ob.transform
        gyaw, oyaw = yaw_of(g.rotation), yaw_of(o.rotation)
        yaw = gyaw - oyaw
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = o.translation.x, o.translation.y
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=0.1)).to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = g.translation.x - (c * ox - s * oy)
        t.transform.translation.y = g.translation.y - (s * ox + c * oy)
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(GtLocalizer())


if __name__ == '__main__':
    main()
