#!/usr/bin/env python3
"""build_map.py —— 采图建图脚本（阶段1，支持手动 + 自动采点）。

同时订阅：
  /virtual_pose  (std_msgs/Float32MultiArray, 768维特征)
  /M3Pro_1/odom  (nav_msgs/Odometry, 真值位姿)

【手动模式】在运行它的终端里敲键盘：
  回车        记录当前(特征 + 真值坐标)为一个参考点
  s           保存到 map.json
  q           保存并退出

【自动模式】用 -p 参数开启，可单独或同时用：
  auto_min_dist=D  每移动 >= D 米记录一次（推荐，间距均匀、停车不重复记）
  auto_min_dyaw=T  每转 >= T 度记录一次（原地旋转时 x/y 不变也能采点）
  auto_every=N     每收到 N 个位置信号记录一次（注意：停车时会重复记同一个点）
  例：python3 build_map.py --ros-args -p auto_min_dist:=0.3 -p auto_min_dyaw:=30
"""
import json
import select
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry


def quat_to_yaw(x, y, z, w):
    """四元数 -> 偏航角 yaw（绕Z轴）。"""
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return float(np.arctan2(siny, cosy))


def angle_diff(a, b):
    """偏航角差 a-b，折到 [-pi, pi]，避免 ±180° 边界跳变。"""
    return float((a - b + np.pi) % (2.0 * np.pi) - np.pi)


class MapBuilder(Node):
    def __init__(self):
        super().__init__('map_builder')
        self.declare_parameter('feat_topic', '/virtual_pose')
        self.declare_parameter('pose_topic', '/M3Pro_1/odom')
        self.declare_parameter('out_file', 'map.json')
        self.declare_parameter('auto_min_dist', 0.0)  # 0=关
        self.declare_parameter('auto_min_dyaw', 0)    # 0=关，单位：度（整数）
        self.declare_parameter('auto_every', 0)       # 0=关
        feat_topic = str(self.get_parameter('feat_topic').value)
        pose_topic = str(self.get_parameter('pose_topic').value)
        self.out_file = str(self.get_parameter('out_file').value)
        self.auto_min_dist = float(self.get_parameter('auto_min_dist').value)
        self.auto_min_dyaw = float(self.get_parameter('auto_min_dyaw').value)
        self.auto_every = int(self.get_parameter('auto_every').value)

        self.latest_feat = None
        self.latest_pose = None
        self.points = []
        self.msg_count = 0
        self.last_recorded_pos = None
        self.last_recorded_yaw = None

        self.create_subscription(Float32MultiArray, feat_topic, self.on_feat, 10)
        self.create_subscription(Odometry, pose_topic, self.on_pose, 10)
        auto = []
        if self.auto_min_dist > 0:
            auto.append('每 %.2f 米自动记' % self.auto_min_dist)
        if self.auto_min_dyaw > 0:
            auto.append('每转 %.1f 度自动记' % self.auto_min_dyaw)
        if self.auto_every > 0:
            auto.append('每 %d 个信号自动记' % self.auto_every)
        self.get_logger().info(
            '就绪。手动: 回车=存点, s=保存, q=退出。自动: %s'
            % ('/'.join(auto) if auto else '未开启'))

    def on_feat(self, msg):
        self.latest_feat = np.array(msg.data, dtype=np.float32)

    def on_pose(self, msg):
        p = msg.pose.pose
        q = p.orientation
        self.latest_pose = (p.position.x, p.position.y,
                            quat_to_yaw(q.x, q.y, q.z, q.w))
        self.msg_count += 1
        self.maybe_auto_record()

    def maybe_auto_record(self):
        if self.latest_feat is None or self.latest_pose is None:
            return
        # 方式一：每 N 个位置信号记一次
        if self.auto_every > 0 and self.msg_count % self.auto_every == 0:
            self.record()
            return
        # 方式二：每移动 >= D 米记一次
        if self.auto_min_dist > 0.0:
            x, y, _ = self.latest_pose
            if self.last_recorded_pos is None:
                self.record()  # 第一个点直接记
                return
            dx = x - self.last_recorded_pos[0]
            dy = y - self.last_recorded_pos[1]
            if float(np.hypot(dx, dy)) >= self.auto_min_dist:
                self.record()
                return
        # 方式三：每转 >= T 度记一次（原地旋转也能采点）
        if self.auto_min_dyaw > 0.0:
            _, _, yaw = self.latest_pose
            if self.last_recorded_yaw is None:
                self.record()  # 第一个点直接记
                return
            if abs(angle_diff(yaw, self.last_recorded_yaw)) >= np.radians(self.auto_min_dyaw):
                self.record()

    def record(self):
        if self.latest_feat is None or self.latest_pose is None:
            self.get_logger().warn('还没有特征/位姿数据，稍等再试')
            return
        x, y, yaw = self.latest_pose
        self.points.append({'pos': [x, y, yaw], 'feat': self.latest_feat.tolist()})
        self.last_recorded_pos = (x, y)
        self.last_recorded_yaw = yaw
        self.get_logger().info(
            '已存第 %d 个点: x=%.3f y=%.3f yaw=%.3f' % (len(self.points), x, y, yaw))

    def save(self):
        if not self.points:
            self.get_logger().warn('还没有存任何点，先回车存点')
            return
        with open(self.out_file, 'w') as f:
            json.dump({'points': self.points}, f)
        self.get_logger().info('已保存 %d 个点到 %s' % (len(self.points), self.out_file))


def main(args=None):
    rclpy.init(args=args)
    node = MapBuilder()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        # 非阻塞读取键盘
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if not r:
            continue
        line = sys.stdin.readline()
        if not line:  # EOF
            break
        c = line.strip().lower()
        if c == '':
            node.record()
        elif c in ('s', 'save'):
            node.save()
        elif c in ('q', 'quit', 'exit'):
            node.save()
            break
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
