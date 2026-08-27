#!/usr/bin/env python3
"""sim_monitor.py —— 订阅 /virtual_pose，实时打印 sim2ref / sim2prev 余弦相似度。

用法（宿主机，先启动 localizer 节点后）：
    export ROS_DOMAIN_ID=112
    source /opt/ros/humble/setup.bash
    python3 sim_monitor.py

sim2ref  = 当前帧 vs 第一帧(参考帧) -> 离起点多远(图像意义上)
sim2prev = 当前帧 vs 上一帧        -> 画面这一瞬间变化快不快
"""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class SimMonitor(Node):
    def __init__(self):
        super().__init__('sim_monitor')
        self.ref = None
        self.prev = None
        self.create_subscription(Float32MultiArray, '/virtual_pose', self.cb, 10)
        self.get_logger().info('等待 /virtual_pose ...（请先启动 localizer 节点）')

    def cb(self, msg):
        v = np.array(msg.data, dtype=np.float32)
        v = v / (np.linalg.norm(v) + 1e-8)
        if self.ref is None:
            self.ref = v
            self.prev = v
            self.get_logger().info('已存参考特征(第一帧)。现在移动小车，观察 sim2ref 下降。')
            return
        sim_ref = float(np.dot(v, self.ref))
        sim_prev = float(np.dot(v, self.prev))
        self.get_logger().info('sim2ref=%.4f   sim2prev=%.4f' % (sim_ref, sim_prev))
        self.prev = v


def main(args=None):
    rclpy.init(args=args)
    node = SimMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
