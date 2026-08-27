#!/usr/bin/env python3
"""evaluate_v2.py —— 定位精度评估 v2：同样加门控+平滑，量化改进（阶段4）。

相比 evaluate.py 多报两个关键指标：
  覆盖率   = 给出答案的帧 / 总帧（门控会主动"拒答"歧义帧）
  综合成功率 = 答对帧 / 总帧（把拒答当错，用于和旧版 94.2% 公平对比）

用法：和 evaluate.py 一样，遥控小车沿建图路线走一遍，Ctrl+C 看结果。
"""
import json
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry


def quat_to_yaw(x, y, z, w):
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return float(np.arctan2(siny, cosy))


class EvaluatorV2(Node):
    def __init__(self):
        super().__init__('evaluator_v2')
        self.declare_parameter('map_file', 'map.json')
        self.declare_parameter('feat_topic', '/virtual_pose')
        self.declare_parameter('pose_topic', '/M3Pro_1/odom')
        self.declare_parameter('threshold', 0.5)
        self.declare_parameter('min_conf', 0.4)
        self.declare_parameter('min_margin', 0.0)
        self.declare_parameter('smooth_win', 5)
        self.declare_parameter('warmup', 5)
        map_file = str(self.get_parameter('map_file').value)
        feat_topic = str(self.get_parameter('feat_topic').value)
        pose_topic = str(self.get_parameter('pose_topic').value)
        self.threshold = float(self.get_parameter('threshold').value)
        self.min_conf = float(self.get_parameter('min_conf').value)
        self.min_margin = float(self.get_parameter('min_margin').value)
        self.smooth_win = int(self.get_parameter('smooth_win').value)
        self.warmup = int(self.get_parameter('warmup').value)

        with open(map_file) as f:
            pts = json.load(f)['points']
        self.map_pos = np.array([p['pos'] for p in pts], dtype=np.float32)
        self.map_feat = np.array([p['feat'] for p in pts], dtype=np.float32)
        self.map_feat /= (np.linalg.norm(self.map_feat, axis=1, keepdims=True) + 1e-8)
        self.get_logger().info('已加载 %d 个参考点，开始评估 v2（Ctrl+C 停止并打印结果）' % len(pts))

        self.latest_pose = None
        self.last_feat = None
        self.recent = deque(maxlen=self.smooth_win)
        self.total = 0       # 去重后的总帧
        self.frame_idx = 0   # 原始帧计数（含预热）
        self.answered = 0    # 通过门控、给出答案的帧
        self.errors = []     # 给出答案帧的误差
        self.create_subscription(Float32MultiArray, feat_topic, self.on_feat, 10)
        self.create_subscription(Odometry, pose_topic, self.on_pose, 10)

    def on_pose(self, msg):
        p = msg.pose.pose
        q = p.orientation
        self.latest_pose = (p.position.x, p.position.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def on_feat(self, msg):
        if self.latest_pose is None:
            return
        v = np.array(msg.data, dtype=np.float32)
        v = v / (np.linalg.norm(v) + 1e-8)
        if self.last_feat is not None and float(np.dot(v, self.last_feat)) > 0.9999:
            return  # 相机没更新的重复帧
        self.last_feat = v
        self.frame_idx += 1
        if self.frame_idx <= self.warmup:
            self.get_logger().info('预热中：跳过启动瞬态帧 %d/%d' % (self.frame_idx, self.warmup))
            return
        self.total += 1

        sims = self.map_feat @ v
        order = np.argsort(sims)[::-1]
        top1, top2 = int(order[0]), int(order[1])
        conf = float(sims[top1])
        margin = conf - float(sims[top2])

        if conf < self.min_conf or margin < self.min_margin:
            self.get_logger().warn('拒答: conf=%.3f margin=%.3f' % (conf, margin))
            return  # 算进 total，但不给答案

        self.recent.append(self.map_pos[top1])
        xs = [p[0] for p in self.recent]
        ys = [p[1] for p in self.recent]
        sx, sy = float(np.median(xs)), float(np.median(ys))
        tx, ty, _ = self.latest_pose
        err = float(np.hypot(sx - tx, sy - ty))
        self.answered += 1
        self.errors.append(err)
        self.get_logger().info('err=%.3f m  conf=%.3f margin=%.3f' % (err, conf, margin))

    def report(self):
        print('\n========== 评估结果 v2 ==========')
        if self.total == 0:
            print('没有样本')
            return
        cov = self.answered / self.total * 100.0
        print('总帧数          : %d' % self.total)
        print('回答帧数        : %d' % self.answered)
        print('覆盖率          : %.1f%%' % cov)
        if not self.errors:
            print('没有给出任何答案（门控太严，放宽 min_conf / min_margin）')
            return
        e = np.array(self.errors)
        n_ok = int(np.sum(e < self.threshold))
        ok_answered = n_ok / self.answered * 100.0
        ok_total = n_ok / self.total * 100.0
        print('--- 仅看"给了答案"的帧 ---')
        print('平均误差        : %.3f m' % e.mean())
        print('中位误差        : %.3f m' % np.median(e))
        print('最大误差        : %.3f m' % e.max())
        print('成功率(答对/已答) : %.1f%%' % ok_answered)
        print('--- 端到端(拒答也算错) ---')
        print('综合成功率      : %.1f%%' % ok_total)


def main(args=None):
    rclpy.init(args=args)
    node = EvaluatorV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
