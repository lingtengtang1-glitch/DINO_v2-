#!/usr/bin/env python3
"""localize_v2.py —— 视觉定位 v2：门控 + 中值平滑 + 真值对照。

三层防护：
  1) 门控：top-1 相似度不够高(conf)，或 top-1/top-2 太接近(margin)时，
     判定为"不确定"，不硬猜坐标 —— 宁可说不知道，也不报错位置。
  2) 平滑：对最近 smooth_win 帧的匹配结果取中值，冲掉偶发的"认错地方"。
  3) 预热：启动头几帧平滑窗口未满，属瞬态，跳过不报。

仿真里默认订阅 /M3Pro_1/odom 当真值，逐帧并排打印"推理坐标 vs Isaac Sim 坐标"；
Ctrl+C 时汇总最近 summary_win 帧 —— 把车停在某个随机位置，这个汇总就是该点的定位读数。
真机上没有零协方差真值，用 -p truth_topic:='' 关掉对照即可。

所有阈值都是 ROS 参数，可用 -p 覆盖，例如：
  python3 localize_v2.py --ros-args -p min_margin:=0.03 -p smooth_win:=7
  python3 localize_v2.py --ros-args -p truth_topic:=''     # 真机，无真值
"""
import json
import math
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


def wrap_deg(rad):
    """把弧度角差折算成 [-180, 180) 度。"""
    d = math.degrees(rad)
    return (d + 180.0) % 360.0 - 180.0


def median_yaw(yaws):
    """角度取中值不能直接 median（0/360 处会跳），走 sin/cos 分量。"""
    s = float(np.median([math.sin(y) for y in yaws]))
    c = float(np.median([math.cos(y) for y in yaws]))
    return float(math.atan2(s, c))


class VisualLocalizerV2(Node):
    def __init__(self):
        super().__init__('visual_localizer_v2')
        self.declare_parameter('map_file', 'map.json')
        self.declare_parameter('feat_topic', '/virtual_pose')
        self.declare_parameter('truth_topic', '/M3Pro_1/odom')  # ''=不做真值对照
        self.declare_parameter('min_conf', 0.4)     # 绝对相似度下限
        self.declare_parameter('min_margin', 0.0)   # top1-top2 最小间隔（0=关）
        self.declare_parameter('smooth_win', 5)     # 中值滤波窗口(帧)
        self.declare_parameter('warmup', 5)         # 启动跳过的瞬态帧数
        self.declare_parameter('summary_win', 20)   # Ctrl+C 汇总用的帧数
        map_file = str(self.get_parameter('map_file').value)
        feat_topic = str(self.get_parameter('feat_topic').value)
        self.truth_topic = str(self.get_parameter('truth_topic').value)
        self.min_conf = float(self.get_parameter('min_conf').value)
        self.min_margin = float(self.get_parameter('min_margin').value)
        self.smooth_win = int(self.get_parameter('smooth_win').value)
        self.warmup = int(self.get_parameter('warmup').value)
        summary_win = int(self.get_parameter('summary_win').value)

        with open(map_file) as f:
            pts = json.load(f)['points']
        self.map_pos = np.array([p['pos'] for p in pts], dtype=np.float32)
        self.map_feat = np.array([p['feat'] for p in pts], dtype=np.float32)
        self.map_feat /= (np.linalg.norm(self.map_feat, axis=1, keepdims=True) + 1e-8)
        self.get_logger().info('已加载地图: %d 个参考点 (min_conf=%.2f min_margin=%.3f win=%d)'
                               % (len(pts), self.min_conf, self.min_margin, self.smooth_win))

        self.latest_truth = None
        self.last_feat = None
        self.frame_idx = 0
        self.recent = deque(maxlen=self.smooth_win)
        self.history = deque(maxlen=summary_win)   # (pred_xyyaw, truth_xyyaw or None)
        self.create_subscription(Float32MultiArray, feat_topic, self.on_feat, 10)
        if self.truth_topic:
            self.create_subscription(Odometry, self.truth_topic, self.on_truth, 10)
            self.get_logger().info('真值对照已开启，订阅 %s' % self.truth_topic)
        else:
            self.get_logger().info('真值对照已关闭（只输出推理坐标）')

    def on_truth(self, msg):
        p = msg.pose.pose
        q = p.orientation
        self.latest_truth = (p.position.x, p.position.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def on_feat(self, msg):
        v = np.array(msg.data, dtype=np.float32)
        v = v / (np.linalg.norm(v) + 1e-8)
        if self.last_feat is not None and float(np.dot(v, self.last_feat)) > 0.9999:
            return  # 相机没更新的重复帧
        self.last_feat = v
        self.frame_idx += 1
        if self.frame_idx <= self.warmup:
            self.get_logger().info('预热中：跳过启动瞬态帧 %d/%d' % (self.frame_idx, self.warmup))
            return

        sims = self.map_feat @ v
        order = np.argsort(sims)[::-1]
        top1, top2 = int(order[0]), int(order[1])
        conf = float(sims[top1])
        margin = conf - float(sims[top2])

        if conf < self.min_conf or margin < self.min_margin:
            self.get_logger().warn(
                '不确定(歧义): conf=%.3f margin=%.3f  top2=[%d,%d]  -> 不输出坐标'
                % (conf, margin, top1, top2))
            return

        self.recent.append(self.map_pos[top1])
        sx = float(np.median([p[0] for p in self.recent]))
        sy = float(np.median([p[1] for p in self.recent]))
        syaw = median_yaw([float(p[2]) for p in self.recent])
        truth = self.latest_truth
        self.history.append(((sx, sy, syaw), truth))

        head = ('[%4d] 推理 x=%7.3f y=%7.3f yaw=%7.1f'
                % (self.frame_idx, sx, sy, math.degrees(syaw)))
        if truth is None:
            tail = ('|  真值 等待 %s  |  conf=%.3f match=#%d'
                    % (self.truth_topic or '(已关闭)', conf, top1))
        else:
            tx, ty, tyaw = truth
            tail = ('|  真值 x=%7.3f y=%7.3f yaw=%7.1f  |  dxy=%.3fm dyaw=%6.1f  conf=%.3f match=#%d'
                    % (tx, ty, math.degrees(tyaw), math.hypot(sx - tx, sy - ty),
                       wrap_deg(syaw - tyaw), conf, top1))
        self.get_logger().info(head + '  ' + tail)

    def report(self):
        """Ctrl+C 时汇总最近若干帧 —— 车停在原地时，这就是该点的定位读数。"""
        print('\n========== 最近 %d 帧汇总（当前位置读数）==========' % len(self.history))
        if not self.history:
            print('没有样本（没收到特征，或全被门控/预热挡掉了）')
            return
        preds = [h[0] for h in self.history]
        px = float(np.median([p[0] for p in preds]))
        py = float(np.median([p[1] for p in preds]))
        pyaw = median_yaw([p[2] for p in preds])
        print('推理坐标  : x=%.3f  y=%.3f  yaw=%.1f' % (px, py, math.degrees(pyaw)))

        truths = [h[1] for h in self.history if h[1] is not None]
        if not truths:
            print('真值坐标  : 无（truth_topic 已关闭或没收到消息）')
            return
        tx = float(np.median([t[0] for t in truths]))
        ty = float(np.median([t[1] for t in truths]))
        tyaw = median_yaw([t[2] for t in truths])
        print('真值坐标  : x=%.3f  y=%.3f  yaw=%.1f' % (tx, ty, math.degrees(tyaw)))
        print('位置偏差  : dx=%+.3f  dy=%+.3f  距离=%.3f m'
              % (px - tx, py - ty, math.hypot(px - tx, py - ty)))
        print('朝向偏差  : %+.1f' % wrap_deg(pyaw - tyaw))

        errs = np.array([math.hypot(p[0] - t[0], p[1] - t[1])
                         for p, t in self.history if t is not None])
        print('逐帧误差  : 中位 %.3f m / 最大 %.3f m（%d 帧）'
              % (float(np.median(errs)), float(errs.max()), len(errs)))


def main(args=None):
    rclpy.init(args=args)
    node = VisualLocalizerV2()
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
