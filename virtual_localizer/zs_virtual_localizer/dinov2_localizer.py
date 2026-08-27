"""DINOv2 视觉定位节点：RGB 图像 -> DINOv2 特征 -> /virtual_pose。"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from zs_virtual_localizer.model import DinoV2Extractor


class DinoV2Localizer(Node):
    def __init__(self):
        super().__init__('dinov2_localizer')
        # 可配置参数
        self.declare_parameter('image_topic', '/image_raw')     # 输入 RGB 图像话题
        self.declare_parameter('pose_topic', '/virtual_pose')   # 输出话题
        self.declare_parameter('rate', 7.0)                     # 输出频率 5~10Hz
        self.declare_parameter('model_name', 'dinov2_vitb14')

        image_topic = str(self.get_parameter('image_topic').value)
        pose_topic = str(self.get_parameter('pose_topic').value)
        rate = float(self.get_parameter('rate').value)
        model_name = str(self.get_parameter('model_name').value)

        self.get_logger().info('加载 DINOv2 模型（首次运行会自动下载权重）...')
        self.extractor = DinoV2Extractor(model_name)
        self.get_logger().info('DINOv2 就绪')

        self.latest_img = None
        self.create_subscription(Image, image_topic, self.on_image, 1)
        self.pub = self.create_publisher(Float32MultiArray, pose_topic, 10)
        self.create_timer(1.0 / rate, self.infer_and_publish)
        self.get_logger().info('订阅 %s -> 发布 %s @ %.1fHz' % (image_topic, pose_topic, rate))

    def on_image(self, msg):
        self.latest_img = imgmsg_to_rgb(msg)   # 只保留最新一帧，丢帧由定时器自然降频

    def infer_and_publish(self):
        if self.latest_img is None:
            return
        feat = self.extractor.extract_global(self.latest_img)
        out = Float32MultiArray()
        out.data = feat.tolist()
        self.pub.publish(out)


def imgmsg_to_rgb(msg):
    """sensor_msgs/Image -> HxWx3 uint8 RGB numpy。"""
    encoding = msg.encoding.lower()
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    if arr.shape[2] == 4:
        arr = arr[:, :, :3]
    elif arr.shape[2] == 1:
        arr = arr.repeat(3, axis=2)
    if 'bgr' in encoding:
        arr = arr[:, :, ::-1].copy()
    return np.ascontiguousarray(arr[:, :, :3])


def main(args=None):
    rclpy.init(args=args)
    node = DinoV2Localizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
