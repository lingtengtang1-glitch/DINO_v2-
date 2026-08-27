# zs_virtual_localizer —— DINOv2 视觉定位功能包

在 Isaac Sim 的 warehouse 场景里，用自研小车上的单目相机，通过 DINOv2 实现视觉定位：
输入相机 RGB 图像，输出小车在 `world` 坐标系下的位姿信息，即 `virtual_localizer`。

## 1. 功能概述

| 项 | 说明 |
|----|------|
| 输入话题 | 可配置（参数 `image_topic`，默认 `/image_raw`）；真实 M3Pro 用 `/M3Pro_1/rgb`（sensor_msgs/Image，30Hz） |
| 输出话题 | `/virtual_pose`（5~10Hz） |
| 定位坐标系 | Isaac Sim `world` 系 |
| 特征提取 | DINOv2（ViT-B/14，768 维全局特征） |

> 当前阶段：节点发布 768 维特征（`std_msgs/Float32MultiArray`）。
> 目标阶段：接入位姿回归头，发布 6-DoF 位姿（`geometry_msgs/PoseStamped`）。

## 2. 系统架构

```
Isaac Sim 相机 (/image_raw, 30Hz)
        │  订阅（只保留最新一帧）
        ▼
dinov2_localizer 节点
  1. Image -> numpy RGB
  2. 预处理（Resize 224 + CenterCrop 224 + 归一化）
  3. DINOv2 全局特征（768 维，L2 归一化）
        │  按 5~10Hz 定时器发布
        ▼
/virtual_pose  ->  下游（位姿回归 / 可视化）
```

## 3. 话题接口

| 话题 | 消息类型 | 方向 | 频率 | 说明 |
|------|---------|------|------|------|
| `image_topic`（默认 `/image_raw`，M3Pro 用 `/M3Pro_1/rgb`） | `sensor_msgs/Image` | 订阅 | 30 Hz | 相机 RGB 图 |
| `/virtual_pose` | `std_msgs/Float32MultiArray`（当前）/ `geometry_msgs/PoseStamped`（目标） | 发布 | 5~10 Hz | 特征 / 位姿 |

## 4. 环境依赖

- Ubuntu 22.04 LTS
- ROS2 Humble
- NVIDIA GPU + CUDA 11.8（驱动 580，TITAN RTX 24G）
- PyTorch 2.7.1+cu118（虚拟环境 `~/pytorch_venv`）
- DINOv2（torch.hub 缓存于 `~/.cache/torch/hub`）

## 5. 目录结构

```
zs_virtual_localizer/
├── package.xml                    # ROS2 包描述
├── setup.py                       # 构建 / 安装配置
├── setup.cfg
├── resource/zs_virtual_localizer  # ament 包标记（空文件）
├── zs_virtual_localizer/
│   ├── __init__.py
│   ├── model.py                   # DINOv2 模型封装 + 预处理
│   └── dinov2_localizer.py        # ROS2 定位节点
├── requirements.txt
└── README.md
```

## 6. 安装与构建

```bash
# 依赖 colcon（未安装时）
sudo apt install -y python3-colcon-common-extensions

cd ~/my_ws/m3zs_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select zs_virtual_localizer
source install/setup.bash
```

## 7. 运行

```bash
# 终端1：启动 Isaac Sim，让相机发布 /image_raw

# 终端2：
source /opt/ros/humble/setup.bash
source ~/my_ws/m3zs_ws/install/setup.bash
# 把 torch 虚拟环境的包暴露给 ROS 的 python
export PYTHONPATH=$HOME/pytorch_venv/lib/python3.10/site-packages:$PYTHONPATH
ros2 run zs_virtual_localizer dinov2_localizer

# 真实 M3Pro 机器人：指定 RGB 输入话题
ros2 run zs_virtual_localizer dinov2_localizer --ros-args -p image_topic:=/M3Pro_1/rgb

# 可选：指定输出频率（5~10Hz）
ros2 run zs_virtual_localizer dinov2_localizer --ros-args -p rate:=10.0
```

## 8. 验证

```bash
ros2 topic list                     # 应看到 /image_raw 与 /virtual_pose
ros2 topic hz /virtual_pose         # 看输出频率
ros2 topic echo /virtual_pose       # 看 768 维特征
```

## 9. 算法说明

- **DINOv2 特征提取（当前）**：模型 `dinov2_vitb14`；预处理 Resize(224) + CenterCrop(224)
  + Normalize（ImageNet 标准 mean/std）；输出 class token 全局特征并 L2 归一化。
- **位姿回归（规划中）**：DINOv2 backbone 后接回归头，输出 `[x, y, z, qx, qy, qz, qw]`
  （world 系）。训练数据为 Isaac Sim 采集的 (图像, 位姿) 对。

## 10. 开发路线图

- [x] DINOv2 特征提取节点
- [ ] Isaac Sim 采图脚本（scripts/collect_data.py）
- [ ] 位姿回归训练（scripts/train.py）
- [ ] 切换到发布 PoseStamped 6-DoF 位姿

## 11. 常见问题

- **nvcc 找不到**：`export PATH=/usr/local/cuda/bin:$PATH`。
- **xFormers not available**：无害警告，用回退注意力实现，不影响结果。
- **DINOv2 权重在哪**：`~/.cache/torch/hub/`，首次运行自动下载，勿移动。
- **rclpy 找不到 torch**：确认已 `export PYTHONPATH=$HOME/pytorch_venv/lib/python3.10/site-packages:$PYTHONPATH`。
- **numpy 版本冲突**：`~/pytorch_venv/bin/pip install "numpy<2"`。

## 12. 维护者

- lz
