# DINOv2 在机器人导航中的应用案例整理

> 整理日期：2026-08-25  
> 主题：DINOv2 / Foundation Vision 在移动机器人导航、视觉地点识别、回环检测、重定位与 Image-Goal Navigation 中的应用

---

## 1. 总体结论

DINOv2 在机器人导航里的价值，主要不是直接输出“向左转 / 向前走”，而是作为**视觉感知与定位层**，回答以下问题：

- 我现在在哪里？
- 这个地方以前来过吗？
- 当前画面最像地图中的哪个位置？
- 给我一张目标地点照片，我应该导航到地图中的哪里？
- 当前视觉是否可以作为 SLAM 的回环候选？

典型架构为：

```text
RGB Camera
    ↓
DINOv2 / DINOv2-based VPR
    ↓
视觉特征 Descriptor
    ↓
地点检索 / 候选匹配
    ↓
几何验证 / 位姿估计
    ↓
SLAM / Localization / Nav2
    ↓
移动机器人执行导航
```

因此，DINOv2 更适合承担：

- Visual Place Recognition（视觉地点识别）
- Global Relocalization（全局重定位）
- Loop Closure（回环检测）
- Image-Goal Navigation（以图片作为导航目标）
- 跨视角、跨时间、光照变化下的场景匹配

---

# 2. 重点开源案例

## 2.1 AnyLoc

### 项目定位

**AnyLoc** 是目前非常典型的 DINOv2 视觉地点识别方案之一。

GitHub：

https://github.com/AnyLoc/AnyLoc

### 核心思路

```text
建图阶段

位置 A → RGB → DINOv2 特征
位置 B → RGB → DINOv2 特征
位置 C → RGB → DINOv2 特征
...

运行阶段

当前 RGB
    ↓
DINOv2
    ↓
当前场景 Descriptor
    ↓
和历史地图图像数据库比较
    ↓
找到最相似位置
```

AnyLoc 的重点是利用预训练视觉基础模型的局部特征，并结合 VLAD 等聚合方法，得到适合地点检索的视觉描述子。

### 适合的机器人场景

- 工厂
- 仓库
- 办公区
- 地下停车场
- 室内服务机器人
- 室外巡检机器人
- 无 GPS / GPS 不稳定区域

### 主要价值

它不要求人为给每个地点标注“这里是什么”，可以直接利用视觉外观建立地点数据库。

例如：

```text
第一次机器人沿仓库跑一圈
        ↓
保存关键帧 + 位置
        ↓
建立视觉地点数据库

第二次启动
        ↓
机器人不知道自己在哪里
        ↓
拍摄当前图像
        ↓
AnyLoc 检索历史关键帧
        ↓
得到最可能的地图区域
```

### 推荐程度

**★★★★★**

非常适合作为 DINOv2 导航方向的第一批实验项目。

---

## 2.2 SALAD

### 项目定位

**SALAD** 是基于 DINOv2 特征的 Visual Place Recognition（VPR）方案。

GitHub：

https://github.com/serizba/salad

### 核心结构

```text
RGB
 ↓
DINOv2
 ↓
局部视觉特征
 ↓
SALAD 聚合
 ↓
Global Descriptor
 ↓
FAISS / Similarity Search
 ↓
最相似地点
```

它的意义在于：

DINOv2 原始特征很好，但如果直接拿来做地点检索，还需要一个合理的特征聚合方式。

SALAD 就是在解决这个问题。

### 和“裸 DINOv2”的区别

裸 DINOv2：

```text
图像
 ↓
很多 Patch Feature
```

SALAD：

```text
很多 Patch Feature
 ↓
聚合
 ↓
一个更适合检索的场景向量
```

因此在真实导航中，更建议比较：

```text
AnyLoc
VS
SALAD
VS
NetVLAD
VS
传统 ORB / Bag-of-Words
```

而不是只测试裸 DINOv2。

### 推荐程度

**★★★★★**

如果目标是做“机器人视觉重定位”，SALAD 非常值得直接实验。

---

## 2.3 Revisit Anything

### 项目定位

**Revisit Anything** 更关注复杂环境变化下的视觉地点识别。

GitHub：

https://github.com/AnyLoc/Revisit-Anything

### 核心思路

普通 VPR 往往直接比较整张图。

Revisit Anything 更强调：

```text
当前场景
 ↓
区域 / 对象级分解
 ↓
对稳定视觉区域提取特征
 ↓
比较场景中真正具有地点辨识度的内容
```

例如一个仓库位置第一次看到：

```text
白墙
消防柜
蓝色工作台
货架
```

第二次机器人经过：

```text
多了两个人
地上多了箱子
货架里东西变化
光照变化
```

如果单纯比较整张图，差异可能很大。

但是对象级 / 区域级视觉特征仍有机会判断：

> 这里还是原来的地点。

### 特别适合

- 仓库
- 工厂
- 人员频繁活动区域
- 货物经常变化的场景
- 室内长期运行机器人

### 推荐程度

**★★★★☆**

比较适合在 AnyLoc / SALAD 跑通以后继续测试。

---

## 2.4 DINOv2 用于 SLAM 回环检测

DINOv2 还有一个非常直接的导航用途：

**Loop Closure Detection（回环检测）**。

基本流程：

```text
视觉里程计 / SLAM
      ↓
机器人不断运动
      ↓
产生历史关键帧
      ↓
当前关键帧 → DINOv2
      ↓
与历史关键帧数据库比较
      ↓
发现：这个地方以前来过
      ↓
Loop Closure Candidate
      ↓
几何验证
      ↓
Pose Graph Optimization
      ↓
修正累计漂移
```

### 一个参考项目：LoGeR-Loop

GitHub：

https://github.com/HJoonKwon/LoGeR-Loop

该类项目通常会组合：

```text
DINOv2 Descriptor
+
FAISS
+
GTSAM / Pose Graph
```

DINOv2 的作用主要是：

> 快速从大量历史关键帧中找出“可能是同一地点”的候选帧。

注意：

DINOv2 最好不要单独作为最终回环判断。

更推荐：

```text
DINOv2
 ↓
Top-K 回环候选
 ↓
Feature Matching / Geometric Verification
 ↓
确认是真回环
```

这样可以降低视觉相似但实际不是同一地点造成的误回环。

---

# 3. DINOv2 在导航中的几种典型用法

## 3.1 全局重定位

场景：

机器人启动以后不知道自己在地图哪里。

方案：

```text
当前 RGB
 ↓
DINOv2 / SALAD
 ↓
检索视觉地图
 ↓
得到 Top-K 候选关键帧
 ↓
几何匹配
 ↓
恢复机器人地图位置
```

应用价值非常高。

尤其适合：

- AMCL 初始位置未知
- 机器人被人工搬动
- SLAM 跟丢
- 长时间断电重启
- 多楼层 / 大仓库环境

---

## 3.2 SLAM 回环检测

DINOv2 负责判断：

> “这个地方以前是不是来过？”

然后 SLAM 再通过几何方法验证并修正地图漂移。

推荐结构：

```text
SLAM Keyframe
 ↓
DINOv2 Descriptor
 ↓
FAISS
 ↓
Top-K Historical Frames
 ↓
LightGlue / LoFTR / SuperPoint
 ↓
PnP / Essential Matrix / Relative Pose
 ↓
Pose Graph Constraint
```

---

## 3.3 Image-Goal Navigation

这是非常值得关注的一类应用。

用户不给机器人具体地图坐标，只给它：

> 一张目标地点的照片。

例如：

- 一张充电桩照片
- 一张工作台照片
- 一张某个货架区域照片
- 一张设备入口照片

系统：

```text
目标图片
 ↓
DINOv2
 ↓
目标 Descriptor
 ↓
地图视觉数据库检索
 ↓
找到最相似地图节点
 ↓
读取对应地图坐标
 ↓
Nav2 Goal Pose
 ↓
自动导航过去
```

这种方式比让普通用户输入：

```text
x = 12.3
y = 7.6
yaw = 1.57
```

自然得多。

---

## 3.4 语义地点导航

可以进一步给视觉地图节点增加语义信息。

例如：

```text
Map Node 087

位置：
(x, y, yaw)

视觉：
RGB Keyframe
DINOv2 Descriptor

标签：
3号工作台
蓝色工具柜
机械臂作业区
```

未来导航指令就可以是：

```text
去 3 号工作台
```

系统先根据语义找到候选地图节点，再使用视觉特征确认。

---

# 4. 推荐的完整机器人导航架构

如果要真正接入 ROS2 / Nav2，推荐如下结构：

```text
                 RGB Camera
                      │
                      ▼
              DINOv2 / SALAD
                      │
               Scene Descriptor
                      │
                      ▼
                    FAISS
             ┌────────┴────────┐
             │                 │
        历史关键帧数据库       当前帧
             │                 │
             └────────┬────────┘
                      │
                 Top-K 候选
                      │
                      ▼
                几何二次验证
                      │
       SuperPoint / LightGlue / LoFTR
                      │
                      ▼
               Relative Pose / PnP
                      │
          ┌───────────┴───────────┐
          ▼                       ▼
      SLAM 回环                Global Relocalization
          │                       │
          └───────────┬───────────┘
                      ▼
              Robot Map Pose
                      │
                      ▼
                    Nav2
                      │
                      ▼
                  底盘运动
```

---

# 5. 为什么不建议让 DINOv2 单独输出精确位置

DINOv2 擅长回答：

```text
“当前画面非常像地图第 328 帧。”
```

但是不应该直接理解成：

```text
x = 3.824 m
y = 1.291 m
yaw = 17.3°
```

原因是视觉相似度本质上不是几何位姿。

所以更推荐两级定位：

```text
第一级：视觉粗定位
DINOv2 / SALAD / AnyLoc

       ↓

第二级：几何精定位
Feature Matching
PnP
Essential Matrix
Depth / Point Cloud
ICP
```

DINOv2 负责缩小搜索范围，几何算法负责最终确认。

---

# 6. DINOv2 与 FoundationPose 在导航中的关系

两者并不是主要竞争关系。

## DINOv2 更适合

```text
这是哪里？
以前来过吗？
和地图哪个位置最像？
我要去的照片对应地图哪里？
```

对应：

- Visual Place Recognition
- Localization
- Loop Closure
- Image-Goal Navigation

## FoundationPose 更适合

```text
这个具体物体在相机前如何摆放？
它的 XYZ + Rotation 是多少？
```

对应：

- Object Pose Estimation
- 6DoF Object Tracking
- Manipulation / Grasping

可以理解为：

```text
DINOv2
  ↓
“机器人在哪里？”
  ↓
导航

FoundationPose
  ↓
“物体在哪里、怎么摆？”
  ↓
抓取 / 操作
```

---

# 7. 最值得先做的实验

如果要快速验证 DINOv2 在移动机器人上的实际价值，建议第一个实验不要直接做完整语义导航，而是做：

## 实验：视觉自主重定位

### 第一次运行：建立视觉地点数据库

机器人沿已有地图运行一圈。

每隔约：

```text
0.5 ～ 1.0 m
```

或者按照 SLAM Keyframe 保存：

```text
timestamp
RGB image
map x
map y
yaw
DINOv2 / SALAD descriptor
```

形成：

```text
Visual Place Database
```

---

### 第二次运行：未知初始位置

机器人重新启动以后：

```text
当前 RGB
 ↓
DINOv2 / SALAD
 ↓
FAISS 检索
 ↓
Top-5 地点候选
 ↓
LightGlue / LoFTR 几何验证
 ↓
确定最终地图位置
 ↓
Nav2 恢复导航
```

---

# 8. 建议对比实验

为了真正判断 DINOv2 是否值得用于现有机器人，可以同时测试：

```text
方案 A：ORB / BoW
方案 B：NetVLAD
方案 C：裸 DINOv2
方案 D：AnyLoc
方案 E：SALAD
```

建议评价：

| 指标 | 说明 |
|---|---|
| Top-1 Recall | 第一候选是否正确 |
| Top-5 Recall | 前五候选是否包含正确地点 |
| 定位距离误差 | 检索地点与实际位置距离 |
| 重定位成功率 | 最终几何验证后的成功率 |
| 误匹配率 | 把相似但不同地点识别成同一地点 |
| 光照变化鲁棒性 | 白天 / 夜间 / 灯光变化 |
| 视角变化鲁棒性 | 正向、侧向、反向观察 |
| 动态环境鲁棒性 | 人、箱子、车辆变化 |
| 推理时间 | 单帧处理时延 |
| GPU 占用 | 实际部署资源需求 |

---

# 9. 推荐实施顺序

## 第一阶段

```text
DINOv2 / SALAD
+
FAISS
```

先实现：

> 当前照片 → 找到最相似历史地点。

---

## 第二阶段

增加：

```text
LightGlue / LoFTR
+
PnP / Relative Pose
```

实现：

> 视觉候选 → 几何验证 → 精确重定位。

---

## 第三阶段

接入：

```text
ROS2
+
SLAM
+
Nav2
```

实现：

> 重定位结果自动恢复到导航系统。

---

## 第四阶段

扩展：

```text
Image-Goal Navigation
+
语义地点数据库
```

最终可以实现：

> 给机器人一张目标地点照片，机器人自动找到地图中的对应位置并导航过去。

---

# 10. 推荐优先研究的项目

建议优先级：

### 第一优先级

**AnyLoc**  
https://github.com/AnyLoc/AnyLoc

用途：

- DINOv2 Visual Place Recognition
- 视觉重定位
- 地点检索

---

### 第二优先级

**SALAD**  
https://github.com/serizba/salad

用途：

- DINOv2 地点描述子
- 大规模 Visual Place Recognition
- FAISS 检索

---

### 第三优先级

**Revisit Anything**  
https://github.com/AnyLoc/Revisit-Anything

用途：

- 长期地点识别
- 动态环境
- 区域 / 对象级视觉匹配

---

### 辅助参考

**LoGeR-Loop**  
https://github.com/HJoonKwon/LoGeR-Loop

用途：

- DINOv2 Loop Closure
- FAISS
- Pose Graph / GTSAM

更适合作为“DINOv2 如何接进 SLAM”的工程参考案例。

---

# 11. 当前推荐结论

如果目标是移动机器人导航，不建议直接把 DINOv2 当成一个“端到端导航模型”。

更合理的定位是：

```text
DINOv2 = 视觉地点感知与粗定位模块
```

推荐组合：

```text
DINOv2 / SALAD
      ↓
FAISS Visual Retrieval
      ↓
LightGlue / LoFTR
      ↓
Geometric Verification
      ↓
SLAM / Global Localization
      ↓
Nav2
```

最值得优先验证的功能是：

> **机器人视觉自主重定位：机器人重新启动或者定位丢失以后，仅依靠当前摄像头画面，从历史视觉地图中恢复自己所处的地图位置。**

这个实验工程复杂度相对可控，同时能够非常直接地验证 DINOv2 类视觉基础模型对导航系统到底有没有实际价值。

