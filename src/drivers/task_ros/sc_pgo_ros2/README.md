# SC-PGO ROS2

ScanContext-based Loop Detection and Pose-Graph Optimization for ROS2.

**移植自 FAST_LIO_SLAM/SC-PGO**

## 功能

- **ScanContext描述子**：将3D点云转换为2D描述矩阵
- **回环检测**：识别机器人曾经去过的地方
- **ICP验证**：使用ICP验证回环的正确性
- **GTSAM位姿图优化**：修正累积的漂移误差

## 编译

```bash
cd /home/zhang/ws_livox
source /opt/ros/humble/setup.bash
colcon build --packages-select sc_pgo_ros2
source install/setup.bash
```

## 使用

### 单独启动SC-PGO

```bash
ros2 launch sc_pgo_ros2 sc_pgo_launch.py
```

### 与FAST-LIO一起启动

```bash
# 终端1：启动FAST-LIO
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml

# 终端2：启动SC-PGO
ros2 launch sc_pgo_ros2 sc_pgo_launch.py
```

## 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `keyframe_meter_gap` | 1.0 | 关键帧距离阈值（米） |
| `keyframe_deg_gap` | 10.0 | 关键帧角度阈值（度） |
| `sc_dist_thres` | 0.2 | ScanContext距离阈值 |
| `sc_maximum_radius` | 80.0 | ScanContext最大半径（米） |
| `icp_threshold` | 0.3 | ICP验证阈值（米） |
| `loop_noise` | 0.01 | 回环约束噪声 |
| `odom_noise` | 0.01 | 里程计约束噪声 |

## 话题

### 订阅

- `/Odometry` - FAST-LIO的里程计
- `/cloud_registered` - FAST-LIO的注册点云

### 发布

- `/sc_pgo/path` - 原始轨迹
- `/sc_pgo/optimized_path` - 优化后的轨迹
- `/sc_pgo/loop_marker` - 回环标记（可视化）

## 工作原理

1. **关键帧提取**：根据距离和角度变化选择关键帧
2. **ScanContext计算**：将点云转换为描述向量
3. **回环检测**：比较当前帧与历史关键帧的相似度
4. **ICP验证**：使用ICP验证回环的正确性
5. **GTSAM优化**：添加回环约束，优化位姿图
6. **发布优化路径**：发布优化后的轨迹

## 与方案1的区别

| 特性 | 方案1 (loop_closure_node) | 方案2 (sc_pgo_ros2) |
|------|---------------------------|---------------------|
| 回环检测 | ScanContext | ScanContext |
| ICP验证 | 无 | 有 |
| 位姿图优化 | 无（占位符） | GTSAM |
| 复杂度 | 简单 | 完整 |
| 依赖 | 无额外依赖 | GTSAM |

## 参考

- [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM)
- [ScanContext](https://github.com/irapkaist/scancontext)
- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)
- [GTSAM](https://gtsam.org/)
