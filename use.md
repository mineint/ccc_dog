# 常用命令

## 杂项

```bash
git commit -m ""
ls /dev/tty*
```

## 编译

```bash
./build.sh
./build.sh -mj
```

## MuJoCo 仿真

### mdog 平地

```bash
./cmake_build/bin/rl_sim_mujoco mdog scene
```

### mdog 地形

```bash
./cmake_build/bin/rl_sim_mujoco mdog scene_terrain
```

mdog 仿真默认开启姿态保护：机身倾斜角超过 `75` 度会切到被动状态。

```bash
# 修改保护阈值
RL_SAR_MDOG_ATTITUDE_LIMIT_DEG=30 ./cmake_build/bin/rl_sim_mujoco mdog scene_terrain

# 关闭保护
RL_SAR_MDOG_ATTITUDE_PROTECT=false ./cmake_build/bin/rl_sim_mujoco mdog scene_terrain
```

## 全自动仿真

### 启动 Autoer 跑点

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rl_sar autoer_waypoint_sim.launch.py
```

说明：
- 这是仿真/老流程模式
- `autoer_cmd_vel_node` 继续订阅 `/autoer/current_pose` 和 `/autoer/target_pose`
- 适合在 MuJoCo 或你原来的仿真链路里跑点

### 启动 Autoer 接 task_ros

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rl_sar autoer_task_ros.launch.py
```

说明：
- 这是雷达/实机接入模式
- `autoer_cmd_vel_node` 订阅 `/r1/odometry_pose` 作为自身位姿
- `autoer_cmd_vel_node` 订阅 `/task_command` 作为目标位姿输入
- `/task_command` 里的 `current_x/current_y/target_x/target_y` 统一使用 `m`
- `/task_command` 里的 `current_yaw/target_yaw` 统一使用 `rad`
- 抓取或放置时，如果 `grab != 0`，节点默认输出零速度，避免和上位动作冲突

### 启动 mdog 全自动一键链路

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rl_sar mdog_auto_task.launch.py
```

说明：
- 这一条会一起拉起雷达、FAST-LIO、SC-PGO、task_ros 的定位/任务/视觉/雷达节点
- 也会拉起 `autoer_task_ros` 和 `mdog_real`
- `mdog_real` 默认使用 `use_rc_input:=false auto_navigation_mode:=true`
- 当前 task 视觉输入默认接 `/yolo_detections_basic`

### 查看全自动相关话题

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /autoer/current_pose
ros2 topic echo /autoer/target_pose
ros2 topic echo /cmd_vel
```

task_ros 模式下常看这些：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /r1/odometry_pose
ros2 topic echo /task_command
ros2 topic echo /cmd_vel
```

## 模型转换

```bash
./compile /home/mine/rl_sar/src/rl_sar_zoo/mdog_description/mdog.urdf /home/mine/rl_sar/src/rl_sar_zoo/mdog_description/mjcf/mdog.xml

python3 -c "import mujoco; mujoco.mj_saveLastXML('mdog.xml', mujoco.MjModel.from_xml_path('/home/mine/rl_sar/src/rl_sar_zoo/mdog_description/mdog.urdf'))"

```

## STM32 遥控与动作指令

先加载环境：

```bash
source /opt/ros/humble/setup.bash
source /home/mine/rl_sar/install/setup.bash
```

### 遥控模式

说明：
- `stm32_rc_node` 正常接收遥控器数据
- `rl_real_hdog` / `rl_real_mdog` 允许使用 `/rc/raw`
- 适合手动操控、调试遥控映射

启动 STM32 遥控节点：

```bash
ros2 launch stm32_rc_ros stm32_rc.launch.py
```

查看 STM32 上传的原始遥控数据：

```bash
ros2 topic echo /rc/raw
ros2 interface show stm32_rc_ros/msg/RcState
```

启动实机：

```bash
ros2 launch rl_sar hdog_real.launch.py
ros2 launch rl_sar mdog_real.launch.py
```

### 全自动模式

说明：
- `stm32_rc_node` 不再接收遥控器数据
- 但仍然保留 `/stm32_rc/command`，下位机动作指令还能发
- `rl_real_hdog` / `rl_real_mdog` 不再使用遥控输入
- 启动后直接进入 `navigation_mode`，主要吃 `/cmd_vel`

启动 STM32 节点，但关闭遥控接收：

```bash
ros2 launch stm32_rc_ros stm32_rc.launch.py enable_rc_receive:=false
```

启动 hdog 全自动：

```bash
ros2 launch rl_sar hdog_real.launch.py use_rc_input:=false auto_navigation_mode:=true
```

启动 mdog 全自动：

```bash
ros2 launch rl_sar mdog_real.launch.py use_rc_input:=false auto_navigation_mode:=true
```
启动 mdog 电机测试：
ros2 launch rl_sar mdog_real.launch.py print_motor_positions:=true

电机标0
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /zero_motors std_srvs/srv/Trigger "{}"


检查 mdog IMU 方向：
ros2 launch rl_sar mdog_real.launch.py print_corrected_imu:=true print_gravity_observation:=true

mdog 实机默认开启姿态保护：机身倾斜角超过 `75` 度会切到被动状态。

```bash
# 修改保护阈值
ros2 launch rl_sar mdog_real.launch.py attitude_protect_limit_deg:=50.0

# 关闭保护
ros2 launch rl_sar mdog_real.launch.py attitude_protect_enabled:=false
```

### 单独调试 stm32_rc_node

```bash
ros2 run stm32_rc_ros stm32_rc_node --ros-args
```

### 查看发给 STM32 的命令消息格式

```bash
ros2 interface show stm32_rc_ros/msg/Stm32Command
```

### STM32 动作指令协议

串口协议：

```text
[0xBC][command_id][0xAD]
```

当前约定的 `command_id`：
- `1`：打开夹取装置
- `2`：收起夹取装置
- `3`：抓取箱子
- `4`：放下箱子

只有在需要 STM32 执行动作时，才发布一次对应命令：

```bash
ros2 topic pub --once /stm32_rc/command stm32_rc_ros/msg/Stm32Command "{command_id: 1}"
ros2 topic pub --once /stm32_rc/command stm32_rc_ros/msg/Stm32Command "{command_id: 2}"
ros2 topic pub --once /stm32_rc/command stm32_rc_ros/msg/Stm32Command "{command_id: 3}"
ros2 topic pub --once /stm32_rc/command stm32_rc_ros/msg/Stm32Command "{command_id: 4}"
```

scp root@183.147.142.40:/root/gpufree-data/HIMLoco/legged_gym/logs/rough_go1/exported/policies/policy.pt /home/mine/
