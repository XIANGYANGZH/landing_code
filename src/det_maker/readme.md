# det_maker 仿真说明

## 1. 项目用途

当前 `simulation` 分支固化的是一套基于 ROS + PX4 SITL + Gazebo Classic 的视觉自主降落仿真代码。

当前版本的目标是：
- 在 Gazebo 中启动 `landing_zxy` 四旋翼模型
- 使用下视相机识别中心 AprilTag
- 进入搜索、对准、下降和最终切入 `AUTO.LAND`
- 在当前工程目录内尽量本地化保存仿真所需的关键模型和 PX4 SITL 产物

## 2. 当前方案概述

当前版本采用：
- 单个中心 AprilTag
- 标记尺寸 `0.09 m`
- 板子外框尺寸 `0.10 m`
- 下视相机分辨率 `1280 x 720`
- 控制方式 `velocity`
- 搜索轨迹为 `8` 字搜索

主要配置文件：
- [config/config.yaml](/home/zxy/my_project/landing_code/src/det_maker/config/config.yaml)

## 3. 目录说明

### 核心代码

- [src/main.cpp](/home/zxy/my_project/landing_code/src/det_maker/src/main.cpp)
  主节点入口，负责读图、检测、状态机驱动和窗口显示。
- [src/autonomy_state_machine.cpp](/home/zxy/my_project/landing_code/src/det_maker/src/autonomy_state_machine.cpp)
  自主降落状态机，包括搜索、视觉下降、丢失恢复和切入降落模式。
- [src/landing_vision_pipeline.cpp](/home/zxy/my_project/landing_code/src/det_maker/src/landing_vision_pipeline.cpp)
  视觉目标处理、PnP 解算和调试显示。
- [aruco/src/aruco.cpp](/home/zxy/my_project/landing_code/src/det_maker/aruco/src/aruco.cpp)
  当前使用 OpenCV ArUco 接口加载 AprilTag 字典进行检测。

### Gazebo 相关

- [gazebo/worlds/landing_zxy_board.world](/home/zxy/my_project/landing_code/src/det_maker/gazebo/worlds/landing_zxy_board.world)
  当前仿真世界，包含地面和二维码板。
- [gazebo/landing_board_zxy](/home/zxy/my_project/landing_code/src/det_maker/gazebo/landing_board_zxy)
  当前降落板模型。

### 本地化仿真资源

- [sim_bundle](/home/zxy/my_project/landing_code/src/det_maker/sim_bundle)
  当前分支下固化的最小仿真运行资源，包含：
- `models/`：`iris`、`landing_zxy`、`fpv_cam`、`sf10a`、`gps`
- `px4_sitl/bin/px4`：PX4 SITL 可执行文件
- `px4_sitl/etc/`：PX4 SITL 运行时脚本和 airframe
- `px4_sitl/build_gazebo-classic/`：当前模型需要的 Gazebo 插件和本地依赖库

### 启动脚本

- [sh/1.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/1.sh)
  启动 MAVROS。
- [sh/2.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/2.sh)
  启动 PX4 SITL + Gazebo。
- [sh/3.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/3.sh)
  启动自主降落节点。
- [sh/4.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/4.sh)
  启动外部键盘控制脚本。
- [sh/5.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/5.sh)
  通过 MAVROS 写入一组 PX4 仿真调参参数。
- [sh/6.sh](/home/zxy/my_project/landing_code/src/det_maker/sh/6.sh)
  启动 Gazebo 真值到 MAVROS vision pose 的桥接脚本。

## 4. 启动顺序

推荐启动顺序：

1. 启动 `roscore`
```bash
roscore
```

2. 启动 PX4 + Gazebo
```bash
cd ~/my_project/landing_code/src/det_maker/sh
./2.sh
```

3. 启动 MAVROS
```bash
cd ~/my_project/landing_code/src/det_maker/sh
./1.sh
```

4. 启动自主降落节点
```bash
cd ~/my_project/landing_code/src/det_maker/sh
./3.sh
```

可选：

- 启动 Gazebo 真值桥
```bash
cd ~/my_project/landing_code/src/det_maker/sh
./6.sh
```

- 启动键盘控制脚本
```bash
cd ~/my_project/landing_code/src/det_maker/sh
./4.sh
```

默认推荐只启动主链：
```bash
roscore
./2.sh
./1.sh
./3.sh
```

## 5. 使用方式

节点启动后会弹出检测窗口 `ArUco Track`。

常用按键：
- `L`：从当前位置直接进入视觉精确降落
- `R`：执行返航并切入视觉降落流程
- `P`：打开或关闭指令发布
- `M`：切换鼠标选目标模式
- `C`：清除当前选中目标
- `ESC`：退出

## 6. 关键配置项

当前主要参数位于 [config/config.yaml](/home/zxy/my_project/landing_code/src/det_maker/config/config.yaml)。

常用项如下：

- `camera_topic`
  当前仿真图像话题，默认是 `/landing_zxy/usb_cam/image_raw`
- `control_mode`
  控制模式，当前默认 `velocity`
- `marker_size_m`
  当前 AprilTag 实际尺寸，默认 `0.09`
- `search_height_m`
  搜索高度
- `land_commit_height_m`
  切入 `AUTO.LAND` 的高度阈值
- `camera_fx/fy/cx/cy`
  当前理想相机内参
- `camera_offset_x_m/y_m/z_m`
  相机在机体系下的外参
- `search_pattern_stage1_radius_m`
- `search_pattern_stage2_radius_m`
- `search_pattern_stage3_radius_m`
  三阶段 `8` 字搜索半径

## 7. 当前仿真资源的使用逻辑

当前脚本已经改成优先使用工程内的本地资源：

- 优先使用 [sim_bundle](/home/zxy/my_project/landing_code/src/det_maker/sim_bundle) 中的 PX4 SITL 和模型
- 如果本地 bundle 不存在，再退回外部 `PX4-Autopilot` 路径

也就是说，当前 `simulation` 分支下已经不是强依赖外部 PX4 目录的旧状态。

## 8. 注意事项

- 本工程当前固化的是 Gazebo Classic 流程，不是 Ignition Gazebo / gz-sim 流程
- `sh/4.sh` 会持续发送控制指令，联调自主降落时不要默认开启
- `sh/6.sh` 是可选项，只有在 PX4 本地位置估计不稳定时再启用
- 若修改了 Gazebo 模型、相机位置或世界文件，需要完整重启 `2.sh`
- 若只修改自主降落算法或参数，通常重启 `3.sh` 即可

## 9. 当前版本说明

当前版本已经做过以下固化：
- 中心单码 AprilTag 降落板
- 本地化 `sim_bundle`
- 下视相机位置下移，避免机体遮挡进入画面
- 视觉下降阶段 z 轴控制目标修正
- 检测窗口中央遮挡式恢复提示框改为非遮挡显示

如果后续继续改仿真模型、控制参数或检测逻辑，建议先在 `simulation` 分支上保存稳定快照，再继续实验。
