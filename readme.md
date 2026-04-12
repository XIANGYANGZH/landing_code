#### 编译说明

进入机载电脑~/bitcq_demo/det_maker_ws/目录，打开终端

编译命令：

```
catkin_make
```

#### 功能包说明

##### 所需功能包

det_maker、fast_lio、livox_ros_driver2、vision_to_mavros

##### 功能包

det_maker：二维码视觉识别降落

mavros：机载计算机与飞控通信中间件

livox_ros_driver2：雷达驱动功能包，连接雷达并输出点云和imu数据

fast_lio：定位功能包，通过雷达和imu数据，实现建图及定位

vision_to_mavros：将激光里程计定位信息通过mavros发布给飞控，实现位置定点模式飞行，使得飞控能够回传给机载计算机高频融合位姿（已修改mid360_tf_to_mavros.launch文件参数如下：`<param name="gamma_world"       value="0" />`）

#### 脚本说明

sh/目录下脚本：

start_localization.sh：启动mavros和雷达定位

det_maker.sh：启动二维码识别降落

#### 操作说明

确保usb相机正确连接被识别

在当前目录下分别启动脚本start_localization.sh和det_maker.sh

将无人机置于二维码上方位置悬停

遥控器切offboard即进入降落模式
