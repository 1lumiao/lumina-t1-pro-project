# 关节反馈诊断现场记录

本轮只读检查，未发送任何运动、模式切换或配置写入请求。

## 已确认

- 已通过主机指纹校验并登录机器人。
- `/robot/software/interface/setup.bash` 环境下，运行时 JointState 字段与本地 SDK 一致：
  name、position、velocity、effort、coil_temp、motor_temp、motor_vol。
- MessageHeader 运行时包含 stamp、frame_id、sequence、meas_stamp；JointStateArray 包含 header、joints。
- 5 秒官方关节订阅收到 0 样本，不能计算任何关节性能指标。
- `ros2 interface show` 解析 MessageHeader 时将 IDL 注释误当 MSG 内容，报 InvalidResourceName。
  这是接口文本查看工具的失败，不能直接证明 Python 消息类型支持库损坏。
- 直接创建 rclpy 节点、发现 6 秒后，`/aima/hal/joint/state` 的发现发布端列表为空。
  ROS 图能发现 mc_ros2_node、hal_sensor_soc0、aimrt_agent_node 等节点。
- 图中另外存在 `/upper_body_joint_states`，发现发布端为 legged_odom_node，类型 sensor_msgs/msg/JointState。
  对该已发现 Topic 做 5 秒只读订阅，也收到 0 样本；它不是 SDK 保证的完整电机反馈接口。
- 不创建 JointStateArray 订阅、仅检查图时仍出现 `sequence size exceeds remaining buffer`。
  因此不能认定该报错仅由 JointStateArray 解码引起；发现流量或其他 DDS 通信也需排查。

## 尚未确定

完整关节发布端是否因模式/固件条件未启用，或 DDS 发现失败；
上肢发布端是否正在发送；FastDDS 配置与现场固件的兼容性；
异常 DDS 流量的源端与数据类型。以上均不得据现有证据直接归因。

## 下一步

按官方《快速入门与集成指南》§6.7 核对进程实际 DDS 配置、接口绑定与参与者环境，
检查官方发布端启用条件和日志，再有界复采。未获得有效反馈及确认测试前置条件前不下发关节目标。
不为读取反馈而关闭原厂 MC、切换低层模式、修改系统消息库或关闭安全模块。

## 后续现场核实：反馈使用共享内存

后续检查发现，原厂进程显式加载
`/robot/software/entry/cfg/develop/ros_dds_configuration.xml`，采集 shell 原先没有加载。
仅为采集进程设置相同 FASTRTPS_DEFAULT_PROFILES_FILE 和 rmw_fastrtps_cpp 后，
本次五秒复采未再打印上述解析报错，但仍收到零条关节反馈。不能据此宣称所有 DDS 问题已解决。

现场进程环境与对应配置确认：

- MC 进程 mc_app_main 使用 mc_T1.yaml，TOPIC_ENABLE_BACKEND=iceoryx。
- device_manager 进程使用 t1_v2d0_config.yaml，TOPIC_ENABLE_BACKENDS=iceoryx。
- 两者的关节状态通道后端由上述变量选择；device_manager 的状态发布配置为 enable=true。
- device_manager/bin/em_run.sh 只有在 MC_LOW_LEVEL_DEV=true 时选择 ros2，否则选择 iceoryx。
- 该启动脚本还会重新配置 CAN 接口和中断绑定，不能为了试读数据而直接执行或重启。

因此当前普通 ROS2 订阅不能访问共享内存中的关节流，是零样本的主要现场解释。
这不同于“电机没有反馈”：原厂 MC 使用的是另一条已配置的数据通道，其电机反馈健康状况未由本次订阅确认。
该脚本是现场证据，不替代本地官方文档；不能自行启用低层配置并与运行中的高层 MC 混发命令。

下一阶段核实是否存在厂家支持的 Iceoryx 只读桥接/状态导出工具；
若只有低层开发配置可导出，需要按官方流程、受保护状态核实配置和高层 MC 互斥要求后再切换。

## 已验证离线旁路

现场已有 DRP 录包器记录共享内存关节消息。读取当前开机目录中已结束的
`aimrtbag_20261026_141356.mcap`，复制到电脑 `/tmp/t1-joint-recording.mcap`，
从内嵌 ros2msg schema 使用 rosbags 解码 CDR，成功取得14个正式关节的角度、
速度、力矩、温度和电压。消息字段与本地 SDK 一致。
只读取文件，没有回放 Topic，没有重启录包器或控制进程。
这可以做历史基线和已记录动作分析，不能代替当前关节位置或实时控制反馈。

电脑隔离环境增加 `mcap==1.6.0`、`rosbags==0.11.9` 后可复现：

```bash
/tmp/t1-sim-venv/bin/python robot_apps/analyze_joint_recording.py /tmp/t1-joint-recording.mcap --output artifacts/joints/recording-baseline.json
```

输出拒绝覆盖已有报告，统计记录频率和 MCAP 时间范围；原始文件及官方资料不改动。

## 实时只读反馈已验证

使用机器人现有 AimRT Echo/Iceoryx 插件，独立配置见 `joint_echo.yaml`。
初次使用 DRP 专用类型库未包含 JointStateArray，初始化失败；改用现场已安装的
`libaimrt-aimdk_protocol_ROS-type_support.so` 后成功回显。
该进程只有订阅，没有发布器；不启动 RouDi，不修改原厂模块配置。

限时运行请求3秒，退出清理未在期限内完成，timeout于后续2秒窗口强制终止该独立进程。
因此实际日志中的关节时间范围约4.64秒，不将其报告为严格3秒。
解析获得3123个JSON关节状态对象，首末header.stamp为
1792998739.483607404至1792998744.118954749。
日志位于机器人 `/tmp/t1-joint-echo.log`，约12.9MB；大日志不适合长期运行。

本次最新样本中部分motor_temp已达62℃，没有已核实的允许试动温度阈值；
左右RL/RR_FOOT的position显示-10.0，meas_stamp和sequence为0。
这些字段含义与饱和/标定情况仍须核实，不能把当前整帧直接作为真机目标。
后续应将只读回显改为有界采集和低频展示，核对全部关节和时间新鲜度，再讨论自定义试动。
本轮没有任何运动指令。

插件配置参考 AimRT 上游 echo_plugin 和 iceoryx_plugin 文档，现场插件加载和回显已经验证；
它不是本地PrimeBot SDK承诺的ROS2桥接接口。
