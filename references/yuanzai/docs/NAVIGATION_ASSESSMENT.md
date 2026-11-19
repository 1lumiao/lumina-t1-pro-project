# 取件任务现场核查

2026-10-27，通过已知机器人地址进行有界在线检测、SSH登录及ROS2只读发现。
未发布速度、未发送导航目标、未切换模式、未修改原厂程序。

现场ROS图列出了：

- `/navigate_to_pose`，类型`nav2_msgs/action/NavigateToPose`。
- `/compute_path_to_pose`、`/follow_path`等规划执行Action。
- `/navi/command`，类型`aimdk_msgs/srv/SetNaviTask`。
- `/aima/algo/navi/state`，类型`aimdk_msgs/msg/NaviState`。
- `/aima/map/localization/state`，类型`aimdk_msgs/msg/MapLocalizationTaskState`。
- `/aima/agent/face_info`，类型`aimdk_msgs/msg/FaceInfoArray`。

这些接口超出当前本地官方SDK公开说明；仅发现名称不代表服务可用、定位有效或可授权直接调用。
`ros2 node list`同时出现`sequence size exceeds remaining buffer`警告。
部分`ros2 interface show`因嵌套消息解析到IDL注释`//`失败。
导航与定位状态的各5秒单帧订阅均未收到消息；不能据此认定模块不存在或机器人没有地图。

需要进一步解决的项目：

- 查明导航接口的官方调用语义、模块状态和DDS发现／消息兼容问题。
- 获取当前地图、有效定位、目标交接点和返回点；不能让模型猜坐标。
- 确定人物确认方式，不能将人脸信息Topic存在当作已具备指定人物识别。
- 核实双足／四足切换与导航控制的组合约束。
- 核实厂家允许的负载、安装位置与固定方式。

现有`deepseek_motion.py`仍是有限速度工具，不是自主取件实现。
不能通过移除时长限制或拼接前进指令来替代导航。
