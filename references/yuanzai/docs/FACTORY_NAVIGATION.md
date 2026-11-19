# deeptouch 原厂导航链路

2026-11-02版本13：DS可用native_turn(angle_deg,reference)选择相对/地图角度，
也可向visual_navigate传arrival_heading_deg设定到点朝向。单位度，正角左转、负角右转；
内部转换为原厂yaw，不新增速度或步态控制。旧native_waypoint的yaw仍为地图绝对弧度。
扫描可使用scan_angle_deg，最终停靠点朝向可使用heading_deg；这些角度均由DS根据用户与观测选择。
当前位置和朝向均在原容差内不发新航点；具体修正、目标重锁与回执竞争见DEEPSEEK_DEPLOYMENT.md。

2026-11-02版本12：在位置0.2m和朝向0.25rad容差内结束，不继续追加移动；
原厂报到达而有效TF仍超差时，把剩余误差返回DS，重新观察后继续修正。
首次看到边缘目标时先根据RGB射线与采集时刻TF转向重拍，再读取目标距离，避免异常近点锁定。
本次修正经过离线回归，尚未进行新的实机导航验收。

2026-11-02版本11：普通静止目标的最终关系、地图停靠点和朝向在任务内锁定。
DS可先选择中间航点；最终航点到达后重新观察同一目标并复核TF，满足后结束，
避免打印机附近每轮重新选面造成持续微调。椅后仍使用出发侧另一侧的专用绕行链路。
目标框点集仍不等于完整实例分割；以上改进尚需新的真机任务验证。

2026-10-30：已部署并完成RGB-D、目标测量、厂家任务入口、短距离执行与终态反馈测试。
完整椅后任务仍未验收。最新实测详见`DEEPSEEK_DEPLOYMENT.md`顶部记录。
版本3为本地修改、待部署：椅后按出发侧的另一侧定义，不需要椅背识别；
补充同一目标的时序关联和转身后的原地重定位，修复第四轮把背景当椅子的实测失败。

## 启动

将交付包解压到机器人应用目录，进入该目录后运行：

环境沿用Ubuntu 22.04 / ROS2 Humble与厂家interface；Python依赖见`requirements-navigation.txt`。
还使用标准`nav2_msgs`、`tf2_ros`与`geometry_msgs`客户端包，不需要另起一套Nav2服务器。

```bash
bash start_deeptouch_navigation.sh
```

打开 `http://127.0.0.1:18766/` 配置DeepSeek Key，也可沿用原有私有密钥文件或
`DEEPSEEK_API_KEY`。说“deeptouch，走到黑色椅子后面”，或在页面输入任务并点击
“执行任务（原厂导航）”。导航入口没有现场确认复选框或额外硬件预检流程。

原厂Agent仍需提供`/aima/agent/asr_result`。应用保留deeptouch前缀过滤，
原厂模型是否同时回应取决于原厂配置，本版本没有修改原厂Agent。

导航命令会使机器人移动。真机初测按原厂声明准备防护及急停；应用不修改原厂运动、导航与安全模块。

## 链路

1. ASR → RobotAgent → DeepSeek选择`visual_navigate`。
2. 从`/percep/stereo/right`、`/percep/cloud`取得时间匹配的厂家校正RGB与点云。
3. 向模型同时发送RGB与深度叠加图。两图方向一致、尺寸一致，深度图带固定0–5米光轴深度色标。
4. 模型框选目标实心表面，并给出最终停靠关系；椅后演示使用出发位置到椅子的方向，
   每轮重新关联原目标，选择下一处侧方／远侧后角／远侧停靠点，不编造地图坐标。
5. 目标框内主要深度簇 → 相机XYZ → 采集时刻TF → 导航坐标系中的停靠位置。
6. 向厂家`/navi/command`发送ACTION_START，厂家管理Nav2生命周期并执行目标；
   订阅`/aima/algo/navi/state`读取终态，使用持续更新的真实TF计算直线剩余距离。
   仅当厂家明确报告Startup默认休眠时，先发送LOWPOWER_CANCEL恢复导航。
7. 到点后重新拍摄与测量，模型继续选择下一处目标或确认任务关系。
8. 导航结果回到任务模型，调用原厂TTS播报。

目标执行期间原厂Nav2持续规划、控制；DS在每个导航目标结束后重新观察。
原有半秒动作循环仍可通过`--navigation-backend visual`选择，默认使用厂家导航。

椅后演示的方向来自首次出发位置到椅子位置的水平向量，与椅背朝向无关。
目标位置来自点云测量；框内主要深度簇不等于实例分割。
偏移距离从选中的可见表面计算，默认0.65米，不宣称该表面就是椅子几何中心。

## 配置

`factory-camera-config.json`已填入此前确认的Topic、640×480右目内参，以及同frame单位变换候选。
`display_rotation_degrees=0`符合本次站立后的厂家图像方向；若设为180，只旋转提供给模型的两张图，目标框逆向转换回原始像素。
不再次旋转内参或点云。若厂家ROS图像本身已正向，将此字段改为0。ROS原始Image不依赖JPEG EXIF。
默认最大配对时间差0.002秒，选择缓存中最新匹配数据对。
单位变换来自此前投影方案，仍是待真机进一步核对的候选；原始HAL JPEG不能套此校正内参。

`factory-navigation-config.json`：

| 字段 | 值／含义 |
|---|---|
| `navigate_action` | `/navigate_to_pose` |
| `compute_path_action` | `/compute_path_to_pose` |
| `task_service`、`task_state_topic` | `/navi/command`、`/aima/algo/navi/state` |
| `navigation_frame` | 默认`map`，应与当前厂家导航坐标系一致 |
| `base_frame` | 实测`base_link`，相机外参从厂家sensor_extrinsics_T.yaml读取 |
| `stand_off_m` | 默认停靠偏移0.65米，模型可按任务指定其他值 |
| `behavior_tree`、`planner_id` | 空值使用厂家默认配置 |
| `task_timeout_sec` | 导航循环默认300秒 |

任务层总超时通过`T1_TASK_TIMEOUT_SECONDS`设置。可通过`T1_FACTORY_CAMERA_CONFIG`、
`T1_NAVIGATION_CONFIG`或命令行参数更换配置。

真机需要已经运行厂家导航、地图／定位和相机到导航坐标系的TF。
程序不自动建图、回充或启用OTA功能。原厂pnc已在同步短测中驱动MC，前后相机确认了场景接近。
当前厂家容差为0.25m，不代表精确到点；map→odom静态，不代表VSLAM全局定位。
不同frame或Action名称可在配置中修改。

## 命令行

在已加载原有ROS2、厂家interface和DDS环境的终端运行：

```bash
source /opt/ros/humble/setup.bash
source /robot/software/interface/setup.bash

# 完整文字任务：实际调用模型和导航，最后播报
python3 deeptouch_navigate.py task "走到黑色椅子后面"

# 只生成第一个目标
python3 deeptouch_navigate.py task "走到黑色椅子后面" --preview

# 坐标导航；这些数字仅演示命令格式
python3 deeptouch_navigate.py pose 1.0 0.0 0.0 --frame map

# 仅查询厂家规划路径，不发送路径执行或走跑命令
python3 deeptouch_navigate.py path 1.0 0.0 0.0 --frame map

# 读取当前TF位姿
python3 deeptouch_navigate.py state
```

DDS环境沿用原有应用的`dds-profile`或`T1_DDS_PROFILE`，网页启动脚本会自动加载。
页面停止按钮、语音“deeptouch停止／取消”和CLI的Ctrl+C会请求取消当前Nav2目标。
回执区分取消请求和服务器最终取消状态。

## 无机器人演示

```bash
python deeptouch_navigate.py --output offline-demo.json demo
python -m unittest discover -s . -p 'test_deepseek_*.py'
```

demo使用合成RGB-D、脚本模型和模拟Nav2，不连接机器人或真实DeepSeek。
它运行deeptouch语音路由→工具调用→双图→深度提取→椅旁目标→回执→新观察→椅后目标→再观察→播报。
demo与单元测试不代表真实视觉识别或导航性能。

`navigation_succeeded`表示导航服务器成功，`visual_goal_confirmed`表示新画面关系判断，
`arrival_verified`表示两者同时成立；这是软件结果口径，不是外部独立测量。

## 接口依据

- `NAVIGATION_ASSESSMENT.md`：2026-10-27真机发现记录。
- Nav2 Humble：
  https://github.com/ros-navigation/navigation2/blob/humble/nav2_msgs/action/NavigateToPose.action
  https://github.com/ros-navigation/navigation2/blob/humble/nav2_msgs/action/ComputePathToPose.action
- TF2 Humble：
  https://github.com/ros2/geometry2/blob/humble/tf2_ros_py/tf2_ros/buffer.py
- TTS、ASR、相机依据本地官方SDK《接口说明》§2.2.1、§2.3.2；
  运行环境依据《PrimeBot SDK快速入门与集成指南》§2.1、§4。
- 厂家`/navi/command`的`SetNaviTask`定义未包含在公开SDK中，本版本没有猜字段调用。
  采用此前真机发现且定义完整的标准Nav2接口。
- 厂家室内导航、自主回充功能仍标有后续OTA说明：
  https://www.primebot.com/product_spec1.html

## 主要文件

- `deepseek_native_navigation.py`：Nav2客户端、TF转换、停靠点和重观察循环。
- `deepseek_rgbd.py`：双图、显示方向转换、前表面投影、主要深度簇。
- `deeptouch_navigate.py`：任务、坐标、路径、位姿与离线演示入口。
- `start_deeptouch_navigation.sh`：语音／网页启动入口。
- `package_deeptouch_navigation.py`：生成携带到真机的ZIP，不包含私有配置、密钥或现场图像。
