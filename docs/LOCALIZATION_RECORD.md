# 原厂定位记录的离线检查

阶段：P1准备。实现：`src/lumina/platform/localization.py`，入口：`tools/check_localization_record.py`。

此程序只读取JSON记录，不导入ROS、不访问网络、不启动原厂模块或下发命令。它检查单个记录的定位证据一致性；通过不代表导航、机身完整占地或真实运动已验收。

## 记录格式（应用层格式，不是厂家ROS消息）

| 字段 | 含义 |
|---|---|
| schema_version | 当前为1 |
| ros_now_sec、wall_now_sec | 采集该记录时的ROS时钟与wall时钟；回放使用记录时刻，不把历史时间改成现在 |
| loaded_map_id | 原厂地图管理实际返回的当前地图ID |
| expected_map | map_id、frame_id、width、height、resolution、origin{x,y,yaw} |
| grid | 当前导航使用的地图几何及data占用数组；frame与原点要对应 |
| slam | 原厂定位状态字符串state、接收wall时间received_wall_sec |
| tf_pose | frame_id、源时间stamp_ros_sec、x、y、yaw |
| localization_pose | 与TF独立的原厂定位输出，同样包含frame、源时间和位姿 |
| tf_error | 可选，原始TF查询失败信息；不得用旧变换填补失败 |

记录采集器已离线实现，见READONLY_CAPTURE。本轮没有真实JSON样本，也没有验证板端ROS2运行。采集器首先核对话题类型并保存接口定义，再按已确认字段导出；未知字段保留失败。地图文件保存时可使用哈希引用大占用数组，当前检查器只支持直接data数组，不宣称已经支持这种优化。

## 当前判据

- 原厂状态为`kLoc:kTracking`，状态接收年龄不超过5秒。
- TF和原厂定位输出同处预期frame，源时间年龄0–1秒，拒绝未来时间、NaN和无穷值。
- 实际加载地图ID、几何、尺寸与预期一致；地图中心点落在已知自由格。
- TF和独立定位位置差不超过0.5m，朝向差不超过0.25rad。

上述时效/位置阈值以旧项目逻辑为起点，朝向一致性与地图身份为本项目补充。它们是定位记录检查阈值，不是按钮、抓取或精停精度承诺。真机定位退出条件还包括连续观测、冷启动恢复和路线验收。

## 已验证范围

板端采集批次的23项离线测试通过；加入Windows SSH/SFTP后整体37项通过。记录包括合成消息、包完整性和模拟传输，仍不等于真机通过。采集契约有错误时也会拒绝一致性通过。

10项合成记录测试通过：Tracking正例、Recovering配新TF、同几何不同地图、过期/未来时间、非有限位姿、未知/占用格、位置相同但朝向冲突、角度跨π、旋转地图坐标、缺失/损坏记录。合成记录仅用于软件验证。

输出始终保留`navigation_execution_verified=false`、`motion_authorized=false`、`footprint_clearance_verified=false`；不会由一个离线正例推断运动已获授权或路径可通行。

## 离线使用

在项目目录运行`python tools/check_localization_record.py <记录路径>`。退出码0表示记录一致，1表示检查未通过，2表示读取/解析失败。后续设备在线时只读采集和运动验证仍分开进行。
