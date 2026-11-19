# SSH板端只读采集程序

阶段：P1离线准备。Windows负责编写、打包、上传和下载；ROS2读取程序在机器人已核实的Linux/ROS2 Humble环境运行。

本轮尚未连接机器人。用户名已记录在项目私有配置中；采集包不含账号密码、私有配置、地址或SSH自动登录逻辑。两个板卡的地址与实际身份仍需分别确认。

## 1. 两种采集模式

**inventory**：建立观察节点，等待约3秒发现ROS图，记录话题/服务类型、选定话题发布者与QoS；使用有界`ros2 interface show`保存已列出的接口定义。会记录系统、内核、ROS环境；不会以SDK版本冒充固件版本，未取得的固件字段保留null。

**localization**：先做同样的契约采集，再读取已唯一匹配类型的`/slam_state`、`/grid_map_origin`、`/loc_pose`和导航状态；订阅TF；允许的应用服务查询只有`GetCurrentMap`。保存连续定位记录并调用现有离线检查器。

默认动态采样8秒，允许3–30秒；接口定义至多12个，每个最多等待2秒。初始化/图发现/定义查询耗时另计。服务请求超时后本次会话不重试；缺失类型、订阅失败、消息字段冲突、缺少TF或地图响应均保留失败记录。

## 2. 读写边界

- 不创建控制指令发布器、导航Action客户端或模式/建图/导航写服务客户端。
- 不调用MapCommand、LoadNaviMap、MMStartLocalization、SetNaviTask、MC或夹爪命令。可以读取这些接口的定义，读取定义不等于调用服务。
- 不启动/停止原厂程序，不改变地图、不重新定位、不调整DDS或原厂配置。
- 观察节点关闭rosout与参数服务；ROS中间件仍会产生正常发现流量和订阅流量，所以这里“只读”指不改变机器人业务状态，不声称完全没有网络流量。
- 未知frame不自动改名。当前版本只接收`/loc_pose`表明`map`与`base_link`的情况；其他frame保存原始证据并判未通过，等待核对后增加采集时刻的变换适配。

## 3. 首次使用顺序

先确认板卡地址与SSH主机身份，在用户授权的只读范围内上传独立目录，不覆盖旧项目。使用厂家已配置的ROS2/接口环境，不把Windows的Python或ROS包复制到机器人。

第一次只运行inventory，检查实际类型、发布者、接口定义、系统与ROS版本。板卡角色是调用方声明，程序会标`board_identity_verified=false`，不把命名当成板卡身份验证。

示意命令（在板端已加载正确ROS环境、进入包根目录后）：

```bash
python3 tools/collect_platform_readonly.py inventory --board brain --output ./captures/inventory-001
```

输出目录必须是新的。不得仅凭“命令运行完成”把P1标为通过。

完成接口核对并取得独立的目标地图ID、几何及来源后，才运行localization。expected-map文件包含map_id、frame_id、width、height、resolution、origin{x,y,yaw}，从已保存地图/原厂地图元信息核实，不从本轮观测复制一份当作真值。

```bash
python3 tools/collect_platform_readonly.py localization --board brain --expected-map ./expected-map.json --output ./captures/localization-001
```

以上命令不自动SSH连接。运动控制板可用`--board motion_control`分别采集inventory；不能因为跨板DDS看见相同话题，就把两块板当成同一台主机。

## 4. 输出与回收

- metadata.json：环境、声明角色、采集模式、错误、未验证的固件字段和不发送运动的标记。
- graph.json、interfaces.json及interface-*.txt：实时图、发布者/QoS、接口定义结果。
- profile.json：当轮只读契约与哈希。
- localization-*.json、checks.json：原始源时间和接收时间、标准化定位记录及检查结果。
- latest-messages.json、current-map-query.json：最新消息和原厂地图查询回执，便于解释转换失败。

Windows端已提供`tools/ssh_readonly.py`，通过SSH/SFTP上传、运行和回收，将原始文件存到`runs/<run_id>/boards/<角色>/capture/`，传输回执和哈希另存。Windows工具与凭据不在板端包中；使用说明见完整项目的WINDOWS_SSH文档。当前完成离线模拟测试，尚未连接机器人验证。

通过单条记录检查也不会设置motion_authorized、navigation_execution_verified或footprint_clearance_verified。P1还需要连续跟踪、冷启动恢复、控制输入源核对和后续路线验收。

## 5. 本轮离线验证与限制

测试使用明确标识的合成ROS字典，不是真机记录。覆盖类型缺失/冲突、写服务/控制话题替换拒绝、错误/过期地图回执、未知坐标系、无效四元数/时间、采集错误不误报通过，以及没有ROS的Windows也能查看帮助。

已核对Humble上游接口源码：

- [rclpy Node图查询、订阅和节点配置](https://github.com/ros2/rclpy/blob/humble/rclpy/rclpy/node.py)
- [rosidl_runtime_py按类型名加载消息/服务](https://github.com/ros2/rosidl_runtime_py/blob/humble/rosidl_runtime_py/utilities.py)
- [tf2 Python Buffer查询](https://github.com/ros2/geometry2/blob/humble/tf2_ros_py/tf2_ros/buffer.py)

厂家扩展字段依据旧项目manual_mapping源码，实际固件尚未运行验证。当前默认候选话题及服务只代表有历史依据的配置；首次inventory后如有冲突，先更新契约和测试，再开展localization采集。
