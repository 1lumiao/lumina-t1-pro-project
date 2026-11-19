# 原厂导航只读联调准备

2026-11-09，P1。先验证原厂地图、连续定位和任务状态，为 `GoToLandmark` 的短程验收准备。外参精度、电梯按键和决策回放暂缓。

已从旧项目导入原厂地图「小屋」`小屋_20261102_164116_0e3c` 的原始 PNG 与元信息，地图 ID 为 `1`。PNG 校验通过，尺寸 216×196，分辨率约 0.05 m/格。归档地图元信息与 11 月 2 日原厂加载后的 `/grid_map_origin` 尺寸、分辨率、原点一致。历史定位状态为 `kLoc:kRecovering`。旧记录还同时出现静态及动态 `map→odom`，现场须确认当前发布关系。数据和逐文件哈希见 `data/maps/factory_map_1_20261102/provenance.json`。

两板已归档的 ROS 图显示原厂 `/navi/command` 类型是 `aimdk_msgs/srv/SetNaviTask`，状态来自 `/aima/algo/navi/state`，类型为 `aimdk_msgs/msg/NaviState`。地图查询为 `/aimdk_5Fmsgs/srv/GetCurrentMap`。旧图中 `/loc_pose` 未出现；此前另一次地图定位期间见过该话题类型，因此现场区分发现不到、收到 0 条、收到但不跟踪。`ros2 interface show` 曾在厂商嵌套 IDL 处报错，现有采集器的地图查询走已安装的 Python 消息绑定。

独立地图基准 `data/maps/factory_map_1_20261102/expected-map.json` 已验证可通过现有 Windows SSH 离线预检。9 个板端包成员、预期地图与本机目标配置通过检查，证据见 `runs/20261109_p1_navigation_prepare_001/offline-plan.json`。新一轮联调先用该基准只读观察，不修改地图或原厂运行状态。

现场在线并确认只读后，从 Windows 执行以下命令，`run-id` 每轮更换。

```powershell
& D:/anaconda3/python.exe tools/ssh_readonly.py capture --board brain --via-motion-control --mode localization --duration 12 --expected-map data/maps/factory_map_1_20261102/expected-map.json --run-id 20261109_p1_navigation_live_001
```

优先看 `current-map-query.json`、`latest-messages.json` 和 `checks.json`。接受条件为独立地图一致、SLAM 连续跟踪、真实位姿及时且与导航 TF 一致。单独保留当前 `NaviState`；查询成功或状态空闲只证明对应接口可读。若仍在恢复，先定位缺失的是地图、视觉定位状态还是 TF；路线执行及到达/取消在各项满足后另行现场验证。

## BUMBLE 地标与原厂地图的对应

论文 §III-A 和附录 §VII-A 将地标照片作为视觉拓扑地图的节点，同楼层二维占用地图用于规划路线。原版 `GoToLandmark` 按建筑和楼层读取地标照片，给照片加编号，模型选定编号后，查表获得该楼层的目标位置与朝向。原版 README 也分开设置占用地图和地标。 [论文](https://arxiv.org/html/2410.06237v1) [原版设置说明](https://github.com/UT-Austin-RobIn/BUMBLE#setting-up-building-occupancy-map)

「小屋」地图 ID `1` 只用于辨认这张原厂地图，真实楼层待现场记录。旧项目归档 `saved-map-loading-source.txt` 显示当时这张地图的 `topology.json` 中 `navi_points` 为 null。其后大脑板 ROS 图记录过 `/aimdk_5Fmsgs/srv/GetNaviPoints` 与 `SetNaviPoint`，尚未核对调用字段和当前点列表。原厂优先，下一轮先只读核对 `GetNaviPoints` 的实际定义和已有点，再决定用哪些点与地标照片关联。每条地标至少保存场地、楼层、原厂地图 ID、地标 ID、现场照片，以及已核对的 `map` 停靠位置和朝向。语义地标与占用图分别归档并由地图 ID 关联。当前没有给「小屋」添加虚构坐标。

2026-11-10 已实现地标资料格式 `data/maps/factory_map_1_20261102/visual-map.json`。同目录 `expected-map.json` 提供原厂地图 ID 和 `map` 坐标系，原厂地图分辨率、原点等保留在原有文件。格式按单张原厂地图及其所在楼层存储。

| 字段 | 内容 |
|---|---|
| `schema_version`、`map_id` | 版本 `1` 及同目录原厂地图 ID |
| `building`、`floor` | 实际建筑名称和整数楼层。空地图可先填 `null` |
| `landmarks` | 每项为 `id`、同目录内的相对图片路径 `image`、`pose` 中的 `x_m`、`y_m`、`yaw_rad` |
| `connections` | 每项为同层地标 ID `from`、`to`，以及 `bidirectional` 和 `evidence_ref`。证据可指向原厂地图记录或现场路线试次，`null` 表示待验证 |

显式连通字段是 Lumina 的资料组织方式。BUMBLE 原文描述地标照片及生成路径的占用图，原版 `GoToLandmark` 根据地标编号查目标位姿，规划由原有导航系统处理。T1 同样使用原厂导航，连通记录可用于核对地标关系。空列表只表示尚未录入，不能据此判定两地不可通行。

```powershell
& D:/anaconda3/python.exe tools/check_visual_map.py data/maps/factory_map_1_20261102/visual-map.json
```

本轮真实地图仅登记了原厂地图身份。照片、位姿和连通样例均在临时目录测试；通过项与拒绝项见 `runs/20261110_p1_visual_map_001/verification.json`。下一次先查原厂已有导航点，确认楼层后，再登记首批照片与停靠位姿，通行证据齐全后再填对应连通项。
