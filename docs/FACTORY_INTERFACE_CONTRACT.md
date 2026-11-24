# T1 原厂接口契约：离线核对版

更新：2026-11-05。本文不提供运动执行命令。公开SDK已做文件级锁定；固件扩展只来自旧项目代码和现场记录，尚未在本轮设备上重新绑定。

## 1. 公开SDK明确提供

接口依据：`references/factory/sdk/接口说明.md`及`aimdk_msgs/`对应msg/srv；消息本身、文档和现场实际不一致时记录争议，不自行选择一个覆盖其他证据。

| 能力 | 接口 | 类型 | 行为与验收要点 |
|---|---|---|---|
| 查询模式 | /aimdk_5Fmsgs/srv/GetMcAction | aimdk_msgs/srv/GetMcAction | 读取动作和生命周期，不能以服务存在证明模式正在运行 |
| 设置模式 | /aimdk_5Fmsgs/srv/SetMcAction | aimdk_msgs/srv/SetMcAction | 写操作；受状态机转换条件约束，需完成状态反馈 |
| 预置动作 | /aimdk_5Fmsgs/srv/SetMcPresetMotion | aimdk_msgs/srv/SetMcPresetMotion | 写操作；受理不等于肩肘到位；CSV资源和固件版本也属于依据 |
| MC移动 | /aima/mc/locomotion/velocity | aimdk_msgs/msg/McLocomotionVelocity | 写操作；通过原厂模式、输入源、频率与反馈约束执行 |
| 输入源取得/释放 | /aimdk_5Fmsgs/srv/SetMcInputSource | aimdk_msgs/srv/SetMcInputSource | 写操作；取得/释放均核对实际owner，不自动抢占其他活动控制器 |
| 输入源查询 | /aimdk_5Fmsgs/srv/GetCurrentInputSource | aimdk_msgs/srv/GetCurrentInputSource | 只读；用新鲜owner状态判断是否取得控制权 |
| MC自定义上肢 | /aima/mc/custom/joint/command | aimdk_msgs/msg/McCustomJointCommand | 写操作；保留MC，按合法模式与约束发送，不能混用HAL直控前置条件 |
| 关节状态 | /aima/hal/joint/state | aimdk_msgs/msg/JointStateArray | 只读；名称、位置、速度、effort与温度；effort不是已标定腕部力 |
| JPEG单帧 | CaptureJpegImage服务，实际端点需按文档/固件核对 | aimdk_msgs/srv/CaptureJpegImage | camera_id、timeout_ms；原始JPEG不能套用校正右目内参 |

公开SDK包标签为`sdk_t1-v1.0.0.0`，其package.xml声明aimdk_msgs版本`1.0.0`；两者均不是实机固件版本。

## 2. 旧项目实际使用的固件扩展

| 端点/数据 | 旧代码使用的类型 | 依据 | 当前状态 |
|---|---|---|---|
| /navi/command | aimdk_msgs/srv/SetNaviTask | deepseek_native_navigation.py:384起 | 有历史调用记录；类型未包含在本次公开SDK包 |
| /aima/algo/navi/state | aimdk_msgs/msg/NaviState | native_navigation及manual_mapping | 历史终态回执；需核对本机枚举和状态关联规则 |
| /navigate_to_pose、/compute_path_to_pose | nav2_msgs/action/NavigateToPose、ComputePathToPose | native_navigation | 优先由厂家任务入口管理生命周期；不另起Nav2服务器 |
| /percep/stereo/right、/percep/cloud | sensor_msgs/msg/Image、PointCloud2 | FACTORY_NAVIGATION及factory_camera | 旧部署报告校正RGB/点云配对可读；需相机标定、frame和采集时间对应 |
| /tf、/tf_static、/odom、/loc_pose | TF与nav_msgs/msg/Odometry | native_navigation、manual_mapping | 需区分静态变换、连续定位输出、收到时间与源时间 |
| /aimdk_5Fmsgs/srv/MapCommand | aimdk_msgs/srv/MapCommand | manual_mapping.py:178–194 | 写操作：开始/保存/取消建图；公开包没有该定义 |
| /aimdk_5Fmsgs/srv/GetMapList、GetMapData、GetCurrentMap | 对应aimdk_msgs服务 | 同上 | 旧实现按返回地图ID和元信息交叉核验；需从固件取得定义 |
| /navi/loadmap | aimdk_msgs/srv/LoadNaviMap | manual_mapping.py:188 | 写操作；加载成功不等于定位成功 |
| /aimdk_5Fmsgs/srv/MMStartLocalization | aimdk_msgs/srv/MMStartLocalization | manual_mapping | 写操作；不能以启动请求通过证明跟踪稳定 |
| /slam_state、/aima/map/build_state、/grid_map | SlamState、MapBuildState、OccupancyGrid | manual_mapping.py:190–199 | SlamState/MapBuildState未在公开包中；Tracking状态和地图身份需真实记录 |

上述端点是旧项目有来源的候选契约，不是未经核对即可执行的配置。类型能导入、端点存在、请求受理、结果反馈有效四者分别记录。

2026-11-10 复核旧项目实机接口归档。`MapCommand` 和 `MapCommandTask` 的请求只列 START、CANCEL、SAVE，均含 `task_id`、`map_name`、建图模式，后者另有令牌；请求未提供旧图 ID 或显式续建动作。`MapBuildState` 注释提及建图/扩展执行 ID，但该状态字段不能确定如何启动已保存地图的增量建图。已核实的读接口用于独立地图备份，续建入口仍待原厂确认。来源见 [旧项目手动建图记录](../references/yuanzai/docs/MANUAL_MAPPING.md#原厂手动遥控建图准备)。


2026-11-13 独立地图模块复核 11 月 12 日固件归档。MMStartLocalization 的输入为 map_id，MapLocalizationTask 的输入为命令、任务编号、map_id、令牌，两者都无初始位置和朝向字段。历史 ROS 图出现底层 StartMapping、SaveMap、CancelMapping，现有归档缺少证明从指定旧图续建且保留重定位状态的请求和成功回执。/grid_map 的历史发布者是 aimrt_vslam。确切传感器订阅、地图目录外依赖、初始位姿入口与续建语义均待现场核对。地图工作台提供只读接口盘点，详见 [地图工作台](T1_MAP_WORKBENCH.md)。

2026-11-13 在元仔当前固件只读取得 `/slam/mapping/start`、`/slam/mapping/save`、`/slam/localization/start` 的实际定义。底层 StartMapping 请求只有请求头。SaveMap 和 StartLocalization 只有请求头及 map_path，仍无显式续建或初始位姿字段。实读 `/grid_map` 和 `/aima/map/build_state` 原厂发布 QoS 均为 RELIABLE / TRANSIENT_LOCAL。见 现场接口和话题证据（本地项目路径 `runs/20261113_p1_map_start_001/sensors.json`）。

## 3. 需要特别处理的差异

- 元仔实机的物理侧以机器人自身为准。用户在 `20261121_140708_teaching_adb29ed5` 确认 `FR_HIP_PITCH_Joint` 驱动左臂。直控和示教的物理侧别名将左臂映射到 `FR` 组，右臂映射到 `FL` 组。直接给出的正式电机名照原值下发，反馈与历史记录保留原厂键。 当次动作回执（本地项目路径 `runs/dialogue_20261121_140708_teaching_adb29ed5/terminal.json`）
- 旧原厂双臂2015抬起/100复位及WBC空载组合有记录；具体动作资源和模式值先对应固件版本，不能自动升级为加装夹爪后的带载通过。
- 原厂地图/定位的公开定义缺失是接口资料缺口；不据此宣称原厂没有导航或直接自研替换。
- 现有单独JSON桥、deeptouch请求/响应话题、HTTP端口都是旧应用协议，与原厂端点分开。

## 4. 首次联机需要保存的只读证据

1. 固件、SDK、操作系统、ROS发行版与原厂相关模块的实际版本标识。
2. 上表扩展接口的类型定义、嵌套消息、QoS、发布者/服务身份及接口摘要；不要导出凭据。
3. 当前地图ID/名称/分辨率/原点/尺寸及相应地图文件哈希。
4. 定位状态、导航状态、TF和loc_pose的同步样本，保留源时间、接收时间及frame，不改旧时间戳冒充新数据。
5. 相机校正来源、分辨率、内外参、RGB/点云采集时间差和对应frame；复用已有验证，重点检查版本是否变化。

只读记录可通过PC端ROS2节点或经SSH在板上运行的ROS2节点采集。SSH承担管理和文件传输，数据接口仍是ROS2；部署位置尚未切换或连接验证。

## 5. T1 Pro 原厂任务流只读核对

在大脑板的 Bash 终端加载已核对的 ROS2 环境，再查询历史 ROS 图里出现过的服务。先以当前服务返回的类型为准。以下两条类型定义命令使用历史类型，若现场有差异，记录差异并改用现场返回的类型。

```bash
source /opt/ros/humble/setup.bash
source /robot/software/interface/setup.bash
ros2 service type /aimdk_5Fmsgs/srv/AgentFlowTaskCtrl
ros2 service type /aimdk_5Fmsgs/srv/TaskInjection
ros2 interface show aimdk_msgs/srv/AgentFlowTaskCtrl
ros2 interface show aimdk_msgs/srv/TaskInjection
```

用户回传确认两项服务类型都与历史 ROS 图一致。`ros2 interface show` 在递归展开 `CommonRequest` 时把生成 IDL 的 `//` 行当作消息定义解析并失败。直接读取 CLI 定位到的服务定义文件，保留原厂字段注释，绕开递归展开。

```bash
python3 - <<'PY'
from pathlib import Path
from rosidl_runtime_py import get_interface_path

for name in ('AgentFlowTaskCtrl', 'TaskInjection'):
    path = Path(get_interface_path(f'aimdk_msgs/srv/{name}'))
    print(f'\n=== {name} · {path} ===')
    print(path.read_text(encoding='utf-8'))
PY
```

保存 `.srv` 定义中 `---` 前的请求与之后的回执。区分流程内容输入、预置任务 ID、启动或取消等控制字段。对需要理解的嵌套类型用相同方法读取原文件。即使有通用文本或 JSON 字段，也需要原厂约定说明允许的内容和语义。递归行为见 [Humble 0.18.19 的 `interface show` 源码](https://raw.githubusercontent.com/ros2/ros2cli/0.18.19/ros2interface/ros2interface/verb/show.py)。

用户已从大脑板读取并回传两份原厂定义（本地项目路径 `runs/20261110_p0_factory_agentflow_001/definitions.txt`）。`AgentFlowTaskCtrl` 启动时必须提供 `json`，`program_id` 是可空的校验字段，另外有停止、恢复、取消和启动时打断选项。该服务优先用于核对现有原厂任务执行入口。`TaskInjection` 文档标题为任务注册注入，输入包含 `TokenCommon token` 与 `string data`，仍需确认授权、载荷协议和注册语义。两份定义均未给出 JSON 内部结构、重启持久化或实时 RGB-D 决策机制。下一项并行找原厂成功的 AgentFlow JSON 样例及提供节点、订阅与运行反馈。未确认格式和动作范围前保持只读。

在同一终端用下面的 ROS 图查询找到服务提供节点。该版使用 Humble 的 `RuntimeError` 基类记录查询异常，避免依赖板端 `rclpy.exceptions` 没有导出的异常类。

```bash
python3 - <<'PY'
import time
import rclpy

wanted = {
    '/aimdk_5Fmsgs/srv/AgentFlowTaskCtrl',
    '/aimdk_5Fmsgs/srv/TaskInjection',
}
rclpy.init()
node = rclpy.create_node('lumina_agentflow_probe', enable_rosout=False,
                         start_parameter_services=False)
try:
    time.sleep(3)
    found = set()
    for name, ns in sorted(set(node.get_node_names_and_namespaces())):
        node_name = f'{ns.rstrip("/")}/{name}'
        try:
            matches = wanted.intersection(dict(node.get_service_names_and_types_by_node(name, ns)))
            if matches:
                found.update(matches)
                print(f'\n=== {node_name} ===')
                print('提供服务:', sorted(matches))
                print('订阅:', node.get_subscriber_names_and_types_by_node(name, ns))
                print('调用的服务:', node.get_client_names_and_types_by_node(name, ns))
        except RuntimeError as error:
            print('节点查询失败:', node_name, error)
    print('\n未定位提供节点的服务:', sorted(wanted - found))
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

历史任务反馈候选可用 `ros2 topic info -v /aima/task_engine/agent_flow/task_info` 和 `ros2 topic info -v /aima/task_engine/task_status` 查发布者和类型。将节点的相机、深度或上游感知输入与任务状态联系起来，保存原始输出。存在数据连接可作为线索，确认运行时会根据 RGB-D 改变决策需要原厂说明或后续受控任务对照。此轮只读阶段无需发送任务、发布控制消息或切换模式。

用户回传当前节点图（本地项目路径 `runs/20261110_p0_factory_agentflow_001/task-engine-graph.txt`）。两个服务均由 `/task_engine` 提供。其 ROS 图的 40 项订阅中未见原始图像、深度图或点云类型，能看到 `/percep/detect/env`、`/perception/follow_candidates`、导航反馈和智能运动任务反馈等。其 51 项服务客户端包括单帧 `CaptureJpegImage`、`ObstacleCheck`、`/navi/command` 和 `SpawnIntelligentMotionTask`。这些是可用连接线索，尚未证明 AgentFlow 实际会调用其中任一项，也无法排除下游或内部的实时感知。接下来只读核对 `AgentFlowTaskInfo`、`GetTaskInfo`、`SpawnIntelligentMotionTask`、`IntelligentMotionTaskState` 的原始定义，判断流程反馈能否提供样例线索、智能运动入口能表达什么目标与结束状态。图谱原文件 SHA256 `f2826c408e212486b51b73e1a83b1ca2c814d3dfe8623d3657ab2e97a518529d`，为用户回传文本的逐字节副本。

用户已回传任务反馈及智能运动服务定义（本地项目路径 `runs/20261110_p0_factory_agentflow_001/feedback-definitions.txt`）。`AgentFlowTaskInfo` 按 `program_id` 与 `node_id` 上报开始、进入、退出、失败等事件，并带时间戳、变量快照及日志，可优先用作 Windows 端步骤查看。定义没有流程图 JSON 或专门的 RGB-D 决策证据字段。`GetTaskInfo` 接受 `TaskState`，返回当前执行任务的通用 JSON，具体是否含流程图待验证。`SpawnIntelligentMotionTask` 接受 `IntelligentMotionTask`，成功返回仅表示已入队。按 `task_id` 关联 `IntelligentMotionTaskState` 判断运动结束或异常。下一项只读取得 `msg/IntelligentMotionTask`、`msg/TaskState` 原始定义，继续寻找原厂成功的 AgentFlow JSON 样例和视觉导航能力证据。

通过已核验的 SSH 路径完成大脑板只读接口与拓扑核对（本地项目路径 `runs/20261110_p0_factory_agentflow_002/stdout.txt`）。`IntelligentMotionTask` 当前定义只有动作枚举和启停字段。三个动作是后退 2.5 m、半径 2 m 环绕和后退 6 m 的运镜动作。`/trajectory_tracker` 确实订阅二维目标检测和点云，但该服务没有可输入的地标、VLN 指令或任意位姿，排除其作为通用 VLN 入口。`/robot_navigation` 提供的 `/navi/command` 接受 `PoseStamped`，`description` 只用于观察。`/coreon_fusion_ros2_node` 提供 `ObstacleCheck` 并订阅 Metoak 左图、深度和点云，可作为原厂视觉导航避障配套候选，调用语义和阈值仍须验证。

`GetTaskInfo` 定义中的 `TASK_GRAPH_FLOW=11` 已用于一次真机只读查询（本地项目路径 `runs/20261110_p0_factory_agentflow_003/stdout.txt`），返回 `null`。初次监听发现可靠性 QoS 不兼容，随后按发布者 `BEST_EFFORT/VOLATILE` 重采（本地项目路径 `runs/20261110_p0_factory_agentflow_004/stdout.txt`），5 秒内收到 0 条事件。板端有限文件名扫描未见可用流程样例。未启动流程或运动。下一步从原厂图形化编程的成功样例取得 JSON 节点结构，单独核对其节点能力和启动回执；同时按 P1 准备板端 RGB-D 决策，优先复用原厂障碍检查和运动接口。

历史证据见 大脑板 ROS 图（本地项目路径 `runs/20261106_p1_firstlink_004/boards/brain/capture/graph.json`），命令语义见 [ROS2 Humble 服务教程](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.rst) 和 [节点教程](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Nodes/Understanding-ROS2-Nodes.rst)。
