# P0 自主按键接口核对与示教目标契约

2026-11-10。离线核对公开 SDK、本项目锁定的原厂 SDK，以及 2026-11-06 两板 ROS 图。以下区分公开定义、历史发现和真机验收。

## 接口核对

| 能力 | 已有证据 | 下一步 |
|---|---|---|
| 原厂完整自主按键或末端位姿控制 | 公开 SDK 未查到可按目标按钮或末端位姿执行的接口。历史大脑板图有 `aimdk_msgs/srv/SpawnIntelligentMotionTask`、`aimdk_msgs/srv/AgentFlowTaskCtrl` 及对应状态话题。当前归档未保存这些扩展类型的定义 | 现场授权后先只读获取扩展类型、服务提供者与原厂说明。核对是否接受现场目标、目标坐标系和反馈语义，再决定能否直接复用。来源见[公开接口说明](https://github.com/PrimebotTech/primebot-t1-sdk/blob/main/%E6%8E%A5%E5%8F%A3%E8%AF%B4%E6%98%8E.md)和[历史大脑板图](../runs/20261106_p1_firstlink_004/boards/brain/capture/graph.json) |
| 原厂上肢关节目标 | `/aima/mc/custom/joint/command` 的 `McCustomJointCommand` 输入为按名称匹配的关节目标，SDK 要求原厂 MC 与 `BIPED_CUSTOM_UPPER`，通过 `GetMcAction` 核对实际运行状态。两板旧图的命令类型与锁定 SDK 一致。历史空载小幅试验有部分响应，目标跟随未通过 | 作为组合路径候选。先核对实时反馈、左右映射、状态切换和回撤，再按原厂限制验证受控动作。三维点进入该路径时，需通过验证过的工具模型与运动学求出当次关节目标。来源见[SDK 上肢定义](../references/factory/sdk/接口说明.md)和[历史试动结果](../references/yuanzai/docs/FACTORY_UPPER_LOCOMOTION.md) |
| 关节及完成反馈 | 旧图和 SDK 都有 `/aima/hal/joint/state`，历史还用原厂 DRP 录包和 AimRT/Iceoryx 读到关节数据。按钮灯或对应的面板响应是任务成功条件 | 只读核对关节反馈的新鲜度及来源。将关节到位、接触和实际按钮响应分别记录。关节电机力矩作诊断，接触力能力待确认。来源见[历史反馈诊断](../references/yuanzai/docs/JOINT_FEEDBACK_DIAGNOSIS.md) |
| 校正左目三维目标 | 历史机载图列出 `/metoak/camera/images/left`、`/metoak/camera/depth/left`、`/metoak/camera/point_cloud`。原厂日志有 `rectified_left_to_base_link`，同时列出校正输出和目标框使用的不同尺寸、内参 | 若需外部三维目标，先只读取得同组左图及配套深度或点云，核对时间、发布者、frame、图像尺寸、内参与深度编码，再用对应的原厂变换。现有取样工具默认右目，原样运行不会采到这组左目。来源见[历史大脑板图](../runs/20261106_p1_firstlink_004/boards/brain/capture/graph.json)和[原厂校正日志](../runs/20261106_p1_firstlink_004/stereo-calibration-probe.json) |

只读核对优先取 `aimdk_msgs/srv/SpawnIntelligentMotionTask`、`aimdk_msgs/srv/AgentFlowTaskCtrl`、`aimdk_msgs/msg/IntelligentMotionTaskState`、`aimdk_msgs/msg/AgentFlowTaskInfo` 的 `ros2 interface show` 结果。名称来自历史 ROS 图。对需要写操作的候选，先确认原厂语义，再安排受控面板上的无接触对准。

## 示教记录格式

以下是格式样例。`run_id` 和 `stream_id` 关联会话中已登记的来源，时间区间是对齐后的会话时间，单位为纳秒。方向键使用 `up` 或 `down`。楼层键保留现场标签，例如 `B1`。

```json
{
  "schema_version": 1,
  "skill": "press_button",
  "target": {
    "panel_hint": "电梯门右侧呼梯面板",
    "button_kind": "direction",
    "button_value": "down"
  },
  "success": {"kind": "target_button_lit", "cue": "下行箭头亮起"},
  "evidence": {
    "run_id": "format_example",
    "stream_id": "front_rgb",
    "start_ns": 100,
    "end_ns": 200,
    "outcome": "unclear"
  }
}
```

`success` 保存实际运行时要检查的目标按钮反馈。`evidence.outcome` 保存这次示范是否观察到它，允许 `observed`、`not_observed` 或 `unclear`。校验器检查字段、方向键值和证据区间。证据文件与对时需在真实示教时核对。按压位置取自执行时的观测，示教目标记录只接受上述语义字段。

实现见 [目标校验](../src/lumina/teaching_target.py)，测试见 [目标契约测试](../tests/test_teaching_target.py)。75 项离线测试通过，其中 4 项检查新契约。真机目标识别、控制与接触验收待做。
