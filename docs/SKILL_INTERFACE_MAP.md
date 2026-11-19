# 八项技能：原厂接口与复用映射

更新：2026-11-05。负责人：Codex负责离线实现与验证；现场人员负责实物配置确认、试验现场及最终效果确认。以下均是实现映射，尚未构成真机技能验收。

## 1. 原论文到T1的对应关系

| 论文技能 | 上游文件/类/运行名 | 参数与原语义 | T1原厂优先路径 | 复用起点 | 当前缺口与下一步 |
|---|---|---|---|---|---|
| GoToLandmark | goto_landmark.py / GoToLandmarkSkill / goto_landmark | 地标图像选择；同层导航，跨层先去电梯 | 厂家地图、地标位姿、SetNaviTask与终态；保留原厂规划控制 | deepseek_native_navigation、navigation_map、navigation_correction | 新图kRecovering未解决；建立地图版本/楼层/地标一致映射 |
| NavigateNearObj | navigate_to_point.py / NavigateToPointSkill / navigate_to_point_on_ground | 选择可见对象实例，接近地面可达位置 | 厂家校正RGB/点云+TF形成实例3D位置，原厂导航接近 | factory_camera、rgbd、projection、object_docking、target_track | 旧框内点集需换为GSAM实例mask；验证地面落点和实际操作距离 |
| MoveBase | move_to.py / MoveToSkill / move | 相机视角F/B/L/R，0.3m微调 | 先用原厂导航目标；确需速度执行时用MC输入源与速度接口，保留原厂步态 | native_navigation、factory_velocity、command_stream、push_heading | 相机方向到地图方向变换、位移/停靠误差及新鲜反馈；不使用定时运动冒充到位 |
| Pickup | pickup.py / PickupSkill / pick_up_object | 原文左臂抓取选定实例，技能本身不移动机身 | 先核对厂家是否有抓取/末端能力；否则MC上肢+夹爪驱动执行必要IK/轨迹 | 上肢接口、upper_trajectory、factory_both_arms作为约束参考 | 双夹爪未安装、左右映射待核、工具与手眼标定、可达性、真实抓持反馈 |
| PushObjOnGround | push_obs_ground.py / PushObsGrSkill / push_object_on_ground | 对象实例与F/L/R方向 | 原厂导航到接触位；适用的原厂上肢预置动作+MC移动；姿态不足才补MC自定义上肢轨迹 | chair_geometry、push_alignment、factory_both_arms、factory_velocity | 旧空载联动通过，带载接触/对象世界位移与最终通路未验收 |
| OpenDoor | open_door.py / OpenDoorSkill / open_door | 左/右侧推门，完成通过 | 原厂接近、适用原厂动作和MC移动；按需要补几何/姿态编排 | door_push、door_close中的几何及复核 | 关门不等于开门；需推门侧、动作可达性、门开启与机身通过分别验收 |
| CallElevator | use_elevator.py / CallElevatorSkill / call_elevator | 按所需上下行按钮，呼叫并进入 | 厂家导航接近+MC上肢/适用原厂动作执行按钮接触 | factory_camera、native_navigation、上肢适配 | 未发现已复用的厂家完整电梯技能；按钮高度/点云/接触和开门事件待建立 |
| UseElevator | use_elevator.py / UseElevatorSkill / use_elevator | 按目标楼层按钮，出梯并在新楼层定位 | 原厂接触执行+导航+楼层地图加载与定位 | manual_mapping、mapping_finish、native_navigation | 不以模型猜楼层替代到层证据；按钮反馈、出梯、切图与重定位待验收 |

上游文件均相对`third_party/bumble/bumble/tiago/skills/`。公开SDK和固件扩展接口的区别见FACTORY_INTERFACE_CONTRACT。

## 2. 每个技能必须提供的行为

- 输入记录观测编号、参数、对象实例ID、坐标系、地图ID/版本和标定版本；指令不能跨图或用过期观测执行。
- 执行结果分为运行、成功、失败、取消和未知；请求受理与真实效果分开。
- 错误类型至少区分定位/TF、深度、目标关联、不可达/无IK、原厂拒绝/执行失败、抓持失败、接触/楼层结果不明。
- 记录输入源与动作模式的取得和释放；取消不自动等价于物理停止，等待真实反馈。
- 效果证据按技能定义：导航需终态加位姿；抓取需正确对象离台并保持；推物需对象世界位移；门需开启/通过；电梯需按钮效果、到层和定位。

## 3. 原厂不足时的决策

先检查文档、现有原厂运行模块和可用固件接口，再记录具体缺口。几何计算、参数生成与任务编排可以在应用层补充；机身运动仍由原厂执行。当前没有依据要求重写步态、平衡控制器或整套导航。

正式复现中尽量保留原文抓取左臂/按钮右臂的分工。T1确因工作空间需要改变时记录平台差异；双夹爪带来的新策略作为扩展实验，不能无记录地替换原设置。

## 4. 与论文实验的关联

三类任务共享上述八项技能，不能为不同方法偷偷更换执行器。BUMBLE/COME/IM采用同一T1技能能力与效果判据。详细场景数、冻结规则、离线预测、消融和用户评价见PROJECT_PLAN第7节；每个trial由运行编号关联技能证据。
