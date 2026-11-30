# yuanzai 复用清单

## 2026-11-29 T1 上肢重力与负载补偿（离线）

在原厂 20 N·m/rad、阻尼 3 的位置伺服外按各关节角差积分。轨迹和后台持位共用同一份补偿，显式前馈单独保存。适用于有带时标角度反馈、可叠加前馈力矩的软位置伺服。换机构时须重新核对误差符号、负载、时间常数及保护阈值。离线模型采用 0.10 s 一阶响应，真机资料提供稳态角差与力矩。[补偿与限幅](../src/lumina/t1_upper_compensation.py) · [动力学回归](../tests/test_t1_upper_compensation.py) · [当前验证](STATUS.md)

## 2026-11-18 本机对话接替任务推理

复用 `execute_task`、示教任务包、`FactoryTools`、原厂地图位姿和视觉证据。板端 `DialogueModel` 通过已校验的观测附件与有编号的 JSON 回复调用当前对话。模拟覆盖导航、视觉技能、重复与迟到回复。候选 `f38b17f24b78244f` 已发布并在真机原地预览核对。 [当前状态](STATUS.md)

## 2026-11-18 Codex 任务看板

复用 `MapWorkbench`、原厂同图位姿流、`ChatTask.apply_navigation_receipt` 和板端 `run-status`。看板仅取运行编号的回执，当需要换目标时等待控制端提交。历史回放沿用实际位姿与终态。Windows 可在地图导航页回放到位和定位异常。 [验证](../runs/20261118_p1_p5_task_monitor_001/workbench-replay.json)

## 2026-11-18 对话任务与蓝点诊断

本机沿用 `chat_t1.py` 观察文件收集、`MapConnection` 持久通道、原厂 `site-navigate`、`run-status`、`cancel` 和 `PoseGate`。板端候选 `d570e027efe756cd`，44 文件，Windows 入口沿用已有地图地库。22 次历史回执入口调用和 350 项回归见 [本轮证据](../runs/20261118_p1_p5_chat_task_001/)。无跨项目源码复制。实际蓝点原地跳动根因及对话实机执行待现场验收。

## 2026-11-16 已有地图示教与本机 Codex 离线决策

复用 MapWorkspace 的原厂身份和持久栅格、MapWorkbench 的后台位姿与扩图、SavedMapObserver 的同图校验、阶段学习和任务包，以及 MapNavigation 的 25 厘米足迹、路径预检和目标执行。本机 `tools/decision_t1.py` 用同一个循环回放已有相对移动和原厂地图导航，核对指令编号、同图、停稳、新观测。无跨项目源码复制。339 项回归和候选 bc8721b67a57f234 的 SHA-256 见 [本轮记录](../runs/20261116_p5_codex_loop_001/)。

## 2026-11-16 示教主工作台点选导航

复用独立地图工作台的 `MapWorkbench` 画布、`Geometry` 坐标转换、`SavedMapObserver` 同图 TF 校验和 `MapNavigation.navigate` 原厂执行。沿用持久 SSH、板端后台运行、运动互斥和按运行编号取消。原厂 `/compute_path_to_pose` 来自既有固件接口记录，沿用 Nav2 Humble 的当前位置起点。Windows 本机地图 3 验证、315 项离线回归与 42 文件候选见 [本轮证据](../runs/20261116_p1_site_navigation_001/)。真机验收待现场授权。共享复用归档保留源入口、候选 SHA-256 与验收方法。

## 2026-11-13 独立场地地图

复用 `t1_factory_map.py` 的原厂 PNG 归档、`t1_teaching_map.py` 的原厂会话与任务归属、`t1_map_navigation.py` 的同图加载和定位检查、现有 Windows SSH 发布与校正右目解码。独立工作台读取原有 visual-map.json 格式，并把地标、多图及连通关系放入场地地图版本。已有原厂证据见 [契约](FACTORY_INTERFACE_CONTRACT.md)，离线与待真机边界见 [地图工作台](T1_MAP_WORKBENCH.md)。

## 2026-11-12 主模型直接决策与精简输入

复用本项目Responses适配、原始关节证据、场景/执行记忆和既有SSH发布；按用户要求关闭ACE，关节摘要通过索引表格及共享说明无损压缩，保留原图与各帧数值。运行请求增加low输出冗长度和ultrafast服务档位，分别保存请求/返回档位，不把第三方未回传档位冒称已生效。38文件发布 `a1c20f03a1c5d2c9`、107项离线检查、4帧14关节逐值还原及两次真实归档API回放见 `runs/20261112_p5_primary_compact_001/`。工作台已载入原任务版本1，运行由用户点击。无跨项目源码、凭据或权重复制，无机器人运动。

## 2026-11-12 关键词框选与直接决策

复用本项目grounding、阶段合同、真实回执/场景记忆、关节证据与原厂工具；从已学地标文本提取关键词，不引入额外提取模型。按用户要求关闭独立阶段/停靠语义调用，取消其主模型可见性回退，ACE直接框选后由一次主决策判断动作及进度。无跨项目源码、凭据或权重复制。发布 `888fc8739d9b4ba7`、38文件读回、100项离线检查、工作台就绪见 `runs/20261112_p5_no_stage_check_001/`。实际运行由用户点击，未代执行。

## 2026-11-12 持续持位与机身移动

复用本项目原厂MC六关节消息、关节反馈、速度输入源、模式服务与发布流程；采用 `references/yuanzai/docs/FACTORY_UPPER_LOCOMOTION.md` 保存的1014双runner依据，并只读重新核对当前运控板配置。旧 `robot_apps/deepseek_upper_locomotion.py` 仅查阅接口组合思路，没有复制其固定速度/时长/幅度、推椅流程或代码。新增本项目 `t1_upper_hold.py` 实现持续目标发送，ROS接收独立executor，发布清单已纳入。38文件 `bd57e4a34666c82d` 的SHA256及机载配置只读快照见 `runs/20261112_p5_continuous_upper_001/`；112项离线检查通过、板端导入通过，无实际运动。未修改原厂控制器/配置，未跨项目复制凭据。

## 2026-11-12 GPT-6 Astra 部署与关节理解

复用本项目 Responses 适配、DPAPI凭据和固定SSH发布通道；37文件最终版本 `2ebdcb4ffd08b37d` 哈希/导入核验见 `runs/20261112_p5_gpt6_astra_deploy_001/deployment-with-joints.json`。示教沿用原厂关节流和跨板时间关联，新增有序起止、极值及速度/力矩峰值摘要，原始数据不改。保留阶段内中间反馈，路径模式开放已有move_base，没有新增控制器或改原厂限位/平衡。47项测试通过，板端真实模型图文调用通过；没有站起/运动/录制。无跨项目源码或凭据复制。

## 2026-11-12 对话单步接管入口（未部署）

复用本项目 `Robot.observe`、`FactoryNavigation.navigate`、原厂 `/follow_path`、局部栅格/足迹、采集时刻 TF、`.motion.lock` 和 cancellation_file，新增 `src/lumina/t1_chat_control.py` 及 Windows `tools/chat_t1.py`。没有跨项目复制、没有模型或密钥变更。发布清单候选 `b00aa304aaf9bd41`（36 文件）及 SHA256 在 `runs/20261112_p5_chat_control_001/local-source-manifest.json`；7 项相关离线测试通过。两次原 SSH 网关连接超时，未部署或运动。用户选择“看电梯1”，但要求等其开始口令。

## 2026-11-12 阶段关键场景记忆

最终发布 `0d93009d3443ed92` 在下述场景版本上兼容额外空 stage 注释，目标记忆模块哈希不变。原录像恢复学习后完成板端 recall 核对，Windows 工作台重开载入“看电梯1”；没有模型决策回放、没有运动。首次格式失败及保存回复恢复证据保留在同一运行目录。

参考旧 `references/yuanzai/code/deepseek_target_track.py`（SHA256 `9e4554ec57e9b16a6fdea6608bfb5ba47bf8b0e481c5de35562924f937a77ef7`）和 `references/yuanzai/code/deepseek_native_navigation.py`（`6885adf1e8b666b8b0e913683a93dcb555bacc996723f1cf03a3bfc2ec21e8db`）的首帧目标参考、上一轮实景、连续目标关联和位置锁定流程，适配为 `src/lumina/t1_scene_memory.py`（`8958550507fee2db848ebd4c26249ace6cb6fe4db356f6d19e2b80836f7bbed4`）。未直接搬入旧标定候选、固定点数/位移阈值或椅后几何。当前位姿来自采集时刻原厂 TF；目标 XY 如来自模型则仅作为有来源标记的历史方向估计，不作为测量或通行证明。原参考文件不改。

版本 `24ef26e879aa3026` 的 35 文件 SHA 清单、111 项相关离线检查、板端发布读回和导入证据见 `runs/20261112_p5_scene_memory_001/`。正常工作台暂停地图生命周期，历史地图归档保留。没有模型回放、没有自动运行或运动；完整任务由用户现场测试。

2026-11-12 建图启动修复继续复用原厂 YAMO、MapCommand 和当前录制，不修改 SLAM 本体。下游 StartMapping/StopLocalization 类型及新鲜 kDefault 状态由只读 ROS 图核对，证据 `runs/20261112_p0_map_start_fix_001/probe.json`。发布 `154ff760b607294e`，34 文件校验、224 测试；原会话恢复并实际接收建图数据。无跨项目复制、无新凭据或运动。

## 2026-11-12 地图导航版部署

用户开机后复用现有 SSH 发布通道部署 `3ca218221c879c05`，34 文件读回一致，板端语法/导入/原厂接口类型/CLI 通过，未启动任务或运动。证据 `runs/20261112_p1_mapped_navigation_deploy_001/`。没有跨项目复制或新增凭据。

## 2026-11-12 每次示教新图与有序地图导航

复用 `references/yuanzai/code/deepseek_manual_mapping.py`、`deepseek_mapping_finish.py` 及 `references/yuanzai/docs/MANUAL_MAPPING.md` 中的原厂地图目录、加载与定位流程，接口字段以 `runs/20261112_p0_teaching_map_001/contracts.json` 的实机只读结果为依据。继续使用本项目 FactoryNavigation、Robot、原始里程计录制、学习/任务包及事件通道；新增最小地图生命周期、路线编译和全局导航适配模块。不改变原厂 launch、步态、避障或标定，不猜测 MapBuildState.TwodPoint 单位。该消息只存原始证据，导航坐标来自同时间戳定位与里程计。

本轮无跨项目文件/权重/凭据复制，没有修改 references。候选 `3ca218221c879c05` 的 34 文件 SHA256、Windows 入口 SHA256、218 项离线测试及未部署状态见 `runs/20261112_p1_mapped_navigation_offline_001/`。历史副本来源仍由 `references/yuanzai/manifest.json` 追溯。单次末端对齐保留累计里程计漂移，真实新图及完整行走待开机验收。

## 2026-11-12 新示教学习恢复

复用本次板端原始录制、21 张关键帧、学习/记忆/召回与发布通道；只调整 DS 学习输出预算及错误证据记录，不重新录像、不更换模型、不复制凭据。163 项测试通过，发布 `8a8f12f71ae4c6a5` 的 31 文件校验通过。原失败响应与本次成功响应、部署及独立召回核验见 `runs/20261112_p0_learning_recovery_001/`；“看电梯”版本 1 已保存，无本轮运动。

## 2026-11-12 朝向模式与板端发布

沿用本项目停靠姿态解析、几何/现场核验和实际回执，区分明确方向与面向地标点，不改原厂控制器或路径接口。复用已核验 SSH/DPAPI 通道与发布逻辑；无跨项目代码、权重或凭据复制。发布 `0c3eed14f5ca71d4` 的 31 文件哈希、板端语法/导入/纯计算模式验证及入口结果见 `runs/20261112_p5_heading_deploy_001/`；160 项本地测试通过，未发送运动或开始采集。

## 2026-11-12 地标深度与语义停靠适配

复用 11 月 11 日 `StageExecution`、`ExecutionEvidence`、原厂可达候选/足迹/路径及动作后误差核对；复用已有 DS/ACE、DPAPI 通道、颜色修复、归档原厂右目 RGB-D/内参及 v6 示教任务。新增 `t1_grounding_depth.py`，同帧关联测量，原厂外参未验收时不输出机身测量。最终面向角由停靠点指向地标计算，不修改上游控制。源数据及 SHA256 见 `runs/20261112_p5_grounded_navigation_003/inputs.json`，31 文件待部署清单哈希与本地校验见该运行 `local-source-manifest.json` / `local-checks.json`。158 项测试通过，真实 API 与失败回放均保留，详见 `reports/20261112_grounded_navigation.md`。无跨项目代码/权重/凭据复制，无本轮机器人连接或部署。

## 2026-11-12 固定变量重测

复用同一组纠色图、锁定 GSAM 权重和现有 VisionModel。新增 `benchmark_grounding_controlled.py`、`score_grounding_controlled.py`，两支共用一次 DS 输出，取消额外模型选择。比较脚本使用 certifi CA 修复旧 Python 本机证书库解析错误，TLS 校验仍开启。无生产代码或上游源码修改、无板端部署。输入、协议、原始候选和回复、验证摘要保存于 `runs/20261112_p3_grounding_controlled_002/`。

## 2026-11-12 GSAM＋SoM 实测比较

沿用本项目锁定的 `BumbleGsam`、GroundingDINO Swin-B、HQ-SAM ViT-B、原 BUMBLE 掩码后处理和已纠色 4 帧数据，新增比较脚本，不修改上游参考代码或权重。比较脚本包含上游纯 PyTorch deformable attention 的 CUDA 运行分支，以及预先声明的保留小目标后处理变体；仅实验使用，未改生产入口或板端发布清单。复用现有 DS/ACE DPAPI 凭据，不复制凭据。每次运行的 `runtime.json` 保留来源/权重哈希及设备信息；最终脚本和图像校验见 `runs/20261112_p3_som_comparison_003/verification.json`。实测 GPU 为用户电脑 RTX 4060 Laptop 8 GB，机器人端未验证。

## 2026-11-12 定位辅助与颜色纠正

复用本项目已归档的原厂右目图像、点云、内参、版本 6 任务包、`VisionModel`、决策/阶段流程及 DPAPI 凭据通道。新增 `grounding.py` 和 `t1_color.py`，原始录像与任务包不变；来源与 SHA256 见 `runs/20261111_p3_grounding_holdout_001/manifest.json`、`runs/20261112_p3_grounding_integration_002/inputs.json`。无跨项目代码、权重或凭据复制；原厂控制未修改。旧视频导出使用本机 `imageio-ffmpeg`，不新增板端依赖。30 项板端源码哈希见该运行 `local-source-manifest.json`；本地 150 项测试通过，本轮没有板端连接或部署。

## 2026-11-11 执行证据与短时记忆

继续复用本项目的 `StageExecution`、原厂里程计与导航到点误差、`NavigationHistory`、任务包及板端事件回收；新增 `src/lumina/t1_execution_evidence.py` 维护计划、实际调用和现场核验，并核算停靠几何。无跨项目源码或权重复制，未改 `references/`。27 项发布文件及 SHA256 见 `runs/20261111_p5_execution_evidence_offline_001/source-sha256.json`；138 项离线测试通过。用户开机后已发布 `3f3f665850197fe8`，板端逐文件校验、语法、运行时导入及程序入口通过，证据见 `runs/20261111_p5_execution_memory_deploy_001/`；真实闭环待验收。

方法参考 [GuideNav](https://guidedogrobot-navigation.github.io/) 的连续视觉地点证据、[ConditionNET](https://dsliwowski1.github.io/ConditionNET_page/) 的动作前提/效果检查、[VICTR](https://ai4ce.github.io/VICTR/) 的进度相关示教检索。当前实现为轻量工程适配，未集成原论文网络或宣称等同论文结果；采用范围及限制见 `reports/20261111_p5_execution_memory.md`。

## 2026-11-09 两人交接资源

来源为 `D:/1_science_research/foundationpose` 的 `AGENTS.zip`（A）与 `Lumina.zip`（B）。原路径、目标路径、SHA256、用途及复制校验见 `runs/20261109_p1_p3_handoff_sync_001/manifest.json`。

| 来源 | 同步内容 | 验证状态 |
|---|---|---|
| A | 几何报告和验收条件、标定闭环诊断、只读证据读取、状态关联及测试 | 真机历史采集证据已归档，闭环差异已离线复算，右目到底盘变换待验收 |
| B | 感知报告、CPU GSAM、相机系归档检查、ACE 两阶段调用入口及测试 | 实际模型的合成观测回复已归档，真机数据已有相机系回放，完整真机两阶段待验收 |

## yuanzai 原始参考副本

源项目：`D:/1_science_research/yuanzai/New project/New project`。
本轮只读查看源项目并复制筛选后的参考文件，未改动源文件、部署程序或设备。每个文件的原路径和 SHA256 见 `references/yuanzai/manifest.json`。

| 内容 | 参考文件 | 纳入方式及状态 |
|---|---|---|
| 原厂导航入口、导航回执、到点复核 | FACTORY_NAVIGATION.md、deepseek_native_navigation.py | 作为 GoToLandmark / NavigateNearObj 的适配起点；历史短测通过，完整路线与新图定位未通过 |
| 原厂校正RGB与点云、深度测量、投影 | FACTORY_PERCEPTION_INTEGRATION.md、deepseek_factory_camera.py、deepseek_rgbd.py、deepseek_projection.py | 复用数据链路与时间配对，不把框内点集当作实例分割；以最新部署记录核对旧文档状态 |
| TF与图像采集时刻位姿 | deepseek_spatial_bridge.py、deepseek_navigation_map.py、deepseek_navigation_correction.py | 复用坐标、地图覆盖和误差复核逻辑；版本18失败配置不能直接采用 |
| 原厂双臂预置动作、MC速度 | FACTORY_UPPER_LOCOMOTION.md、deepseek_factory_both_arms.py、deepseek_factory_velocity.py | 优先保留原厂动作组合；空载通过不能证明新夹爪负载下可用 |
| 门与椅子的接触几何 | CHAIR_PUSH.md、DOOR_CLOSE.md、deepseek_door_push.py、deepseek_door_close.py、deepseek_chair_geometry.py | 部分几何和结果检查可复用；完整真机接触任务未验收 |
| 原厂手动建图和保存/重定位流程 | MANUAL_MAPPING.md、deepseek_manual_mapping.py、deepseek_mapping_finish.py | 作为首要排障入口；地图加载成功与定位成功分别验收 |
| 目标关联与靠近 | deepseek_target_track.py、deepseek_object_docking.py | 复用同目标跟踪与停靠思路；修复记录不能视为全部实机通过 |
| 任务日志 | deepseek_task_journal.py | 可适配日志结构；论文长期记忆需另按原协议实现 |
| 上肢约束与实时反馈 | upper_trajectory.py、JOINT_FEEDBACK_DIAGNOSIS.md | 复用边界和历史诊断；不直接采用旧实验控制参数作为带载配置 |
| 状态证据及失败记录 | DEEPSEEK_DEPLOYMENT.md、NAVIGATION_TF_V18.md | 保留最新部署状态和失败，避免重复走已回退路径 |

## 2026-11-10 实测关节录制

源文件 `D:/1_science_research/yuanzai/New project/New project/robot_apps/joint_echo.yaml`，SHA256 `8fcaeccecbe56a2851f830d031dd67d3cedf0092871f6318e4c99827e2975ae7`。目标 `configs/t1_teaching_joint_echo.yaml`，SHA256 `46da72c671965e5330cf282e3ec9860829ee92f4f07a91bb367501b758ccc310`。除首行用途注释外配置一致，用于实测关节缺少 ROS2 帧时的运控板只读采集。源配置有历史真机证据，Lumina 接入尚待现场确认。源文件保留。

## 迁入规则

1. 本轮 `references/yuanzai/` 保存的是筛选快照，**没有组成可运行部署包**，没有自动补齐所有依赖，也未执行其代码。
2. 实施时逐模块分析依赖，在 `src/` 下适配并保留来源；与模型工具调用耦合的部分拆出硬件适配器，BUMBLE决策与原厂执行分开。
3. DeepSeek代理和旧任务提示词只作工程参考。论文主实验保留BUMBLE两阶段决策、SoM和记忆协议，不直接用旧代理替代后宣称同方法。
4. 原厂扩展导航/感知接口的现场记录与公开SDK分别记录。设备固件、消息定义、调用语义和状态证据补齐后用于新项目。
5. 不迁入凭据、私有部署计划、旧活动配置、缓存、课件产物和全部历史发布包。原厂SDK已有原始压缩包，不重复复制旧项目整套SDK。

## P0依赖补充（2026-11-05）

已补充11个静态导入依赖至`references/yuanzai/dependencies/code/`，另存manifest，没有改动初始28文件快照。静态闭包不包含动态资源、机载原厂库或运行配置，仍不能直接作为部署包。详细审阅见SOURCE_AUDIT。
