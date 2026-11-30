# 当前状态

**2026-11-30 P2/P5 · 已保存任务失败后的局部改进（#0018）。** 正常运行可将视觉步骤因证据不足退出的终态登记到任务长期记忆，以包 SHA-256、步骤号、失败运行和修订编号追踪。下一次运行在该步骤提示调整，按新回执复核原条件。另一运行实际经历恢复并满足原谓词后，才将该方法登记为已验证经验。[运行入口](../tools/t1_agent.py) · [局部修订与复验](../src/lumina/t1_step_improvement.py) · [学习输入读回](../runs/20261130_p2_p5_task_improvement_001/learning-memory-readback.json)<br>取外卖 v5 的[实机终态](../runs/dialogue_20261129_220658_teaching_f01b61f7/terminal.json)中，第 2 步左肩低约 4.76°，4 帧确认可承接。第 3 步缺少交接证据，原图未保存。本机已登记仅针对第 3 步的修订 `a8db7381…`，保留原包与通过步骤。6 趟正常工作台离线回放覆盖接袋、蓝盒巡检自然失败后自动改进、直接通过与明确阴性。接袋后续现场观测、净空和导航为模拟。13 个关联测试文件共 373 项通过。[修订来源](../runs/20261130_p2_p5_task_improvement_001/local-selected-task.json) · [回放与独立回执](../runs/20261130_p2_p5_task_improvement_001/workbench-replay.json) · [回归](../runs/20261130_p2_p5_task_improvement_001/final-regression.txt)<br>本机工作台已重开并选中 v5。候选发布 `665b2caa446bf4c9` 的 74 个清单文件通过本地打包检查，55 个 Python 文件编译通过。双板部署因固定主机名解析失败中断，两个已知局域网地址的 SSH 也超时。本轮未下发运动。下一步在网络恢复后运行 `python -X utf8 tools/t1_agent_remote.py deploy --control`，读回双板版本和板间握手，再由操作者发起带袋试验。[发布尝试](../runs/20261130_p2_p5_task_improvement_001/deployment.json) · [连通性](../runs/20261130_p2_p5_task_improvement_001/network.json) · [工作台](../runs/20261130_p2_p5_task_improvement_001/workbench-reopened.json)

## 2026-11-29 第 3 讲《视觉语言导航》连贯重构与启元生态扩充

以 [第3讲 视觉语言导航 (2).pptx](<../ppt/第3讲 视觉语言导航 (2).pptx>) 为底稿，严格沿用北邮原风格完成连贯性重排、启元生态扩充、公式页结构化视觉补强与实机 Demo 动图融入，保留原件未动（未纳入电梯口 Gazebo Demo）。2026-11-30 完成第二轮课堂可讲授性精调，已直接更新 126 页主成品 [第3讲 视觉语言导航（连贯与启元生态版）.pptx](<../ppt/第3讲 视觉语言导航（连贯与启元生态版）.pptx>)。

核心改动：① 调整第 2 章页序，将「最终停止与沿途最近位置」移至仿真引擎演进之后、评测指标之首；② 清除人机味模板句、否定句式与自证表述，全套顶部折行重叠清零；③ 从原始论文 PDF（BUMBLE、Nav2、Habitat、R2R、VLN-CE、nDTW、DUET、CoRL 2020 Sim-to-Real、NaVILA）提取高相关性原图替换简陋框框与 S060/S068/S069 卡通门，S005 改为三任务对等对照表，S007 恢复原北邮导航闭环图，重绘 S009 里程计累积漂移/地图校正曲线与 S012 二维刚体坐标变换图，S054 剥离送袋 Demo 仅讲启元仿真平台能力，重构 S075–S079 过门案例收口并自然引出 DUET/VLMaps/NavGPT/NaVILA 四大研究主线；④ 第 109 页采用用户提供的实机取外卖全程实拍动图（270×480、72 帧、4.47 MB）。

验证情况：全量 126 页离线 QA、文字重叠与风格扫描全部归零（越界 0、图片变形 0、空公式 0、残留 LaTeX 0、孤字换行 0、顶部折行重叠 0、缺失页码 0、缺失页眉 0、人机味 0、否定句式 0，4 段内嵌 GIF 逐帧解码通过）；WPS Presentation COM 导出 60 页重点页高清 PNG 并逐张人工复检 S005/S009/S012/S054/S068/S078 等关键改造页通过。本轮仅离线课件制作，4 段 GIF 全屏放映流畅度待试讲确认。

交接约定与入口：底稿固定为 `ppt/第3讲 视觉语言导航 (2).pptx`，延续北邮风格与内嵌轻量 GIF。原构建脚本位于 `tmp/vln_v2_20261129/`。<br>**2026-11-30 课堂修订。** 基于 [首次衔接修订](<../ppt/第3讲 视觉语言导航（连贯与启元生态版·衔接修订）.pptx>)，删去双门算例中画面没有的沙发和第 70 页重复释义，在第 71 页标出起点、行进方向和 B 门前停车区。再审全套 126 页，精修 78 页的重复解释、预防性措辞与转场。第 38 页换为同一厨房回放的入口帧，第 72–77 页由机载画面接过门几何与回执，第 109–122 页按接袋位、门区、桌边和交接顺序讲解。试讲使用 [课堂修订课件](<../ppt/第3讲 视觉语言导航（连贯与启元生态版·课堂修订）.pptx>)。PowerPoint 16.0 正常打开并导出 126 页，改动文字无越界，原公式、母版和内嵌 GIF 保留。 [双门修订入口](../tmp/vln_v2_20261129/cross-page/revise.py) · [全套精修入口](../tmp/vln_v2_20261129/cross-page/polish.py) · [验证回执](../tmp/vln_v2_20261129/cross-page/polish-check.json)

## 2026-11-29 P1 地图 3 双发布者底图绑定

用户在发布 `5524d439e6489643` 实测切图和重定位成功。绑定的 map_server 样本为 `1795941799827749965`，同图 aimrt_vslam 在进入 kLoc 前重新发布 `1795941800670745639`，导致位姿与禁行图持续等待。在 `65e13b4cc3faadf1` 实测底图与双代价图源戳全部对齐并成功发车至门口（`20261129_172554_teaching_3485e996`），修复 [t1_native_navigation.py](../src/lumina/t1_native_navigation.py) 第 172 行 `numpy.ndarray(uint8[16])` UUID 比较（[test_t1_map_navigation.py](../tests/test_t1_map_navigation.py) 136 passed）并零运动部署至 `06729cb39103211e`（`site_map_boot` 自动刷新 `enabled`）后，第 1 步在 `20261129_174812_teaching_37ef1286` 实测完美到点（误差 `0.21 m`、`0.02 rad`、`stop_confirmed=true`）；但第 2 步伸臂时因 [t1_dialogue_remote.py](../tools/t1_dialogue_remote.py) 中继启动 `watch_program()` 抢在 `_start()` 写入 `board-release.json` 前误以旧模式开启运控 `control-session` 提前创建运行目录，导致板间 `upper-peer-server` 报「本次运控会话已退出，未留下停稳回执」。现已修复 `LiveRunBridge._uses_board_upper_peer()`（4 个关联测试文件 146 passed），清理无动作空会话、重启运控 `lumina-upper-peer.service` 并重开本机示教工作台。

跨图保留停止旧定位、确认 kDefault 和 SwitchCurMap 的顺序。同图或跨图启动后等待新鲜 kLoc 状态，再调用 LoadNaviMap。绑定时核对地图 ID、调用后的发布时间、与存档逐格一致的内容，以及复读时仍为同一样本。工作台显式加载会重新取得发布，可修复旧记录。两路保留样本按 DDS 源戳取最新，两张代价图各自核对已应用源戳。双板部署入口读取大脑板用户 default.target 的 Wants，仅当地图 timer 或旧地图 service 已启用时刷新开机单元。[加载与绑定](../src/lumina/t1_map_navigation.py) · [部署入口](../tools/t1_agent_remote.py)

离线 pytest 共 28 个关联文件、642 项通过。双发布时序与门口正常入口 19 项复核通过，覆盖 base_first、id_first、old_master 和两张代价图先后更新。发布哈希用例在首轮同进程测试出现一次子进程超时，独立复跑及所在文件 92 项均通过。测试临时目录已清理。待另行授权后再做板端 ROS 2 插件编译和地图 3 实测，核对位姿蓝箭头、禁行图和两张代价图的最终源戳。21:21:00 工作台记录等待地图，21:23:13 地图 3 首次绘出定位蓝点，至 21:23:37 连续 105 帧为 `localized`。本轮只查本机实测回执，等待期间的板端加载时间及 DDS 源戳未采集，下次复现时需对照这两项。[地图连接记录](../runs/20261129_211949_p1_map_workbench_9cb81280/link.jsonl) · [定位记录](../runs/20261129_211949_p1_map_workbench_9cb81280/blue-point.jsonl) · [时序回归](../tests/test_t1_map_navigation.py) · [观察器与禁行图](../tests/test_t1_map_workspace.py) · [开机单元刷新](../tests/test_t1_live_control_entry.py)

## 2026-11-29 P1 开机地图恢复跨图切换（SwitchCurMap）修复与双板部署

针对开机恢复地图 `3` 报错「原厂加载已受理，尚未收到本次底图和地图 ID」，只读排查确认两处原因：① 11-27 17:40 板端新建地图 `4` 后原厂 `/robot/data/keyinfo/MapManagerModule/current_map` 变为 `4`，而原 `load_selected()` 未先停止旧图定位，也未调用原厂切图服务 `/aimdk_5Fmsgs/srv/SwitchCurMap`，导致 `/navi/loadmap` 虽在 53 ms 内发布了地图 `3` 底图，但 `GetCurrentMap` 仍持续返回 `4` 直至 12 秒超时；② 大脑板 `lumina-site-map.service` 与 `lumina-camera-ready.service` 仍指向 11-26 旧版 `380ae94b9e89ab7d`。

已联合本机桌面版 Codex（`codex.exe exec`，会话 `01a2265a-0287-7df0-a42c-4453eb8c128e`）修改 [t1_map_navigation.py](../src/lumina/t1_map_navigation.py) 与 [test_t1_map_navigation.py](../tests/test_t1_map_navigation.py)：跨图加载（`active_map != self.map_id`）时若旧图仍在定位则先调用 `MMStopLocalization` 等至 `kDefault`，再依次执行 `SwitchCurMap(map_id)`、`LoadNaviMap`、`MMStartLocalization(map_id)`；若开机首轮定位被拒后的重试阶段原厂不重发同图 `/map`，则复用本次启动、同地图版本、加载开始后的匹配底图。

验证与部署状态：
- **离线通过**：23 个关联测试文件 `629 passed`（0 failed）。
- **真机零运动部署与只读核验通过**：已部署版本 `5524d439e6489643` 至大脑板与运控板，`control-check` 与 `upper-peer-probe` 均返回 `ready`、`motion_commands_sent=false`；大脑板已执行 `site-map enable-boot`，`lumina-site-map.service`、`lumina-camera-ready.service` 与轻量视觉代理 `start-observer.sh`（`active`）均已切换至 `5524d439e6489643`。
- **待现场验证**：本开机未自动触发切图或运动；下一步由操作者在工作台「地图导航」点一次地图 `3` 的「加载并定位」，或在下次重启后验收跨图自动恢复与蓝箭头就绪。

## 2026-11-28 P2 启元 T1 变形爬楼跟拍 Isaac Sim 双视角演示

联合本机桌面版 Codex（`codex.exe exec`，会话 `01a220bd-c10a-7f81-93eb-45f1a37d2010`、`01a220c7-c176-7ca2-91d1-ce1e6a4e75da`、`01a22245-029d-7e22-be07-22ccc185064a`），通过 Tailscale 远程 72 号机（`deeptouch6@100.119.239.77`，RTX 4080 SUPER，Isaac Sim 6.2.0）完成启元 T1 Pro「一楼人形跟拍 → 楼梯口双足变四足 → 四足逐级爬两跑楼梯 → 二楼恢复人形继续跟拍」双视角运动学演示。复用现成 Revit 官方双层建筑模型（`rac_advanced_sample_project.ifc`，26 级楼梯，0.146 m 级高 × 0.300 m 踏深 × 1.60 m 净宽）、NVIDIA 官方写实骨骼人物 `F_Business_02` 及原厂完整 12 自由度 + 双轮 `T1-V2` 模型，新增 [t1_stair_film.py](../tools/sim_nav/t1_stair_film.py)、[t1_stair_motion.py](../tools/sim_nav/t1_stair_motion.py) 与 [t1_isaac_stair_film.json](../configs/t1_isaac_stair_film.json)，未改动 `src/`。

离线仿真验证（首版 `runs/20261128_t1_stair_film_001/`、v2 `runs/20261128_t1_stair_film_002/` 与最终 v3 `runs/20261128_t1_stair_film_003/`）：最终版成片 [dual-view-demo.mp4](../runs/20261128_t1_stair_film_003/dual-view-demo.mp4)（36.5 秒、1920×540、20 fps、H.264 `yuv420p`）730 帧本地全帧解码通过，七个回传文件 SHA-256 与 72 号机一致。按用户审片意见完成四项修正并实测核验（[v3 指标](../runs/20261128_t1_stair_film_003/metrics.json)）：① 双足严格满足两轮差速非完整约束（1F 沿 `+X` 纯直退 + 原地转向、2F 原地转向 + 沿 `-X` 纯直行，316 个双足间隔最大横向速度 `9.36e-17 m/s`，轮速误差 `3.12e-6 m/s`）；② 人形直立手臂改为体侧自然垂放（髋俯仰 `1.57 rad`、膝角 `-0.14 rad`、外展 `±0.12 rad`）；③ 明确区分「一二楼人形拍摄态」与「变形/爬楼暂停转场态」——1F/2F 共 304 帧点亮 3D REC 灯、云台跟人、叠加 `● REC`/取景框/绿框并连续计时，变形/爬楼/起身共 426 帧熄灭 REC 灯、云台平滑回正固定前视、撤掉 REC/取景框/跟踪框并显示 `⏸ STANDBY · 暂停录制` 且时码冻结在 `00:00:07:09`（二楼首帧续计）；④ 爬楼段保留机身步态起伏与横滚/俯仰微振，636 个支撑足样本对 CAD 踏面最大误差 `2.01e-7 m`。左视角 730/730 帧可见 T1，右机载视角 1F/2F 跟拍人物 100% 全身入画；[九帧拼图](../runs/20261128_t1_stair_film_003/qa_contact_sheet.jpg) 与高清单帧人工审图通过，新增脚本（582 / 375 行）AST 与零硬编码路径检查通过。本次仅为离线运动学视觉演示，不替代真机原厂运控双足↔四足变形与爬楼动力学验收；后续上真机前需在目标楼梯实测原厂 `BIPED_TO_QUADRUPED` 与 `QUADRUPED_LOCOMOTION_TERRAIN` 通过率。

## 2026-11-29 第 3 讲《视觉语言导航》PowerPoint 打开修复

配套 [逐页详解讲稿](<../ppt/第3讲 视觉语言导航（逐页详解讲稿）.docx>) 按实际播放顺序覆盖第 1–118 页，含 21 处公式、读图和案例展开解释。已用 Microsoft Word 排版为 28 页并检查渲染。老师过稿时可按标题导航与课件同步翻阅。 [对应课件](<../ppt/第3讲 视觉语言导航 (2).pptx>)

从用户截图指定的 118 页课件复现 Microsoft PowerPoint 打开失败。第 53–54 页缺少形状树的 `p:nvGrpSpPr`，补回该元素。原稿与修正版逐部件对照，仅这两个页面的结构改变，公式、图片和三段 GIF 保留。本机 Microsoft PowerPoint 16.0 以 `OpenAndRepair=False` 打开全部 118 页，并导出封面、公式和修复页检查。后续试讲使用此修正版，课件再编辑后沿用 Microsoft PowerPoint 打开验证。 [修正版](<../ppt/第3讲 视觉语言导航（PowerPoint 修正版）.pptx>)

## 2026-11-28 第 3 讲《视觉语言导航》元仔案例衔接版联合优化

与本机桌面版 Codex（`codex.exe exec`，会话 `01a220c5-bcf6-7b02-9e64-8192360ebaa2`、`01a220d9-45f7-7b21-863c-0b6032610ca8`、`01a220e4-51bd-7223-81e7-666c45b1b779`）联合完成《机器人认知计算》第 3 讲《视觉语言导航》PPT 的原风格优化，保留原件 [元仔案例衔接版](<../ppt/第3讲 视觉语言导航（元仔案例衔接版）.pptx>)，交付 [优化版课件](<../ppt/第3讲 视觉语言导航（PowerPoint 修正版）.pptx>)（共 118 页，严格沿用北邮模板配色、字号与母版）。

核心改动：修正 S92 NaVILA 表 IV 外部观测条件（Go2 为 LiDAR、H1 为 Height Scan）；在 S71 嵌入裁切后的归档门洞开口识别实景图并理顺像素与深度反投影步骤；将 S114 改造为 R2R / VLN-CE / 元仔取外卖返程三方对照表；S94 总览补齐 NavGPT-2；S02 重绘覆盖全课四章的可编辑总览路线图；S08/S42/S115 补齐闭环反馈箭头；S99 拆分大脑板规划与运控板执行并加双反馈回线；修复 S53 两处重叠、S17 图注贴近、S98 间距拥挤与全套 OMML 一元加减号排版；彻底清除 S104 内部编号 `S4W1`（含 XML 形状名），校准 S53–S54、S70–S77、S107–S113 的时间归属、静态复算与误差推导（9.52 cm / 9.24°）；统一全套 113 页正文右上角章节页眉、66 处脚注引用格式，消除 26 处孤字换行，并将 55 条重复参考资料去重归并为 4 组 35 条（S116–S118，分列 Anderson 2018 的 R2R 与 SPL 两篇论文）。

验证情况：全量离线结构 QA（118 页越界 0、图片变形 0、空公式 0、残留 LaTeX 0、内部编号 0、文本重叠 0、顶部孤字换行 0、缺失页眉 0、3 段内嵌 GIF 102/112/197 帧逐帧解码通过）、WPS Presentation COM 全量 118 页 1280×720 PNG 导出与 10 张总览拼图人工复检通过、Codex 只读交叉核验 6 项指标通过（修正其检出的 S104 XML 名称残余后复测零命中）。本轮仅离线课件制作，未连接或驱动机器人；3 段内嵌 GIF 的全屏放映动态流畅度留待试讲时现场确认。

## 2026-11-28 P2/P3/P5 视觉卸载 Windows GPU 与四层闭环改造

联合本机桌面版 Codex（`codex.exe exec`，第一波会话 `01a220a2-6363-7431-bfe4-06ff33cd3d78`、第二波会话 `01a220b5-2f88-7e23-abfc-2bb738cffffb`）完成五项系统改造并实机零运动联调通过：

1. **交接视觉推理卸载到 Windows RTX 4060**：新增 [t1_remote_handoff.py](../src/lumina/t1_remote_handoff.py)、[t1_windows_vision_server.py](../tools/t1_windows_vision_server.py) 和 [run_windows_vision_server.ps1](../tools/run_windows_vision_server.ps1)，扩展 [t1_handoff_observe.py](../tools/t1_handoff_observe.py) 支持 `--remote-url` 纯采图代理模式（大脑板不加载 `torch`/`mediapipe`/`cv2`），并通过 SSH 反向端口转发打通大脑板 `127.0.0.1:35117` 至本机 RTX 4060。实机联调修正了空场景观察窗口到期时最后一帧抛出 503 的边界（已收到远端帧且窗口到期时平滑返回最新 200 回执）。
2. **第一层上肢异常保护闭环**：新增 [t1_upper_protection.py](../src/lumina/t1_upper_protection.py) 与 [t1_upper_protection.json](../configs/t1_upper_protection.json)，接入 [t1_factory_tools.py](../src/lumina/t1_factory_tools.py) 轨迹循环与 [t1_upper_hold.py](../src/lumina/t1_upper_hold.py) 100 Hz 持位循环，覆盖瞬时力矩（28 Nm）、持续过载（18 Nm / 0.15 s）和跟踪卡滞（0.35 rad / 0.40 s），触发当帧停发并上报故障，重复读回同一帧不累计时长。
   - **2026-11-29 P2/P3/P5 上肢重力与负载补偿，离线通过并完成双板零运动部署 `46a5cbf47cf875dc`。** 运行 `20261129_180911_teaching_ca1c8151` 左肩实际角差 +0.08301 rad，前馈 0、实测 +1.7143 N·m。轨迹及持位积分增益分别为 40、20 N·m/(rad·s)，限速 4、2.5 N·m/s，单关节补偿限幅 ±6 N·m。0.10 s 一阶模型中，左肩抬至 2.63593 rad 后 0.31 s 验证通过，误差 0.02774 rad；额外挂载 2.5 N·m 后 1.08 s 回到容差，取走后瞬态上抬峰值 0.1014 rad、1.02 s 回到容差；硬卡滞停发，回位末帧为 0 N·m。12 个离线测试文件共 259 项通过；双板零运动部署 `46a5cbf47cf875dc`（`control-check`、`upper-peer-probe` 均 `ready`/`motion_commands_sent=false`，`site_map_boot` 自动刷新 `enabled`）并重开工作台。21:24 的[实机终态](../runs/dialogue_20261129_212401_teaching_3b79b95d/terminal.json)确认同一发布到门口并停稳，第 2 步左肩目标 2.63593 rad、实测 2.55415 rad，差 0.08178 rad，超过 0.05 rad 容差上限。末帧补偿指令 +2.638 N·m、实测 +1.714 N·m。到位和持位均未获确认，任务随即阻塞并交还原厂 WBC，未进入接袋。通用程序已接入持续持位动作的效果恢复：按本步声明的动作后证据复核，接袋前的单臂准备动作按对应前臂的实时画面验收。原始第 5 版包和同趟伸臂回执经工作台回放，未知及姿态过低时保持第 2 步，同一持位控制器继续修正；视觉通过才接袋。晚间原回执没有同步相机图，补用历史右目 RGB 的 56 帧 RTX 实际推理和一个合成低姿态样本，后续交接与导航为模拟。其他操作的自定义观测、明示重试、取消及失去持位均有回归。按随后现场授权，大脑板和运控板已部署 `f9c4a1121bc859a0`，两板 control-check 与板间 upper-peer-probe 均 ready，开机地图服务 enabled。大脑板相机代理进程读回同一发布，左右前臂观测已登记。Windows 视觉桥已刷新，工作台已重开并选回第 5 版。真实右目经板端代理和 Windows 模型返回 HTTP 200，新鲜帧上左右可承接状态均为未知。本次部署全程零运动。随后工作台[22:06 实机运行终态](../runs/dialogue_20261129_220658_teaching_f01b61f7/terminal.json)显示，第 2 步左肩目标 151.03°、实测 146.27°，同一持位期间[4 帧视觉观测](../runs/dialogue_20261129_220658_teaching_f01b61f7/board-readback/decision-004/perception-evidence.json)确认左前臂可接袋并进入第 3 步，本趟未触发不可接袋时的调整。随后[交接识别](../runs/dialogue_20261129_220658_teaching_f01b61f7/board-readback/decision-005/perception-evidence.json)末次提手与前臂边缘有 962 像素重叠，但提手未通过可见判据，没有指尖距离，挂稳证据 0 帧。该次模型服务返回 HTTP 200，任务侧回执校验失败并标为不可重试。板端运行目录只留数值，无该次相机画面可复查。程序在第 3 步阻塞，停稳并释放上肢，未返程。22:28 单独只读采样保留了 115 帧和原始模型应答：有效判定帧过期时服务返回空时间戳及全未知事实。相同原始应答在旧版本触发永久错误，新版本保留本步并重新观测。[真机应答对比](../runs/20261129_p2_p5_handoff_receipt_recovery_001/board-receipt-comparison.json) · [相机核验](../runs/20261129_p2_p5_handoff_receipt_recovery_001/live-camera.json)。实际 22:08 的原图和校验前应答未保存。第 5 版同运行持位复看已经用该趟动作及视觉数值在工作台离线验证，新有效回执及返程为模拟。[回放](../runs/20261129_p2_p5_handoff_receipt_recovery_001/workbench-replay.json)。新学和重学入口加载[项目长期经验](../configs/t1_teaching_lessons.json)，普通蓝盒巡检回放跨过采样超时和连续不确定画面，等到目标可见，用同一步骤核验。[跨任务验收](../runs/20261129_p2_p5_handoff_receipt_recovery_001/general-check.txt)。[最终回归](../runs/20261129_p2_p5_handoff_receipt_recovery_001/final-regression.txt) 210 项通过。双板已确认基础交接修复版本 b6f14b3543d7075e。最终通用版 ae9e6d79ccda6363 已加入学习经验配置与普通视觉步骤恢复，发布期间板间 SSH 失联，最终双板版本未读回。[发布状态](../runs/20261129_p2_p5_handoff_receipt_recovery_001/final-deploy-status.json)。同网恢复后先核对该发布的双板摘要与学习输入，完成部署读回后按现场指令执行带袋试验。[双板部署](../runs/20261129_p2_p5_held_pose_recovery_001/deployment.json) · [实时视觉回执](../runs/20261129_p2_p5_held_pose_recovery_001/live-vision-probe.json) · [工作台重开](../runs/20261129_p2_p5_held_pose_recovery_001/workbench-reopened.json)。[工作台与实测回执回放](../runs/20261129_p2_p5_held_pose_recovery_001/workbench-replay.json) · [视觉逐帧结果](../runs/20261129_p2_p5_held_pose_recovery_001/gpu-vision.json) · [关联回归](../runs/20261129_p2_p5_held_pose_recovery_001/regression.txt)。[实测回执](../runs/dialogue_20261129_180911_teaching_ca1c8151/dialogue-progress.json) · [补偿器](../src/lumina/t1_upper_compensation.py) · [回归测试](../tests/test_t1_upper_compensation.py)
3. **第二层学习契约固化**：[teaching_session.py](../src/lumina/teaching_session.py)、[t1_teaching_program.py](../src/lumina/t1_teaching_program.py) 与 [learning-rules.md](../skills/robot-teaching-learning/references/learning-rules.md) 正式支持并规范步骤级 `recovery_prompt` 和 `after_action.max_retries`（0–3），确保后续新示教默认学出带恢复引导与有界重试的闭环程序。
4. **第三层任务级主动恢复与防串任务断点续跑**：新增 [t1_task_checkpoint.py](../src/lumina/t1_task_checkpoint.py) 并接入 [t1_visual_runtime.py](../src/lumina/t1_visual_runtime.py) 与 [t1_agent.py](../tools/t1_agent.py)。交接持续未知每 20 秒主动语音引导（每步最多 3 次，播报失败不中断持位）；操作后 `mismatch` 按配额停稳重派；每步确认后写单运行目录 `checkpoint.json`，全新启动永远从第 1 步开始，仅显式 `--resume-run` 且通过 `boot_id`、任务会话/版本、非终态、30 分钟时效、路线绑定及当前持位/定位校验后才允许续跑。
5. **第四层跨次运行失败样本回流闭环**：新增 [t1_failure_feedback.py](../src/lumina/t1_failure_feedback.py) 并接入 `t1_agent.py relearn --failure-run`，自动提取失败步骤的现场回执和 `failure-*` 图像（与示教 `Fxx` 帧隔离）并校验原示教一致性，直接送入重学流程生成修正版任务。

离线验证：全量 `python -m pytest` 回归 **980 passed, 3 skipped**（+ 本轮远端窗口收尾专项补测 32 passed，总计 981 项通过，3 项主动倾听因 Anaconda PyTorch CUDA DLL 加载失败跳过），`python tools/verify_project.py` 通过，`configs/t1_agent_files.json` 共 71 项文件与传递依赖完整。RTX 4060 离线 10 Hz 接袋回放直连 **3.80 秒**、SSH 桥接 **3.89–3.91 秒**确认挂稳与松手。

真机零运动部署与端到端实测：双板部署发布版本 `a2f27136e77bc82e`，大脑板与运控板 `control-check` 及 `upper-peer-probe` 均返回 `ready`、`motion_commands_sent=false`。大脑板 `start-observer.sh` 已切换至轻量代理模式（原本地 CUDA 脚本保留为 `start-observer.sh.local-cuda.bak`），本机 RTX 4060 推理与反向桥接服务已启动。实机端到端 `/observe` 请求 `bag_transferred`（大脑板实时右目 → 轻量代理 → SSH 隧道 → Windows RTX 4060 → 回传大脑板）返回 **HTTP 200**（`ELAPSED_S=18.01`，`capture_ns=1795846617375138890`，18 秒内完成 **46 次** GroundingDINO 定位更新，较板端本地 14 次提升 3.3 倍）。大脑板观测进程 RSS 降至 **74.7 MB**，整板可用内存由 529 MiB 提升至 **1988–2027 MiB**（净释放约 1.46 GB），Swap 降至 771 MiB。已通过大脑板原生 `remember()` 将 11-27 自主「取外卖」候选（`20261127_002100_teaching_e347a11f`）注册为「取外卖」**第 5 版**（保留第 4 版），大脑板独立进程 `recall` 与 `task.zip` SHA-256（`9975fd0886da3099...`）均已核对一致，本机工作台默认载入已切换至第 5 版（原 v4 选择备份于 `workbench-restore.v4.bak.json`）。本轮零运动指令；真机带载上肢保护阈值标定、实际挂袋/取袋端到端执行与断点实机续跑仍待现场站立定位后按授权验收。

## 2026-11-28 P2/P3/P5 示教程序执行缺陷修复与双板同步

联合本机桌面版 Codex（`codex.exe exec`，会话 `01a2207d-c245-72a3-98fb-c23bc67f8381`）修复示教程序编译与运行链路中的 4 项代码缺陷并同步双板：

1. **可调站位接 `learned_action` 中断**：[t1_visual_runtime.py](../src/lumina/t1_visual_runtime.py) 改用 `anchor_id` 匹配最终停靠锚点，避免 `adaptive` 站位（带随机后缀 `id`、偏移或预检路径）因字典全等比较失败而丢失 `block_arrival` 导致后续动作块 `blocked`。
2. **动作块拓扑限制**：[teaching_session.py](../src/lumina/teaching_session.py)、[t1_teaching_program.py](../src/lumina/t1_teaching_program.py) 与 [t1_visual_runtime.py](../src/lumina/t1_visual_runtime.py) 放宽 `verified_map_stop` 以支持同站位跨播报/交互/连续动作块复用到达回执，并新增 `trigger="stationary"` 支持首步或无前置导航的停稳动作块，继续限定 `ARRIVAL_SKILL_TOOLS` 上肢白名单。
3. **PyRUA 布尔表达式与学习纠错**：[t1_pyrua_office_program.py](../src/lumina/t1_pyrua_office_program.py) 安全支持 `and`/`or` 短路求值；[teaching_session.py](../src/lumina/teaching_session.py) 将学习解析纠错重试上限从 1 次增至 2 次。
4. **交接永久配置故障不再原地死等**：[t1_program_perception.py](../src/lumina/t1_program_perception.py) 新增 `permanent_observation_error`，[t1_visual_runtime.py](../src/lumina/t1_visual_runtime.py) 在遇到未登记模型或无效配置时立即 `blocked` 并停稳收尾，保留正常 `unknown`/`mismatch`、临时网络错误和局部代价图受阻时的原地持位等待。

离线验证：定向 10 个测试套件 **293 passed**；全量 `python -m pytest` 回归 **896 passed, 3 skipped**（3 项主动倾听因本机 Anaconda PyTorch CUDA DLL 加载失败跳过），`python tools/verify_project.py` 通过。

真机零运动同步与只读核验：经固定局域网名 `yuanzai-motion.local`（`192.168.5.57`）连通双板，使用 `python -X utf8 tools/t1_agent_remote.py deploy --control` 部署发布版本 `f907cd2fc1144db6`，大脑板与运控板 `control-check` 及 `upper-peer-probe` 均返回 `ready`、`motion_commands_sent=false`。同步将大脑板 `start-observer.sh` 升级指向 `f907cd2fc1144db6`、在 `perception-models.json` 补齐 `bag_transferred` 事实并重启 `lumina-efficienttam-observe.service`；实机只读 `/observe` 探针请求 `bag_transferred` 返回 **HTTP 200**（耗时 18.08 秒，14 次实时 GroundingDINO 更新，`capture_ns=1795842699718432222`，空场景返回 `null`），服务 `active` 无 OOM，整板剩余可用内存约 529 MiB。当前大脑板 `lumina-site-map.service`（仍指向旧版 `380ae94b9e89ab7d`）停在 `waiting_for_odom` 等待操作者通过原厂 App 让元仔站立。本轮未发任何运动、建图或加载指令；真实站立定位、开机服务更新、带载过门、托袋承载及交付识别仍待现场授权真机验收。

## 2026-11-28 P0 文档历史归档、tools 目录分层与核心大文件拆分

完成第三批结构整理。将 `docs/STATUS.md` 中 2026-11-05 至 2026-11-22 的 1038 行历史记录归档至 `docs/history/STATUS_ARCHIVE_20261105_20261122.md`（主文件从 475 KB 缩减至约 119 KB），并同步更新 6 处跨文档锚点链接；将 `docs/PROJECT_PLAN.md` 第 1、6 节中 2026-11-22 及之前的 303 行历史变更归档至 `docs/history/PROJECT_PLAN_CHANGELOG_20261110_20261122.md`（主文件从 114 KB 缩减至约 42 KB），保留核心计划结构不变。将 `tools/` 下 40 个非 T1 主线脚本按主题移入 `tools/q1_dance/`（19 个）、`tools/sim_nav/`（10 个）和 `tools/benchmarks/`（11 个），同步修正 11 个脚本的 `parents[1]` 路径与文档引用，移除 `tools/benchmarks/benchmark_t1_elevator_sim.py` 和 `tools/simulate_t1_door_proposals.py` 中的硬编码 `D:/anaconda3` 路径，并新增 `tools/README.md` 目录索引。将 `tools/t1_map_workbench.py` 中的 SSH 连接、流式预览与图层辅助抽离为 `tools/t1_map_connection.py`（350 行），将 `src/lumina/t1_visual_runtime.py` 中的 ROS2 传感器与运控接口层抽离为 `src/lumina/t1_robot_interface.py`（548 行），保留原模块重新导出，并将 `src/lumina/t1_robot_interface.py` 同步加入 `configs/t1_agent_files.json`（共 66 项）。

本地离线验证：全量 `python -m pytest` 回归 **882 passed, 3 skipped**（3 项因本机 Anaconda PyTorch CUDA DLL 加载失败跳过），兼容旧命令 `python -m pytest -o "pythonpath=src tools" tests/test_office_pyrua_audit.py` 通过（4 passed），`python tools/verify_project.py` 通过，220 个 Python 文件 AST 语法检查通过，`configs/t1_agent_files.json` 66 项文件与传递依赖完整，Markdown 断链与源码本机路径硬编码均为 0。本轮仅离线结构整理，未连接、部署或驱动元仔；后续向元仔部署时将随新发布清单自动同步 `src/lumina/t1_robot_interface.py` 并按现场授权核验。

## 2026-11-28 P0 项目工程配置、编码与临时残留整理

新增 `pyproject.toml` 声明 pytest 的 `pythonpath = ["src", "tools"]` 与 `testpaths = ["tests"]`，修复 `README.md` 原测试命令在 pytest 7.4.4 下因缺少 ini 配置文件触发 `AssertionError` 的问题；补全 `.gitignore`（增加 `.pytest_cache/`、`.pytest-*/`、`/tmp/`、`/ppt/`、`/启元T1_仿真Demo.zip`）。移除 `tools/prepare_reference_assets.py` 中硬编码的本机论文路径，改为支持 `--paper` / `LUMINA_BUMBLE_PAPER_PDF` 并在已有归档存在时校验复用。补齐 `src/lumina/` 与 `tools/` 中 7 处文本/JSON 读写的 `encoding="utf-8"`。整理 `docs/TEACHING_WORKBENCH.md` 开头过时的 2026-11-12/13 状态说明（保留至文末历史归档），并修复 `docs/HANDOFF_CONTROL.md`、`docs/STATUS.md` 及 `docs/history/` 共 8 处失效或本机绝对路径链接。清理根目录 4 个 `.pytest-boot-*` 与 `tmp/` 下 241 个 `pytest-*` / `map-picker-*` 测试残留目录，释放约 4.83 GB，`tmp/` 其余 67 项保留未动。

本地离线验证：不设 `PYTHONPATH` 直接运行 `python -m pytest` 全量回归 **882 passed, 3 skipped**（3 项主动倾听因本机 Anaconda PyTorch CUDA DLL 加载失败跳过），兼容旧命令 `python -m pytest -o "pythonpath=src tools" tests/test_windows_first_run.py` 通过（7 passed），`python tools/verify_project.py` 通过，Markdown 失效/绝对路径链接和源码本机路径硬编码均为 0。本轮仅离线工程整理，未连接、部署或驱动元仔。后续可选事项为 `docs/STATUS.md` / `docs/PROJECT_PLAN.md` 早期记录归档与 `tools/` 目录结构整理，真机发布和现场验证仍沿用既有授权流程。

## 2026-11-27 私有 GitHub 同步与新机回拉验收

新 Windows 兼容修复和「元仔示教交接」已推送到私有 GitHub main 的 f8e83d1。提交含 23 个允许的源码、依赖、文档和测试文件。示教操作指南已按地图定位、录制、学习、版本召回和运行回执更新。 [远端提交](https://github.com/1lumiao/lumina-t1-pro-project/commit/f8e83d12c0b53bf1c2ccfcc6e15664574c5de440) · [示教交接](TEACHING_HANDOFF.md)

提交前远端基线上的 83 项专项通过。从 GitHub 重新克隆同一提交，按新机步骤安装 Python 3.13 依赖并运行 pip check。原示教与地图入口都检测到真实 Tk 窗口，并正常关闭。下一项由接收人在自己的账号验证 Codex 真实投递和现场接入。 [发布和回拉证据](../runs/20261127_windows_github_sync_001/evidence.md)

## 2026-11-27 新 Windows 设备可用性检查

用含中文、空格和单引号的干净源码副本按新机文档建立 Python 3.13 环境。补工作台和主动倾听的独立依赖清单，修复 Tcl/Tk 路径、首次任务缺目录、Codex 票据写死维护机路径、文件侧栏搜索框影响对话识别，以及默认只读采集依赖历史 ZIP。主动倾听启动器支持各设备的 Python 和 FFmpeg 路径。

实际打开示教、地图和离线示教窗口。隔离票据经真实 PowerShell 返回绑定回执，现有桌面打开侧栏时只读识别唯一 Codex 对话。无凭据的只读计划报告配置缺项。在干净副本 363 项逻辑测试和 6 项独立 Tk 用例通过，48 项随归档或可选条件跳过。带本机归档的示教专项 44 项通过。原机 CUDA 主动倾听回放识别两条已知口令，固定方向离线转写并保存。 [检查与证据](../runs/20261127_new_windows_001/evidence.md) · [新机安装](TEACHING_WORKBENCH.md#新-windows-电脑首次使用)

当前修复保存在本地工作区。私有 GitHub 连接器返回 404，Git HTTPS 连接被重置。下一项由接收端核验私有仓库权限、真实 Codex 投递和首次连接，再按现场授权查原厂地图导入和示教。

## 2026-11-27 P2/P3/P5 取外卖新版全程演示交接

用户要看同一次运行的全程演示，以便亲自核对效果。从正常工作台选择本次重学修订的「取外卖」程序、点「运行测试」开始。连续展示前往地图 3 的 F08 门外、停稳伸左臂、递袋人松手及自动确认挂稳、通道受阻超过旧时限仍持位、通道让开后原导航只派发一次返程、带袋到 F14 工位停稳、自动确认接收人确实取袋、其后解除持位和任务终态。运行期人工确认 0 次、Codex 接手 0 次。保留真实的等待和实际观察时刻。优先提供同一次完整运行的场景画面和工作台回执，有条件时包括外部和机器人视角。上一轮的局部时间轴只用于定位回归证据。

当前成果属于本地软件回放。相同任务包经正常工作台/板端执行链使用模拟硬件回执走完五步。定时对照用同一任务包和同样的 12 秒阻挡，隔离进程恢复旧超时收尾时约 10 秒松臂，新逻辑等清障后持位派发返程。另覆盖约 36 秒未知交付后阳性、等路中主动取消，以及 250 项相关本地回归。当前真机局域网名称解析失败，发布候选 `5fe924f474a0b851` 未部署，工作台真机选择仍是旧版。真实托袋、相机取袋识别和原厂运控尚待验证。 [本次任务包与版本](../runs/20261127_p2_p3_p5_autonomous_program_001/candidate-readback.json) · [正常入口五步回放](../runs/20261127_p2_p5_handoff_wait_001/candidate-workbench-replay.json) · [定时对照](../runs/20261127_p2_p5_handoff_timed_replay_001/summary.json) · [连通性证据](../runs/20261127_p2_p5_handoff_wait_001/board-connection.json)

本轮用候选 5fe924f474a0b851 和同一重学任务包，从本机工作台点击「运行测试」录制软件运行 20261127_014016_teaching_d5d5ac29。录像 48.58 秒，保留地图 3 的 F04 起点、F08 门外、F14 工位和工作台实录。F08 挂稳后受阻 12.011 秒且持续持位，净空后只派发一次返程。工位收到模拟接收人带袋离臂的回执后才解除持位，工作台显示五步完成和停稳，期间人工确认和 Codex 接手均为 0。复用项目足迹规划和净空判定，底盘、关节、相机事实与交接画面由软件模拟。 [完整录像](../runs/20261127_p2_p3_p5_takeout_full_demo_001/capture-9f16839e/full-run.mp4) · [同趟回执与时间](../runs/20261127_p2_p3_p5_takeout_full_demo_001/evidence.md)

Isaac 72 号主机的 SSH 连接超时，现有 Scene-N1 独立试跑入口尚未接入新版的地图 3 站位与设备接口。待主机可访问后，先补工作台到仿真的定位、导航、上肢、观测和代价图接口，再核验接触、承载、带袋过道与相机取袋判定。真机环节遵循现场授权。 [Isaac 检查](../runs/20261127_p2_p3_p5_takeout_full_demo_001/isaac-check.json) · [已有 Isaac 回放](../runs/20261124_p1_p2_p3_p5_pyrua_office_001/evidence.md)

## 2026-11-27 P2/P5 交接观测超时后的原地持位与自动恢复

自动示教程序将交接观测超时、证据未知或尚未满足留在同一运行、同一步，保持既有上肢持位并继续观察。挂稳和松手确认后，程序持续读取当次局部代价图。在通道仍被挡、没有新鲜代价图或尚未停稳时不派发返程。通道让开后续用现有导航，保留已确认的接袋，无需重派伸臂或重新确认松手。交付时相机准备或取袋证据未通过仍持位，核验实际转移后正常解除。工作台报告自动等待，不产生人工或 Codex 决策票据。显式取消、倒地和运控实际持位故障沿原停机回执。 [同包回放](../runs/20261127_p2_p5_handoff_wait_001/candidate-workbench-replay.json)

原 00:08 示教派生的取外卖候选用修改后的正常工作台执行入口模拟完成。缺视觉结果多轮后恢复、交付准备延迟、通道超过原时限后通行及等路中取消均纳入回归，250 项通过。65 个文件发布候选 `5fe924f474a0b851` 已做本地哈希与语法核对。本机连接仍因元仔局域网名称解析失败，尚未部署或切换工作台真机版本。恢复设备互访后，按下节发布并核对观测服务、局部代价图和工作台选择，再由操作者发起真机测试。 [回归](../runs/20261127_p2_p5_handoff_wait_001/regression.txt) · [发布候选](../runs/20261127_p2_p5_handoff_wait_001/release-preview.json) · [连接结果](../runs/20261127_p2_p5_handoff_wait_001/board-connection.json)

同一任务包从正常工作台执行链完成真实耗时的离线对照，设备反馈为模拟。通道实际挡住 12.002 秒。隔离进程恢复旧超时收尾后约 10.004 秒解除持位，测试检查到第 3 步终止及无返程。当前代码约 12.035 秒才派发返程，派发时仍持位。工位两轮各等待 18 秒并返回未知，随后约 36.011 秒收到取袋阳性反馈，36.021 秒完成解除持位。阻挡中主动取消未派发返程。三趟当前程序均无人工确认或 Codex 决策，30 项持位和回放回归通过。带袋接触、相机实际识别及长期运控效果仍待真机验证。 [时间汇总](../runs/20261127_p2_p5_handoff_timed_replay_001/summary.json) · [旧超时对照](../runs/20261127_p2_p5_handoff_timed_replay_001/old-timeout-control.json) · [相关回归](../runs/20261127_p2_p5_handoff_timed_replay_001/regression.txt)

## 2026-11-27 P2/P3/P5 通用示教程序执行和交接自动判断

按用户要求修复所有示教任务共用的保存、工作台选择和执行流程。完整程序沿原工作台执行。后段缺证据时保存整份草案，并只将已经能独立执行、不会停在未完成持位或交接中的前序步骤保存为可测试程序。工作台在启动前显示边界。板端跑完这些步骤后记录停稳和后续缺项，默认召回仍指向完整版本。学习提示只显示事实缺口，自动程序通过现场回执推进。

接袋沿用板载视觉的松手和持续承载核验。返程前的近段净空读原厂同图实时局部代价图，支持在同一停稳、持位步骤中等人员离开，再交由已有导航从当前位置执行。工位交付复用同一板载相机，先看到袋在前臂上，再核对接收者抓住并带袋离开，遮挡或疑似掉落保留未知。到站后先取得相机准备证据再播报取袋。执行期间无人工确认或 Codex 分支。学习、工作台与相关感知和导航共 288 项本地回归通过。 [回归](../runs/20261127_p2_p3_p5_autonomous_program_001/regression.txt)

基于实际 00:08 重学答复和它对应的同图原始记录生成新的取外卖候选，保留 F08、F14 和原左臂动作，两个交接步骤改用上述观测。F08–F11 仅为局部净空核验，F11 未加入导航目标。独立召回与任务包读回通过。同一任务包经正常工作台和板端执行入口模拟走完五步，Codex 和人工确认均 0 次。两次尝试均无法解析元仔的局域网名称，未向元仔发布候选或启动任务，工作台现有真机测试入口尚未切换。恢复同网后先发布并读回观察服务、局部代价图已知空间及新登记，再保存并选择候选。真机运动由操作者点「运行测试」发起。 [原重学终态](../runs/dialogue_20261127_000835_teaching_ec16cebf/terminal.json) · [候选程序及召回](../runs/20261127_p2_p3_p5_autonomous_program_001/candidate-readback.json) · [同包回放](../runs/20261127_p2_p3_p5_autonomous_program_001/candidate-workbench-replay.json) · [连接结果](../runs/20261127_p2_p3_p5_autonomous_program_001/board-final-connection.json)

## 2026-11-26 P1 原厂地图位姿数值越界与同图恢复

随后核对示教「运行测试」前，板端在同一开机内返回 `kLoc:kTracking` 和新鲜地图 TF。正常地图工作台连续读到地图 3 的三笔 `localized` 回执，位置约 (-1.21, -0.08) m，朝向约 0.93 rad。现场位置及朝向由操作者核对。本次只读，未发任务。 [工作台跟踪回执](../runs/20261126_p1_factory_tf_outlier_001/later-same-map-tracking.json)

按用户授权执行免重启恢复。同一开机中先确认机身静止并结束异常定位，原厂受理地图 3 重新定位。越界 TF 停止实时发布。由于原厂导航无状态回执，按原厂入口单独恢复导航模块，退出启动低功耗并获得 `Navigation initialized`。导航恢复后重启同图定位一次。最终原厂导航为 IDLE，同图 SLAM 仍为 `kLoc:kInitializing`。5 秒收到 226 帧公开 `/odom`、0 帧 `/loc_pose`，原厂日志记到全局视觉匹配零内点和 SLAM 内部 `no leg odom`，仍无新鲜地图变换。未重启元仔，未发运动指令。保留同图定位会话，后续需核对原厂 SLAM 对里程计输入的使用及同图视觉匹配。 [原厂恢复回执](../runs/20261126_p1_factory_tf_outlier_001/execute-no-reboot-after-wake.json) · [末次只读回执](../runs/20261126_p1_factory_tf_outlier_001/final-no-reboot-readback.json)

用户询问能否免整机重启。再次只读核对，同一开机内原厂导航启动进程及地图加载、定位停止和启动服务均可见，机身反馈静止，地图 ID 为 3，SLAM 仍报跟踪且 `map→odom` 偏移仍约 3.14 亿米。本次未收到导航状态话题。可先通过原厂接口结束这次错误定位，再启动同图定位。如导航状态仍未恢复，再处理原厂导航模块。现场恢复操作尚未执行。 [免重启核对](../runs/20261126_p1_factory_tf_outlier_001/no-reboot-readonly.json)

工作台显示地图 3「原厂定位 TF 超出导航栅格索引范围」。同次日志先记录跟踪恢复和原厂定位与 TF 不一致，随后板端 `map→odom` 报出约 3.14 亿米的平面偏移，同次 `odom→base_link` 约 1 米，原厂 SLAM 仍报 `kLoc:kTracking`。地图 3 的原厂导航栅格为 305×349 格、0.05 m/格。导航日志最后有代价图越界，随后只读核对无导航状态和进程。原厂 SLAM 日志在异常前后记录 PnP 重定位和缺少可用腿部里程计；崩溃信号和数值异常内部原因未确认。

「加载并定位」及板端开机恢复会识别仍在跟踪却收到新鲜越界 TF 的同图异常，复用原厂停定位、等待结束、再启动同一张图。继续拒绝异常位姿，地图边界外可表示的有效位姿沿用。258 项本地回归通过。大脑板 `380ae94b9e89ab7d` 的 65 个文件通过哈希校验，现有开机服务指向新版且安装期间未运行，工作台已从地图导航入口重开。未发地图加载、建图或运动请求，也未重启元仔。现场先由操作者恢复已退出的原厂导航进程，再从开机恢复或「加载并定位」核对地图 3 和实时蓝箭头。 [板端 TF 与原厂地图](../runs/20261126_p1_factory_tf_outlier_001/board-readonly.json) · [原厂导航进程与日志](../runs/20261126_p1_factory_tf_outlier_001/navigation-process.json) · [部署](../runs/20261126_p1_factory_tf_outlier_001/deployment.json) · [本地回归](../runs/20261126_p1_factory_tf_outlier_001/regression.txt)

## 2026-11-26 P1 板端开机定位闭环

用户要求脱离电脑完成开机定位，工作台重连后查看进度与结果。原厂受理地图及定位后，大脑板原开机服务即退出，只留下启动定位回执。现由同一个板端服务等本图原厂跟踪和回执后的新鲜同帧位姿，并核验绑定底图，持久记录定位中、跟踪成功或失败原因。等待跟踪期间释放地图与运动锁。电脑继续在「地图导航 → 连接元仔」读回本次开机结果和实时位姿。

255 项本地地图与导航回归通过，最终工作台显示分支 6 项专项通过。大脑板发布 `90c68866f8ac013b`，65 个文件通过哈希读回。两个开机服务指向新版，已确认更新期间未重新执行，开机地图仍选 3。已正常重开本机示教工作台并打开「地图导航」。本次实际开机仍为旧流程，未重启元仔、未发加载、建图或运动请求。下一次由操作者发起开机，电脑可在元仔定位后再连接，核对新开机编号、板端跟踪结果和实时蓝箭头。 [发布](../runs/20261126_p1_board_boot_tracking_001/deployment.json) · [本地回归](../runs/20261126_p1_board_boot_tracking_001/regression.txt) · [工作台重开](../runs/20261126_p1_board_boot_tracking_001/workbench-reopen.json)

## 2026-11-26 P1 开机定位耗时只读诊断

同一开机的板端日志显示，第 48 秒启动相机检查，等待 25 秒未拿到同帧后重启原厂相机和感知，第 109 秒得到有效 RGB-D。第 114 到 214 秒等待符合要求的原厂里程计，首次启动定位被原厂拒绝，重试在第 225 秒返回 `localizing`。开机服务仍固定在 `559267eab94cadbb`。后续板端采样双目与里程计已有新数据，SLAM 仍为 `kLoc:kInitializing`，原厂导航报告 `missing map tf`。工作台换网另有名称解析失败和恢复连接的记录，属于电脑到元仔的连接延迟。这轮只读，未改开机服务或触发机器人动作。下一项按原厂日志查同图跟踪初始化，并在下次开机分别核对相机、里程计和首次跟踪时间。 [启动日志](../runs/20261126_p1_boot_localization_latency_001/board-timing.json) · [当前原厂状态](../runs/20261126_p1_boot_localization_latency_001/live-state.json)

## 2026-11-26 P1 新建地图复用实时原厂代价图

用户指出新建期间选全局代价图仍显示黑白扫描。原实现把建图帧固定到工作台地图图层。现沿正常「地图导航 → 新建地图」入口复用持续更新的原厂代价图读回、颜色和投影。「全局代价图」「局部代价图」读取已应用本次扫描底图的原厂回执，收到后叠加显示。等待时扫描底图与实时局部障碍继续显示，不使用上次地图的代价图或修正。原厂建图、保存及已保存地图的持续更新流程照常使用。

本地 252 项通过，覆盖旧底图、同时间不同内容、代价图回执未绑定和正确叠加。大脑板发布 `63cf75f9fe7632e9`，65 个文件哈希一致。正常预览入口读回原厂已取消旧会话。该会话取消后两张原厂代价图读回为空，局部障碍层仍有 103 个占用格。未派发建图、切图或运动。活动会话的同图代价图及 `map → imu` 到机身位姿仍待用户发起新建后核验。 [板端采样](../runs/20261126_p1_mapping_layers_001/board-readonly.json) · [部署](../runs/20261126_p1_mapping_layers_001/deployment.json) · [本地回归](../runs/20261126_p1_mapping_layers_001/regression.txt)

## 2026-11-26 P1 手动加载已保存地图时缺少 map TF

地图导航中对地图 3 的「加载并定位」报 `Initialization failed: missing map tf`。板端只读复核原厂状态为 `NAVI_STATE_INIT_FAIL`。此前加载入口在调用 `MMStartLocalization` 前要求原厂导航就绪，定位尚未启动时缺少 map TF 会卡住这次操作。现在加载及恢复入口接收这一条初始化状态后继续请求原厂定位，仍检查地图身份，拒绝正在导航及其他初始化故障。工作台继续用实际跟踪回执和同帧 TF 显示实时位姿。

本地地图与示教导航回归 250 项通过。大脑板发布版本 `a1a852d244f9e158` 全部 65 个文件哈希读回一致，从新版入口读回 `connected`，板端模块导入成功。未修改开机服务，未发加载、建图或运动请求。下一步由操作者重开工作台，选原地图点「加载并定位」，核对「原厂跟踪中」和实际位置、朝向一致的蓝箭头。 [板端回执](../runs/20261126_p1_map_nav_init_deploy_001/deployment.json) · [回归结果](../runs/20261126_p1_map_nav_init_deploy_001/regression.txt)

## 2026-11-26 P1 地图 3 当前定位只读诊断

工作台选中地图 3 版本 `1f3fc98d`，板端这次开机的加载记录与原厂当前地图 ID 也为 3。连续两次读回均等待本次底图与加载状态对齐，原厂 SLAM 为 `kDefault`，有实时 `odom→base_link`，未观测到地图坐标到里程计的 TF。六秒采样双目各 68 帧、里程计 308 帧，最新原厂建图回执为已取消。地图 3 的 19 个文件属于同一个原厂目录，包括二维图、关键帧、特征、点云和索引。此次只读，未发切图、建图或运动命令。下一项由操作者在地图导航选择地图 3 点「加载并定位」，核对 `kLoc:kTracking` 和实时蓝箭头。 [板端只读回执](../runs/20261126_p1_current_localization_readonly_001/readback.json)

## 2026-11-26 P1 建图合并到地图导航

用户要求提前发布后自己重开工作台现场新建。已沿共用发布入口向大脑板上传当前工作台会选择的版本 `d99338f991d3e400`，65 个文件哈希读回一致，`site-map status` 返回 `connected`。本次发出建图和运动请求均为 0，实际建图由用户验收。 [部署回执](../runs/20261126_p1_map_navigation_deploy_001/deployment.json)

示教工作台仅保留「地图导航」作为地图入口。顶部有新建、保存和结束，导入、定位备份、相机恢复和地图设置在「地图管理」。重开和连接只读地图状态，不接续旧建图预览或派发建图请求。手动点「新建地图」时先核对已有会话，终态已取消或失败就清理本机待办并打开新建表单。原厂已受理但开始回执丢失时，可从同一会话的原厂状态登记开始结果。工作台现有地图库沿用。295 项相关回归通过。本轮未连接元仔、未发建图或运动请求。下一步由使用者重开示教工作台，从地图导航点连接、新建并现场验收。 [入口与操作](T1_MAP_WORKBENCH.md) · [本机回归](../runs/20261126_p1_map_navigation_merge_001/regression.txt)

## 2026-11-26 P1 工作台使用固定局域网名称

用户选定固定主机名，要求电脑和元仔一起换到允许设备互访和 mDNS 的局域网后，运控板 IP 改变时工作台能自动重连。运控板使用已有 Avahi，在 DHCP 的 `wlan0` 上发布 `yuanzai-motion.local`。专用服务在运行且已设为开机自启。配置工具通过旧地址部署，确认新名称通过原 SSH 主机指纹后才切换 Windows 目标。 [计划](PROJECT_PLAN.md#6-数据与变更) · [配置入口](../tools/ssh_readonly.py)

用户实际切换了电脑与元仔的局域网。运控板 `wlan0` 从 `192.168.5.57` 变为 `192.168.43.16`。首次连接的 IPv6 路径超时，同一板卡的新 IPv4 通过原 SSH 指纹。修正专用 Avahi 配置，只发布已验证的 Wi-Fi IPv4。使用已安装板端版本 `56501b9fd74b4048`，现有地图工作台连接新地址并读到同一大脑板。关闭验证窗口的 SSH 会话后，原工作台轮询在 6.859 秒内自动恢复为「已连接元仔」，私有配置始终使用固定名称。运动及建图指令各零次。 [新网络验证](../runs/20261126_p1_motion_mdns_001/after-network-switch.json) · [工作台连接记录](../runs/20261126_p1_motion_mdns_001/after-network-switch-link.jsonl)

SSH 与地图工作台专项 113 项通过。全量回归 828 项通过、10 项跳过。主动倾听的 `test_stop_and_close_do_not_request_release_twice` 在本机 Tk 初始化时因找不到 `scrlbar.tcl` 失败，单独复跑通过。只读确认机器人自带热点接口 `p2p0` 为 AP，地址为 `192.168.88.88`，SSH 监听所有 IPv4 接口。热点入网和端到端 SSH 仍待另一轮现场验证。 [连接说明](WINDOWS_SSH.md#运控板固定局域网名称)

## 2026-11-26 P1 建图预览 ROS Humble 回调修复

新截图确认当前板端 Humble 调用 `/tf` 订阅回调时只传消息，工作台建图预览要求同时传 `MessageInfo`，收到 TF 后预览进程以 `TypeError` 退出。现兼容两种回调形式，标识不明的 TF 仍须通过单原厂发布者核验。界面只显示断流错误末行，完整堆栈留在 `link.jsonl`。回归先重现错误，再核对收到 TF 后同会话仍返回首张原厂栅格，两种回调形式及共 172 项专项通过。 [地图工作台说明](T1_MAP_WORKBENCH.md#开机后建图无画面)

按用户授权已通过工作台共用发布入口将 `56501b9fd74b4048` 部署到大脑板，64 个文件哈希读回一致，`site-map status` 返回 `connected`。从该发布目录创建实际 ROS 预览订阅，5 秒拿到原厂栅格和最近会话已取消的终态，当时未收到 TF。运动和建图请求各零次。由用户重开工作台清理已取消会话后新建，继续验收本次会话的首张有效栅格。 [大脑板部署与只读回执](../runs/20261126_p1_map_tf_deploy_001/deployment.json)

## 2026-11-26 P1 建图空画布与换机地图导入

学弟已连接且元仔站立，工作台截图显示保存期间画布仍等原厂扫描。现有截图缺少本次原厂栅格和保存终态，尚无法确定现场无图的原因。空画布现显示同次接收状态和缺帧提示，后台读回可在排队保存时保留，恢复相机入口移到窗口底部，保存界面显示原厂受理及等待地图列表阶段。地图列表与定位备份按电脑保存，新电脑连接同一台元仔可导入原厂当前图。170 项本机地图、示教建图、工作台与 SSH 回归通过。现场下一步导入已有原厂图，若需要新建则从新版界面核对首张有效栅格和保存终态。 [地图导入与排查](T1_MAP_WORKBENCH.md)

## 2026-11-26 P1 新电脑地图工作台连接

Git 下载版启动地图工作台时，旧代码先打开未入库的 `20261106_p1_firstlink_004` 采集回执，导致连接在 SSH 前失败。现行工作台和示教入口读取当前 Windows 用户的板卡私有配置，按设置直连或走运控板中转，并在 SSH 认证前核对已核验的主机指纹。未设置连接方式的旧工作区仍能沿历史配置接续。新电脑从 PowerShell 首次录入密码后可直接使用工作台。没有历史运行和私有目录的干净副本专项 87 项通过，本机地图和 SSH 回归 283 项通过。现场下一步由使用者更新后完成连接和建图。 [首次配置步骤](WINDOWS_SSH.md#新电脑首次录入)

## 2026-11-26 示教程序 GitHub 同步与交接

私有 GitHub `main` 已同步示教工作台、PyRUA、已有导航复用、板端实时交接观测、配置和学习规则，代码提交 `8250aae03b8c1239bd1bd10f5be8da0ffe64dd39`。新克隆专项 371 项通过，52 项依赖本机归档而跳过，原工作区带归档的学习、路线与回放专项 70 项通过。交接优先用新录制验证学习、独立召回、现场交接和执行期间 Codex 0 次。 [代码提交](https://github.com/1lumiao/lumina-t1-pro-project/commit/8250aae03b8c1239bd1bd10f5be8da0ffe64dd39)

## 2026-11-26 P2/P5 GroundingDINO 峰值内存与实机观测

元仔大脑板已部署并启用 `efficienttam-s-handoff`，双板源码 `cb7084c491cfba5d`。保留既有 GroundingDINO Swin-B 权重及交接事实判据，沿用 480 短边，跳过随机初始化和重复读取 BERT 权重，缓存五个固定提示词的编码，分块处理注意力，改用 CUDA FP16。相同五张实拍画面的 Windows CUDA 分配峰值从 1287.9 MiB 降至 427.3 MiB，八项检测的标签一致，框坐标最大差 0.030 像素。 [同图与板端发布证据](../runs/20261126_p2_p5_handoff_memory_001/evidence.md)

大脑板同一服务进程连续通过四笔独立的实时右目回执，再登记给工作台并用 PyRUA 的板端观测入口复核一笔。每笔有当次实际完成的 1 至 2 次定位，回执画面距返回 174 至 303 ms，静止场景请求约 18 秒。服务 OOM 为零，整板最低剩余 672 MiB 可用，服务继续运行。当前两项交接事实均为未知。无运动指令。下一项由用户从工作台发起新示教和现场任务，核对实际松手、挂稳及后续行为。 [实机摘要](../runs/20261126_p2_p5_handoff_memory_001/verification-summary.json) · [登记与服务读回](../runs/20261126_p2_p5_handoff_memory_001/board-final-readback.json)

## 2026-11-26 P2/P5 EfficientTAM-S 板端实时观测

用户要求将模型接进元仔大脑板，授权部署，由用户发起新实拍和真机测试。新增观察服务订阅原厂右目，按同一板端时钟发布递袋手离开与短时独立承载。板端 PyRUA 直接消费 `/observe` 回执。实拍原片的本地回放用工作台入口学成并独立召回检查播报程序，至少一个运行使用实际模型得到两项阳性事实并播报，执行期 Codex 0 次。部分对照因前臂定位迟到保留未知。 [本轮集成与回放](../runs/20261126_p2_p3_p5_live_handoff_001/evidence.md)

程序 `3c4abd0e7b627cbc`、模型文件和独立运行环境均已发布，双板控制入口与板间握手通过。完整 CUDA 服务启动曾伴随大脑板 SSH 失联，恢复后读回近期重启。CPU 定位、CUDA 跟踪的独立服务在首个真实观测触发内存上限而退出。480 短边配置已发布，当前可用内存 1960 MiB，观测服务保持禁用和未登记。最新只读复核仍收到本轮右目连续画面，运动指令 0。当前待处理项是降低初始定位峰值内存，获得实机 `/observe` 回执后启用给新示教使用。 [启动阻塞](../runs/20261126_p2_p3_p5_live_handoff_001/board-observer-cpu-oom.json) · [实机最终读回](../runs/20261126_p2_p3_p5_live_handoff_001/board-final-readback.json)

## 2026-11-26 P2/P3/P5 从示教视频生成程序并复用现有导航

用户最后确认，给一段示教视频就尝试生成可执行程序，运行由程序和已有工具回执推进，目标是无需 Codex 接手。导航沿用此前已验证的方案。Codex 学习任务目标、必要动作、哪些站位按任务可调、用户明确的必经点以及关键动作的完成证据。运行时调用已有方案，用当前定位、全局和局部代价图及 0.25 m 足迹校验，通过后交原厂跟踪。普通示教路点留作证据。已有第 4 版整趟执行记录用于证明接口和方法，原片独立试验仍只用本次原始输入及通用工具契约，每次复试开新 Codex 对话。

本地已从工作台学习转发保存新 PyRUA，以独立 Python 进程召回第 1 版，再由「运行测试」选择同一任务包。新程序调用现有地图站位选择和足迹路径跟踪，使用运控动作回执及板载感知事实推进。新增两种实际程序行为。观测有有效时间但结果未知时在同一步补一次新观测。证据仍缺或动作回执无效时留下未完成步骤和停稳回执。5 个模拟原厂回放均为执行期 Codex 0 次、人工确认 0 次，其中 2 个完成、3 个按故障位置停稳。学习失败只留草稿时可从工作台重学同次原录制。纯视频导入保留当次派生帧和通用工具，已有任务库的旧动作示例不进入票据。 [运行 20261126_p2_p3_p5_program_workbench_001](../runs/20261126_p2_p3_p5_program_workbench_001/evidence.md)

取外卖原片用独立新对话盲测，运行 `20261126_112700_teaching_55ad5cd8` 一次答复保存四步草稿。接袋仅绑定松手，独立进程无可召回版本。要补本次同图位置、伸臂的有效关节与机身反馈、独立持续承载、人员离开返程区及工位实际交付。 [原片输入及独立读回](../runs/20261126_p2_p3_p5_program_workbench_001/evidence.md)

本地候选 `0a5c70557e69da41` 核对 60 个板端文件，807 项测试通过，3 项主动倾听因 PyTorch CUDA DLL 跳过。本轮未连接、部署或驱动元仔。下一项按现场授权核对同次同图定位、上肢反馈与板载连续输入，用已验证的 EfficientTAM-S 候选接入松手及挂稳观测，再补返程人员净空和工位转交的实时证据，从工作台用新录制生成并验证整趟程序。实际外伸带载包络仍待实测。 [发布预览](../runs/20261126_p2_p3_p5_program_workbench_001/release-preview.json) · [已有导航现场回执](../runs/20261126_p1_p3_p5_live_deploy_001/live-planning.json)

## 2026-11-26 P1/P3/P5 目标导航双板发布

元仔开机后用户授权部署试用。初版发布后定位一度停在 `kLoc:kInitializing`，用户确认恢复后取得有效同图位姿。地图 3 的全局和局部代价图均读回 0.25 m 机身半径。旧版在门口原厂路径被足迹拒绝后，即使接袋点已有可用备选，仍继续试其他站位，55 秒诊断到期。 [初版发布、恢复和定位日志](../runs/20261126_p1_p3_p5_live_deploy_001/evidence.md)

本机复现后已修正选位和路线复用，180 项相关测试通过。大脑板和运控板已发布 `19ec6cd1e3602ba1`，两端控制入口和板间握手均返回 `ready`。大脑板核对了 60 个发布文件和地图 3 的 19 个原厂地图文件。现场只规划诊断从本次重学草稿取出 F08，坐标与已保存第 4 版相同。首选目标的原厂路线被拒一次，选位用时 4.302 秒，直接复用通过当前代价图复核的 4.404 m 路线，站位偏移 0 m，零运动。 [新版部署](../runs/20261126_p1_p3_p5_live_deploy_001/deployment-recovery.json) · [规划回执](../runs/20261126_p1_p3_p5_live_deploy_001/live-planning.json) · [离线回归](../runs/20261126_p1_p3_p5_live_deploy_001/planning-regression.txt)

已保存的「取外卖」第 4 版有真机整趟完成证据。11 月 22 日运行 `20261122_184412_teaching_89d6d4f5` 在 Codex 现场确认参与下完成门外接袋、带袋返程、工位桌面交付和原厂 WBC 交还，运行沿用现有 25 cm 足迹规划与原厂路径跟踪。现有第 4 版包哈希与此前记录一致，用当前本地代码从原工作台执行链回放的两个原包用例通过。新发布现场只验证了 F08 规划。 [历史真机终态](../runs/dialogue_20261122_184412_teaching_89d6d4f5/terminal.json) · [第 4 版原包](../runs/board_20261122_171418_teaching_75f11e3d/task.zip) · [原包回放](../runs/20261126_p1_p3_p5_live_deploy_001/takeout-v4-replay.txt)

## 2026-11-25 P1/P3/P5 实时目标导航与示教站位策略

新学地图任务仅保存任务目标和明确必经点。运行从当前位置按原厂当前全局、局部代价图和既有 25 cm 机身足迹计算通行路径，由原厂跟踪实际通过检查的路径。跟踪中止后确认停稳并重算同一目标，同位置和代价图再次失败时等待条件变化。历史代价图回放从 F04／F07 到 F08 各得 4.40／0.91 m，新障碍绕行 4.52 m，固定目标被占时无路径。 [不同起点和障碍绕行](../runs/20261125_p1_p3_p5_goal_navigation_001/evidence.md)

用户明确站位以任务为依据。两次不同 Codex 对话使用同次原始图像、18 帧同步位置及关节观测重学。首次从单一站位保守选固定，修后运行 `20261125_230527_teaching_a6b4a418` 按人员接袋和交付需求，将 F08 门外与 F14 桌边均设为同区可调。任务另有真实对准或明确固定地点时保留原位，任务允许的偏移不能超过机身选位配置。新学习规则与可移植技能同步。此次仍为可复查草稿，独立召回无版本，持续承载、出发净空和现场交付缺证据。全项目分组 796 项通过，3 项因本机 PyTorch CUDA DLL 跳过。未连接、部署或运动。下一现场验收从正常工作台核对同地图两起点、挡路换线、可调站位实际可用性以及带载外廓和交付。 [修正复试、回归与技能包](../runs/20261125_p1_p3_p5_goal_navigation_002/evidence.md)

## 2026-11-25 P2/P3/P5 取外卖独立对话盲测与自主修复

按用户要求，每次实际试验开一个新 Codex 对话，沿正常入口接收相同原片及通用工具，不传入上轮答复或地图。首个新对话运行 `20261125_221829_teaching_a7196bbe`。接袋只绑定部分事实时入口重复要求补完，最终只归档原回复，未留结构化草稿。已将学习侧的部分事实与执行版完整性分别校验。部分核验及缺项随草稿保存，执行版仍须提供完整现场事实。 [首轮与最小复现](../runs/20261125_p2_p3_p5_takeout_fresh_learning_003/evidence.md)

修正后另开无历史的新对话，运行 `20261125_222755_teaching_6b2d86df`。回执保留四步和四项待补证，绑定了松手参考，持续独立承载、返程净空、真实交付、同步地图路点和伸臂参数仍缺。独立进程未召回可执行版本。全项目离线重跑 786 项通过，3 项主动倾听因本机 PyTorch CUDA DLL 跳过。无真机运行或发布。下一现场验收沿原授权取得同次同步定位、有效关节采样和接袋／交付对应的实时观测，再以独立新对话验证。 [修后盲测与独立读回](../runs/20261125_p2_p3_p5_takeout_fresh_learning_004/evidence.md)

## 2026-11-25 P2/P3/P5 示教学习规则、跨电脑技能与验证

按用户确认的规则，本地工作台的首学、重学与导入视频共用新的保存校验。普通同图导航保留本次同步位姿与原厂有序到达回执，关键动作和交接分别保存实际动作、适用参数和独立核验。上肢关节动作有针对当前关节的本次对齐记录。常规暂停、现场再问 Codex、例行人工确认、无可用核验或无可绑定路线的候选显示「示教待补证」，保留草稿及逐步缺项，现有可召回版本按原流程继续使用。 [学习规则](../skills/robot-teaching-learning/references/learning-rules.md) · [验证记录](../runs/20261125_p2_p3_p5_learning_rules_001/evidence.md)

用正常命令行原片入口回放第一次纯视频重学所存答复。运行 `20261125_222000_teaching_baa924d2` 保留七步及七项缺口，未生成任务包，独立进程未召回。不含地图、旧技能与同步关节输入。另以到点操作示例核对保存动作和后置结果程序，以及已有任务版本可继续召回。通用技能已归档并安装到本机 Codex 用户目录，另在样例项目从 ZIP 恢复并由 Codex 识别。报告按八篇原始论文记录语义分段、能力可行性、现场观测、示教补充和冻结程序的证据。 [原片对照](../runs/20261125_p2_p3_p5_learning_rules_001/pure-video-cli-verification.json) · [可移植技能](../runs/20261125_p2_p3_p5_learning_rules_001/robot-teaching-learning.zip) · [论文对照](DEMONSTRATION_LEARNING_RESEARCH.md)

全项目离线回归 784 项通过，3 项主动倾听因本机 PyTorch CUDA DLL 加载失败跳过。本轮未发布或连真机。下一次用独立现场示教和当前原厂回执验证新学任务时，记录可用的连续原始观测、动作派发及关键结果。元仔实际挂袋带载、持续持位和最终交付仍沿原现场验收条件。 [完整回归](../runs/20261125_p2_p3_p5_learning_rules_001/full-final-tests.txt)

## 2026-11-25 P2/P3/P5 取外卖伸臂动作学习

用户指出门外交接位的伸臂步骤不应只留暂停。用同一原始示教的 F08、F09 停稳机身回执与 F08 后段三关节同步实测，另存本机地图第 2 版 20261125_214419_teaching_462f3c19。第 3 步在门外原站位到点停稳后派发任务已存的左臂 upper_pose，原厂到位与持位反馈完成该步，挂袋状态留在第 4 步。离线从正常入口召回第 2 版，运行 20261125_214538_teaching_e712319d 以模拟原厂回执核对只派发一次并进入第 4 步。未连真机，现场角度、持位和实时核验服务仍待验收。 [动作数据与派发记录](../runs/20261125_p2_p3_p5_takeout_waypoint_learning_001/arm-learning.md)

## 2026-11-25 P3/P5 取外卖地图路点学习

用户要求学习实际路径点。找到同一原录像录制会话的首次学习观测，18 帧同步位姿与另一次同源输入逐项一致。按实际转向、门洞前后与交接站位在地图 3 的原版本保存去程 4 点、返程 3 点。另存本机地图版 20261125_210331_teaching_e6a12845，隔离进程召回核对通过，模拟回执验证逐点顺序、错图和停稳。纯视频试验未被覆盖。 [选点、坐标和地图](../runs/20261125_p2_p3_p5_takeout_waypoint_learning_001/evidence.md)

F06、F12 原始位姿在历史 25 厘米足迹对照中受阻，作为普通途经点保留原始证据，运行使用当次代价图和原厂可通行站位。已核对的本机来源是 18 帧关键位姿。现场待按授权验证当前同一地图版本、实际轨迹及各点到达回执。此轮未改运行时代码、未连设备、未发布或运动。 [有序路点](../runs/20261125_p2_p3_p5_takeout_waypoint_learning_001/learned-route.json) · [本机核验](../runs/20261125_p2_p3_p5_takeout_waypoint_learning_001/waypoint-readback.json)

用户要求只在关键节点展示和核验任务结果。全程查看的地图导航步显示路点、朝向和原厂回执，关键停靠保留原站位。伸臂、挂稳、返程许可与交付继续显示判断依据和完成条件。地图版导航完成由同图有序到达回执确认。 [地图回执处理](../src/lumina/t1_mapped_route.py)

## 2026-11-25 P2/P3/P5 取外卖整趟重学与挂稳核验

用户要求整趟重新学习，重点验收程序能自己判断袋子放好。隔离学习 20261125_204600_teaching_7c91d3ae 从原片和本次可用工具重新生成任务。审核合并了空等递袋和自动核验，保留原答复，隔离记忆保存并独立召回第 1 版，共九步、五段导航、13 条视觉路标指令。未输入旧任务、地图、同步关节或旧答复。 [证据与任务明细](../runs/20261125_p2_p3_p5_takeout_fresh_learning_002/evidence.md)

保存的第 4 步使用 robo.verify_evidence() 核验松手与挂稳。本机从原片重新检测 56 帧，再以同一 PyRUA 单元与执行器共用证据核验回放。22.88 秒只确认递袋手松开，23.48 秒首度确认连续 3 帧、200 毫秒的短时挂稳，23.68 秒提手视野不足回到未知。30 帧未通过、24 帧未知、2 帧通过。隔离整趟运行 20261125_204900_teaching_3995742c 加载新包并在首步缺同图路线时暂停，运动指令 0 条。未改运行时代码、下载模型、部署或连接元仔。下一项是按现场授权核对新示教同步地图和伸臂持位，从正常入口接入本机连续挂稳事实及现场返程净空、交付证据。 [自动挂稳回执](../runs/20261125_p2_p3_p5_takeout_fresh_learning_002/pickup-program-replay.json) · [整趟终态](../runs/20261125_p2_p3_p5_takeout_fresh_learning_002/runs/20261125_204900_teaching_3995742c/result.json)

## 2026-11-25 P2/P3/P5 取外卖原片重新学习验收交接

用户要求用实际取外卖原片当一段新拍视频，从头让 Codex 学习，说明此前做了什么，并用证据核对本次实际效果。此轮只做离线检验。在隔离的空白工作目录用 `tools/t1_agent.py learn` 提交原片，`tools/chat_t1.py dialogue next/reply --local` 收发任务。空白上下文的 Codex 只见「取外卖」、原片抽取的 16 帧和当天的可用技能清单。票据没有带第 4 版任务计划、旧学习答复、地图库、同图位姿或关节同步数据。第 4 版包只用于定位原片和核对哈希。 [实验目录](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001) · [输入来源](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/input-provenance.json) · [学习票据](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/learning-ticket.json)

学习运行 `20261125_203100_teaching_f65a9d13`，请求 `1352facf10c14c2bb26db57738383524`。答复被正常学习入口接受，保存为隔离任务库的第 1 版，包含 7 步和 PyRUA；另外启动命令行进程已召回同一运行和版本。新程序从视频识别了出门、到门外交接位、伸出支撑端、接袋、返程、工位停靠与交付。接袋和交付都还要求人工确认；独立密集抽帧可看到门外交接动作，最后取袋没有清楚入镜。 [Codex 答复](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/codex-learning-reply.json) · [学习回执](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/reply-receipt.json) · [独立召回](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/recall.json) · [交接帧复核](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/review-handoff-frames.png)

隔离执行从实际 `run 取外卖 --execute` 入口加载该任务，运行 `20261125_203200_teaching_b154f407` 在第 1 步返回 `blocked`。新程序选择 `pause`，理由为缺少从起始工位到门内侧的同图有序路点与到点回执绑定，发出运动指令 0 条。底层运动派发在试验中由替身拦截；未连接、部署或驱动机器人，未安装或下载模型。另有 7 个旧包与其他素材的离线回归通过，结果独立于本次新学任务。 [执行回执](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/runs/20261125_203200_teaching_b154f407/result.json) · [对照回归](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/comparison-tests.txt)

复核已完成。再起命令行进程召回第 1 版与原召回一致，任务包、SQLite 与隔离执行所加载的 PyRUA 一致，第 4 版原包 SHA-256 与试验前一致。任务拆解、保存和召回通过。自主技能生成未通过，七条指令只有五条暂停和两条人工确认。第 4 步接袋没有自动核验，执行入口在首步暂停。若另做完整示教验收，下一项是通过正常采集入口获取同图路线和到点回执、经核验的伸臂持位技能及两次交接的独立现场观测，保留本次纯视频对照。 [验收证据](../runs/20261125_p2_p3_p5_takeout_fresh_learning_001/evidence.md)

## 2026-11-25 P2/P3/P5 示教关键节点按证据验收

用户明确要做通用示教规划。Codex 从每份示教视频识别关键节点，为目标事实选择可用的核验方法并生成程序。独立检查与动作后检查共用证据契约，方法、参数、参考帧和分支随任务版本保存。关节或原厂工具执行结果只证明动作过程。关键节点使用实际现场证据，动作后的观测必须晚于当次动作回执。 [学习契约](ASSISTANT_SKILL_EXECUTION_DESIGN.md#示教按需选择板载感知)

候选 `471411dc358f95da` 在正常入口回放两类素材。真实门扇录像中，伸臂后开口仍窄报告未完成，开口扩大才通过。Isaac 打印机巡检有盒和无盒都能按已学分支报告。正常与已知反向分支均为 Codex 0 次、人工确认 0 次。局部代价图净空作为另一可选方法，保留同图、当前覆盖和 25 cm 足迹核验。分组回归 775 项通过，3 项主动倾听因本机 PyTorch DLL 跳过。 [开发和验证证据](../runs/20261125_p2_p3_p5_operation_verification_001/evidence.md) · [60 个候选文件](../runs/20261125_p2_p3_p5_operation_verification_001/release-preview.json)

未连接或部署元仔。真实视频核验只覆盖已有可比视角，工作台回放的原厂运动使用测试回执。下一项在现场授权后用独立示教和当前相机、栅格读回验证模型选择及动作后的证据，另核验跨任务从学习、保存、重启召回到执行结果的完整链路。

## 2026-11-25 P2/P3/P5 示教断联与执行收尾修复

用户要求按优先级修复单点故障与多余拦截，继续暂停部署。已处理零速及停稳被附属异常跳过、终态写失败丢失回执、停止被文件通道堵住、原厂受理或终态丢失后的同动作续接、工作台同编号重新查看、模型回包错误、证据时间不一致和重复确认。普通途经点检查实际可达性并优先走宽处。原厂反馈暂不可用时保留本次状态和停止入口。 [修复与复现对照](../runs/20261125_p2_p3_p5_stability_fixes_001/evidence.md)

本地候选 `0050f8909e396afc`，59 个文件通过哈希和 Python 3.10 语法核对。原工作台 24 个离线场景已归档。第 4 版原包登记模拟板载模型后，首条接袋响应截断，沿原请求补取后走完七个有序点、伸臂、接袋、返程和交付。该次 Codex 0 次、人工确认 0 次，保留两板模拟停稳及 WBC 交还回执。不同类型的木柜示教和门关后带袋返回分支也在回放中覆盖。 [正常入口回放](../runs/20261125_p2_p3_p5_stability_fixes_001/program-replay.json) · [候选清单](../runs/20261125_p2_p3_p5_stability_fixes_001/release-preview.json)

本机分组回归 756 项通过，3 项主动倾听测试因 PyTorch DLL 跳过。未连接或部署元仔。模型服务缺失时第 4 版原包沿用历史确认流程。下一步待现场授权后先核对两板与模型服务版本，接入并验证承载、松手、人员净空、交付及本机 Agent 的真实输入，再从同一入口核对过门及整趟无常规人工判断、同编号取消和停稳。永久缺失的原厂终态保留待核对。 [板载接口](ASSISTANT_SKILL_EXECUTION_DESIGN.md#示教按需选择板载感知)

## 2026-11-25 P2/P3/P5 示教程序断联与多余限制审查

用户暂停部署，要求独立复查单点断联、单次错误和多余拦截。四个对话完成审查，候选 `3e1fe29ce0368b6c` 的 59 个文件哈希相符，主对话定向回归 181 项通过。额外故障注入复现了模型 HTTP 回包截断导致任务进程无终态退出、辅助清理或写入失败导致停稳跳过或终态丢失、握手占用连接锁导致停止请求到不了板端、启动或答复回执丢失后同编号任务卡住。另确认普通选位可等不可达候选、模型重复调用及已知门状态误转异常。 [综合报告](../runs/20261125_p2_p3_p5_stability_audit_001/evidence.md) · [四个独立审查](../runs/20261125_p2_p3_p5_stability_audit_001/reviews.json)

本轮只在本机审查和复现，程序源码未改，未连接、部署或运动。下一项在同一候选上先修停稳、终态和停止传输，再复测模型断线和同编号续接，按实际状态去掉重复确认与多余读写。真实模型服务、本机 Agent 和现场执行继续按原阶段与授权处理。

## 2026-11-25 P2/P3/P5 示教按需部署板载模型

用户要求不同示教由 Codex 自行选模型、用录像测试并展示结果，最终部署到元仔本机。完整任务的常规判断由板载模型、程序与原厂回执完成，异常先由 Codex 或本机 Agent 处理，需要现场协助时再喊人。已核对任务版本保存和板端发布入口，并调研 RoboSherlock、示教程序合成、ACE-CaP-0 与 NVIDIA Jetson 开发工具。 [板载模型方案](ASSISTANT_SKILL_EXECUTION_DESIGN.md#示教按需选择板载感知)

门外接袋首个跟踪模型选为 EfficientTAM-S 512×512。本机 RTX 4060 Laptop 在原片及两个合成袋身变体上的挂稳误报为 0，三组均在原片 23.48 秒确认短时挂稳。56 帧跟踪时间中位数由 SAM 2.1 的 15.05 秒降为 3.78 秒。Ti 版在提手出画后误报 3 帧。 [三模型对照](../runs/20261125_p2_p5_handoff_model_selection_001/evidence.md)

整体执行器已接按步骤获取的板载模型回执。取外卖第 4 版副本从原工作台用模拟板载回执走通去程四点、接袋、返程三点及工位交付。证据齐全的两次交接无按钮与 Codex，接袋证据不足的用例先请 Codex 判断，再按答复播报并请现场确认。101 项相关测试通过。本地程序候选 `3e1fe29ce0368b6c` 核对 59 个文件。接下来准备实际模型服务，按现场授权读回元仔的推理环境并验证候选的机载连续输入，同趟补齐人员净空和工位转交的证据及本机 Agent 异常入口。 [程序回放](../runs/20261125_p2_p5_handoff_model_selection_001/program-replay.json) · [候选清单](../runs/20261125_p2_p5_handoff_model_selection_001/release-preview.json)

## 2026-11-25 P1/P2/P3/P5 重摆场景与整间房路线

用户要求沿用 Isaac 仿真重新摆放物件和人物，避免擦碰并尽可能走完整个房间，交付同一次在线运行的含推理等待版和仿真时间版。新配置把前台、打印机和交付点分开放置，人物添加了碰撞体、地图占用和执行净空检查。72 号机的 `relayout-open-010` 至 `013` 有前台伸臂接袋、带袋绕人到打印机和识别蓝盒的记录。导航的人体包络最低净空约 0.18 m。独立障碍探针在约 0.06 m 净空下停在原位，没有接触。 `013` 在距门口站位约 0.13 m 处发生朝向停滞，尚未完成过门和交付。 [配置](../configs/t1_isaac_pyrua_scene4_room_route.json) · [重摆场景帧](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-001/observation-02/external.png)

72 恢复连接后已取回 `013` 终态。前移观察点后 `014` 能读出门开，但带袋卡在窄口。行驶中回放定位到袋子与扫描墙面接触。保留示教 F08 的伸臂接袋和交付姿势，加入单独仿真收臂持袋姿势，并把机器人承载的袋子纳入导航异常接触检查。Isaac 在线试次 `relayout-open-017` 通过，起终点跨度 10.48 m，累计导航 12.87 m，人物包络最小净空 0.176 m，无行进异常接触。前台接袋、打印机蓝盒、开门后过窄口、接收方承重及放手均有回执。Codex 调用 3 次，两版录像已取回并核对完整解码。 [试次对照及录像](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/evidence.md)

当前结果覆盖重摆场景的开门、蓝盒在位一趟。后续对照同场景关门带袋返回和相同条件复跑，核对更换持袋姿势后的可重复性。仿真留在 72。百舸已有 A800 训练节点记录，原厂文档为 Isaac Sim 5.0 及以上列出 L20 或支持 RT Core 的节点。6.2 的远程图形、双视角、模型连网和账号卡型配额仍需独立验证。 [百舸 Isaac Sim 文档](https://cloud.baidu.com/doc/AIHC/s/amdsn54gz) · [NVIDIA 6.2 要求](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html)

按用户要求将前台、会议室的可见人物换成带纹理的三维真人扫描，校正朝向。原人物碰撞体、规划占用和交接支架保留。72 号 `relayout-open-019` 使用 `017` 的冻结程序回放，完成同一开门取袋交付，14 项通过，0 次在线模型调用。关闭门的长路线对照待验证。 [前台](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-019/receptionist-scene.png) · [会议室](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-019/recipient-scene.png) · [资产和回执](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/evidence.md#真人扫描角色)

用户在平面图圈定场景 X 近 0、Y 约 9–12 m 的小房作为会议室。72 的现用场景已移入门框、接收角色和交付点。原入口扫描约 23.6 cm 高门槛保留，另加实体坡道。沿已有窄口到横廊，按中途停靠回执转向到新门口。开门回放 `relayout-open-023` 到达 X -0.013、Y 10.420 m，实际带袋过坡道并完成承重交付，14 项通过。前台和打印机沿用原站位及技能。 [新路线、视频和回执](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/evidence.md#会议室迁到红圈小房)

关门对照已到新门口并记录门关，带袋返回在横廊停住。保留 `025` 触地和 `026` 低速停滞回执。现用默认仍为通过开门验收的 `023` 配置。恢复关门验收从离开新门口时的转向、横廊站位与实际支撑去查。 [关门回执](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-closed-025/receipt.json) · [低速对照](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-closed-026/receipt.json)

## 2026-11-24 P2/P3/P5 示教工作台五模块审查

并行审查学习与 PyRUA、地图与逐点导航、工作台转发与停止、上肢交接与带载、能力与验收证据。已处理错误版本召回、学习写锁导致无终态、伸臂回执误作场景完成、现场确认被绕过、原站位暂时受阻、启动与停止断线丢失当前运行及停稳误报等。第 4 版继续通过原工作台离线回放四点去程、伸臂、门外确认、三点返程、工位交付、启动前改送和同次取消。Isaac 本地验收器已核对接袋顺序、结构化播报和手臂接触。 [审查、修复与待验](../runs/20261124_p2_p3_p5_module_audit_001/evidence.md) · [五个独立报告](../runs/20261124_p2_p3_p5_module_audit_001/audit-conversations.json)

本地候选 `61a4b67476097dca` 核对 58 个文件，696 项本机测试通过。3 项主动倾听因当前 PyTorch DLL 跳过。归档 16 个正常工作台入口场景。下一项软件工作优先补同运行改送、宽路选点的实际起点可达性和实时 CV 的时序回执接入，然后从同一工作台回放不同类型的第二个真实示教。现场待授权后先读回两板，再验证关闭 Codex 的整趟、实际过门轨迹、真实交接与带载、停稳及原厂语音重启召回。已复核 72 号机较新的三个手臂试次，原始物理挂点、交付或带袋返回及播报回执齐全。应用新验收器及工作台地图、记忆入口仍待接续。 [发布预览](../runs/20261124_p2_p3_p5_module_audit_001/release-preview.json) · [72 号机日志核对](../runs/20261124_p2_p3_p5_module_audit_001/isaac-receipt-check.json) · [项目计划](PROJECT_PLAN.md)

## 2026-11-24 P1/P2/P3/P5 72 号 Isaac 泛化任务与手臂交接

用户指定 192.168.5.72 和 Isaac Sim，复用同机已有场景及启元 T1。任务是前台接资料袋，经过打印机核对蓝盒，再去小王常用的会议室。门开则交袋，门关带袋返回报告。用户明确用手臂接袋，PyRUA 优先调用已有技能。本轮用已有 Scene-N1 扫描及 T1 轮足资产，在线模型根据图片和回执生成程序段。扫描室内的前台、打印机、门和交接人物是仿真任务设施。 [实验约定](../runs/20261124_p1_p2_p3_p5_pyrua_office_001/experiment.md)

已从「取外卖」第 4 版核对 `upper_pose`、三个目标、0.49 rad/s 和现场确认的物理左臂 FR 映射。Isaac 恢复肩肘三个位置驱动，物理回执核对关节持位、提手进入挂点、带袋到站和接收方承重。门开蓝盒在、运行中关门、门开蓝盒缺失三组均通过。开门两组各调用模型三次。关门组首次返程停滞，额外观察一次后在同一运行带袋回发令点。播报通过文本回执和字幕展示，历史事实由试验预置。 [录像及回执](../runs/20261124_p1_p2_p3_p5_pyrua_office_001/evidence.md) · [配置](../configs/t1_isaac_pyrua_scene4.json)

下一项验证从原工作台读取地图和历史记忆、用同一工具契约绑定陌生任务，同时复用已保存的真实伸臂动作块。真实视觉挂稳、带袋行走和工作台真机执行仍按现场授权检验。

## 2026-11-24 P2/P3/P5 示教任务执行交接

[该日完整交接和分步验收](history/STATUS_TEACHING_HANDOFF_20261124.md)

## 2026-11-24 P2/P5 门外挂袋自动定位与换袋验证

按用户要求将原录像的手工提示改为 GroundingDINO 自动定位，结合递袋手及袋口位置筛选袋子和提手，再用 SAM 2.1 追踪提手、前臂与辅助抬臂手。从离线入口复跑原片，30 帧扶袋、22.88 秒松手及 23.48 秒短时挂稳均复现。变黑和加宽袋身的合成变体同样首帧自动定位，复现交接结果，三条录像都没有挂稳误报。 [回放结果](../runs/20261124_p2_takeout_handoff_cv_002/evidence.md) · [离线入口](../tools/replay_handoff_cv.ps1)

三张独立公开照片的大号黑纸袋、宽型白纸袋、黑塑料袋都定位了袋身和提手。两张远距离现场持袋照片未初始化，提手过小或受遮挡。三张空臂或无完整递袋对象的现场照片未误初始化。两条合成录像是同一交接的外观压力测试。下一项按计划用真实黑袋和大袋的完整门外交接录像验证近处手柄跟踪、遮挡与掉落，行走时的视野按现场回执另核验。未连接机器人、未发布或发返程。 [独立图片核验](../runs/20261124_p2_takeout_handoff_cv_002/independent-initialization.json)

## 2026-11-24 P1/P3/P5 语义地图与长时记忆泛化

用户要求加入 PyRUA 并增加泛化用例。新方案给陌生组合接入 Lean 式代码段编排，保留真实回执和选择性观测，任务后借鉴 REAL 用独立回放验证技能改进。已核对官方 `REAL` 分支说明和 Lean 接口，补入 15 类验收和一条连续任务。此次完成方案调整，离线代码入口与真机验证仍待后续。 [PyRUA 接法](SEMANTIC_MEMORY_GENERALIZATION.md#pyrua-在元仔上怎么用) · [验收用例](SEMANTIC_MEMORY_GENERALIZATION.md#泛化案例与验收证据)

用户选定沿用原厂地图，加语义和长时记忆。对上次见过的物体先去原位置复核，没找到时先回来报给发令人，说明拟去的地点，收到同意后才继续找。验收例子包含蓝盒子物品查找和常用会议地点指代的组合交付。 [泛化设计](SEMANTIC_MEMORY_GENERALIZATION.md) · [计划记录](PROJECT_PLAN.md#1-项目目标)

从本机原入口读回地图 3 的当前选择。该版本有两个地标，与取外卖第 4 版绑定的地图版本相同。第 4 版有两个示教停靠点和 15 张关键帧，已保存的门口地标与示教接袋点相距约 0.54 m。当前已形成设计和离线基线，跨运行对象记忆、语义检索、任务组合和搜索批准流程仍待接入。下一项是按方案沿现有地图与示教存储实现可回放的语义绑定和记忆入口。 [离线审计](../runs/20261124_p1_p3_p5_semantic_memory_audit_001/baseline.json)

## 2026-11-24 P2/P5 门外挂袋 CV 离线验证

用户要求只用已有门外示教录像验证扶袋和松手挂稳，先不触发返程。用户说明画面下缘的手用于辅助抬起元仔前臂。用 MediaPipe 手部关键点和 SAM 2.1 分割逐帧对照人工标注。30 帧扶袋均判为扶袋，22.88 秒首次识别递袋手已离开，比人工晚 80 ms。23.48 秒首次确认短时挂稳，比人工可见挂稳区间开始晚 200 ms。4 帧可见挂稳中前 2 帧用于累积证据，后 2 帧确认。提手移出可判读区域后，17 帧均报视野不足，其他阶段无挂稳误报。

本次提示与阈值来自同一片段，确认了该片段内的可分性。未连接元仔，未接入技能运行入口。计划内下一项是用独立门外接袋样本核对挂稳、仍扶袋和提手遮挡时的输出，再决定如何接入第 4 版门外交接。 [运行证据](../runs/20261124_p4_takeout_handoff_cv_001/evidence.md) · [标注回放](../runs/20261124_p4_takeout_handoff_cv_001/handoff-annotated.mp4)

用户现场观察到行走时机载画面看不到袋子，明确轻袋不采用力矩判断。若前臂在视野中，观察提手与前臂的相对位置，出画时回报视野不足。换袋自动定位结果见前文。工作台现场挂稳确认仍可用。 [召回 Codex 的建议条件](ASSISTANT_SKILL_EXECUTION_DESIGN.md#谁处理异常哪些动作可以并行)

## 2026-11-24 P2/P3/P5 智能助手技能执行方案交接

用户已确认换送会议室时直接重选终点及途经点。未教过的前台取袋，由元仔自己规划到前台，举手并播报示意，确认接到后送会议室。袋在桌上且周围有人时播报请人递袋，无人时结束并向任务发出人说明。临时有人挡路由元仔自行恢复，相机看不清挂稳时直接问用户。 [项目计划](PROJECT_PLAN.md#1-项目目标)

已核对一次示教、任务第 4 版、真实回执和原厂语音接入边界，比较现有执行器、行为树和逐段模型编排。建议沿用板端执行器，以参数化步骤与现场回执推进，原厂和自建 Agent 共用请求入口及运行回执。下一步在执行方案选定后，从现有工作台和第 4 版正常入口做离线回放，先核对现场条件、恢复和同编号语音回执。自动挂稳、前台通用举手与交接、稳定带袋返程和原厂语音技能注册仍待验证。此次只更新设计和状态记录，无现场运行。 [技能执行方案](ASSISTANT_SKILL_EXECUTION_DESIGN.md)

用户目标是在真机上把元仔做成完整智能助手，覆盖语音与交互、现场感知、任务理解、示教记忆、执行、异常处理和反馈。用户的初步设想是已学习技能做成程序，正常执行期间不请大模型做动作决策，遇到问题再调用；未学习的任务利用前置知识进行简单泛化。先通过具体例子与用户澄清，再查相关论文、开源方法和原厂接口，提出可比较的实现方案。这是设计接续，未选定新的执行框架或改动现有运行入口。

复用现有任务版本、同图地标、阶段参考画面、原厂工具契约、动作块、板端持续持位、运行编号、取消与停稳回执。已有真机样本支持提前准备示教动作块，停稳后约 92 ms 派发伸臂；挂袋画面到首次受理返程另有 61.3 秒基线，其中约 47 秒为图像传输和 Codex 看图决策。挂稳自动确认、稳定带袋返程及工位交接仍按下文真机证据核对。仿真示教复走提供参考图确认阶段的证据，第二阶段曾提前匹配，现场完成条件应结合可观察回执核验。 [工作台动作块](TEACHING_WORKBENCH.md#本机-codex-对话执行) · [真机等待分解](../runs/20261122_p1_doorway_follow_001/handoff-timing-1953.json) · [示教复走](../runs/20261124_p1_teaching_rgb_replay_001/evidence.md)

P4 原厂 Agent 技能注册和自建 Agent 评估见下一节。可比较让两种语音入口提交同一种任务请求、复用同一技能执行层。原厂 Agent 的增量技能加载和语音绑定契约尚未验证。对话模型沿用项目当前决策边界；本轮先比较已学技能程序化与新任务泛化的设计，现场连接、发布、运动沿用各自的明确授权边界。

## 2026-11-24 P4 开发原厂 Agent 技能

用户明确开发元仔原厂 Agent，沿用原厂的语音识别、语义和回复。先验证原厂能否派发新增「取外卖」技能，再接已保存的第 4 版。用户本轮授权真机只读检查。

从运控板读到运行中的 `aima-agent-app`，启动参数指向 `cfg/t1/agent.yaml`。运控板为 RK3576，八核，Linux 报告 7919 MiB 内存。T1 配置含 17 条意图、130 个技能和 `online_priority` 仲裁。原厂 Agent 目录内找到 DTLN 回声消除与 Silero VAD 模型，以及交互云配置键。所查目录内未找到通用对话模型权重。本轮未测具体语音转写或闲聊请求在哪端推理。 [进程与配置](../runs/20261124_202159_p4_factory_agent_development/native-agent-motion-configs.json) · [硬件与模型文件](../runs/20261124_202159_p4_factory_agent_development/native-agent-hardware.json)

固件自带 `skills_delta_test.json`，用 `nluList` 列出自然语言触发语，Agent 二进制包含技能增量处理函数。新增本机配置候选将「取外卖」关联到一个只调用原厂 `OK` 播报的预览技能。候选按本次实机样例核对，未由原厂运行时加载。公版 T1 SDK `1e5f857369ba06f3bb13def83c9b7b9a67e58d9c`、原厂文档及本机 PrimeConsole 技能相关包内关键字核对均未确认可用的原厂语音技能注册契约。真机 `TaskInjection` 和 `AgentFlowTaskCtrl` 仍可见，载荷以及如何从原厂 Agent 绑定语音触发待确认。 [预览配置](../runs/20261124_202159_p4_factory_agent_development/takeout-native-preview.json) · [增量样例](../runs/20261124_202159_p4_factory_agent_development/native-agent-acknowledgements.json) · [原厂装载线索](../runs/20261124_202159_p4_factory_agent_development/native-agent-registration-hints.json) · [当前服务](../runs/20261124_202159_p4_factory_agent_development/native-agent-readonly.json)

原厂预览候选通过本机核对。语义规则和技能均对应「取外卖」，唯一动作使用实机已有的 `OK` 场景播报「好的」。下一步从支持的注册或加载入口，在现场授权后验证原厂技能命中回执与播报，再接第 4 版的两段地图导航及已学伸臂动作。既有工作台会带 `--dialogue-model`，改用原厂 Agent 后，挂袋和工位交接仍需原厂观测或已确认的现场反馈。 [配置核对](../runs/20261124_202159_p4_factory_agent_development/takeout-native-preview-check.json) · [现行执行入口](../tools/t1_dialogue_remote.py)

用户随后要求同时评估自建智能 Agent。实机的原厂程序通过 Omnis SDK 集成交互，配置包含交互云版本和 TLS 字段。进程已加载科大讯飞 `libEdgeEsr.so`，安装目录含方言、声学、语法与标点等离线识别资源，独立运行能力待验。对原厂程序、SDK 库与配置的定向核对未发现 OpenAI 兼容模型地址或请求格式，具体云端传输与服务端模型尚未验证。自建方案可从原厂降噪音频入手，先确认现有离线识别能否独立复用，由自建 Agent 通过自己的模型接口做决策，再调用原厂任务、运控和播报。若希望沿用原厂 Agent 外壳更换推理后端，需取得厂家兼容协议或开放的模型配置入口。 [Omnis 与云设置](../runs/20261124_202159_p4_factory_agent_development/native-agent-model-transport.json) · [离线识别资源](../runs/20261124_202159_p4_factory_agent_development/native-agent-omnis-config.json) · [进程已加载库](../runs/20261124_202159_p4_factory_agent_development/native-agent-loaded-sdk.json)

已定位固件随附的 `iflytek_esr_demo/esr_run.sh`，入口接收 WAV 并提供 `fast` 与 `realtime` 两种模式。运行中的 Agent 确实映射 `libomnis_infer`、`libEdgeEsr` 和 `libxlite_asr`。自建路线可先用固定中文 WAV 验证独立离线识别，再测试原厂降噪音频接入。此轮仅进行了只读检查和本机配置核对。 [离线识别入口](../runs/20261124_202159_p4_factory_agent_development/native-agent-offline-asr-entry.json) · [实机库映射](../runs/20261124_202159_p4_factory_agent_development/native-agent-offline-asr-demo.json)

## 2026-11-24 P4 先接入元仔原厂语音

用户要求先把元仔的语音模块用上，并在新 Codex 对话接续。本轮优先使用机载麦克风和原厂 ASR，先让单人中文命令进入现有示教任务召回。多人同框的指令归属、MoMuSE、Whisper 和相关模型试验暂缓。

工作台的「等待说出召回词」传入板端 `run --listen`。板端先选定任务版本，再订阅原厂 `/aima/agent/asr_result` 的最终结果，核对完整召回词、置信度（至少 0.6）、消息时间戳和取消状态。命中后写 `voice.json` 并发出 `voice_recalled`。该订阅不改变原厂 Agent 的处理路径。真机语音召回待验证。 [工作台入口](../tools/teach_t1_board.py) · [原厂消息](../references/factory/sdk/aimdk_msgs/agent/msg/AsrResult.msg) · [召回监听](../src/lumina/t1_teaching_voice.py) · [板端入口](../tools/t1_agent.py)

现场已授权只读检查和无运动预览。大脑板读到 `aimrt_agent_node` 发布 `aimdk_msgs/msg/AsrResult`。首个监听窗口未收到消息，随后原厂 SDK 订阅方式和与发布者一致的持久性配置均收到中文最终结果。按原厂手册「远仔远仔」的方式提示后，用户报已说，定向读回「今天是星期几？」、置信度 1.0 和事件编号 `event_GvtR2mfCq7DhAwLp9ZdOK`。消息头时间早于大脑板订阅回调 2.573 ms。直接说话能否稳定触发待测。相关工作台和对话入口 75 项本地回归通过，模拟原厂消息也通过完整词、置信度、最终结果和时间戳的召回门槛核对。 [指定测试句回执](../runs/20261124_194904_p4_factory_asr/factory-asr-test-utterance.json) · [启元 T1 用户手册第 27 页](https://www.primebot.com/upload/download/2026-09/6aae7099f18fb.pdf#page=27)

用户指出，直接说「取外卖」可能同时走原厂 Agent，收到「没有这个功能」的回复。实机 `SetAgentSuppression` 的定义只覆盖唤醒、打招呼与触摸，`only_voice` 只提供原厂降噪音频，本机模式读回为 `normal`。用户另行授权调用一次 `StartVoiceInteraction`，返回成功并发布监听状态。100 秒主监听中见到听取与思考状态，未收到播报状态及指定测试句。另一个订阅读到四条其他最终识别。现场是否说出测试句及是否有口头回答待确认，本次不足以判定播报是否已与识别分开。此轮未启动取外卖预览，未修改固件或发送运动指令。 [原厂服务定义](../runs/20261124_194904_p4_factory_asr/factory-voice-routing-contracts.json) · [应用语音会话回执](../runs/20261124_194904_p4_factory_asr/factory-voice-application-session.json) · [模式读回](../runs/20261124_194904_p4_factory_asr/factory-voice-state-readback.json)

下一步先补齐应用发起的会话中最终识别与播报的同事件证据。确认适用入口后，用工作台已载入的「取外卖」第 4 版，从「预览停靠位姿」核对 `task_selected`、`voice_armed`、`voice_recalled` 和 `voice.json`。工作台由当前打开的 Codex 对话接收预览回执。部署和运动按各自的现场授权处理。 [计划变更](PROJECT_PLAN.md#1-项目目标) · [工作台说明](TEACHING_WORKBENCH.md)

## 2026-11-24 GitHub 近期项目选择性同步

11 月 19 日完整快照后，此前已单独同步主动倾听及其开发交接。本轮私有 GitHub 的 main 更新至 [95e9346](https://github.com/1lumiao/lumina-t1-pro-project/commit/95e9346c5a2574f995e17fbcb63a715f2fa11751)，新增 43 个文件、更新 61 个文件。包含地图导航和局部净空评分、上肢板间直连、示教工作台、当前 Isaac 示教导航、T1 Pro 和 Q1 舞步仿真，以及配套配置、回归和文档。Isaac 的 NavDP 子启动脚本已归入 tools。旧实验入口、回滚包、运行数据、模型权重和视频留在本地。远端逐项读回比对所选文件，原有提交历史保留。

本轮离线回归通过 633 项 pytest、3 项分离流单测和 2 项 C++ 原生测试，pytest 另有 6 项跳过。核对板端发布清单的 56 个文件。现场接续仍按本页 P1/P2/P5 和 P4 记录，分别使用原工作台和主动倾听入口，并根据现场授权运行。

## 2026-11-24 P2 Q1 狗熊哆嗦毛头顶拍手

原教学视频的 27.4 秒和 28.8 秒各有一次头顶拍手。上一版 PPO 在这两个时段没有手部接触。`20261124_q1_bear_clap_003` 用原厂手部碰撞体重定向、生成新的物理演示并加入碰撞几何距离奖励，在百舸三张 A800 上从原模型续训 150 轮。选出的 `model_149.pt` 无扰动完整执行 5.6 秒，两个时段均检测到手部接触，原交叉时序仍为 10/12。五组回放均站稳，四组完成两次拍手，前推组漏第一次，右推组第二处交叉时序偏移。后续从前推后的第一拍对掌误差入手，沿用这五组回放。 [拍手与慢放](../runs/20261124_q1_bear_clap_003/q1-ppo-claps.mp4) · [模型和验证](../runs/20261124_q1_bear_clap_003/evidence.md)

## 2026-11-24 P2 百舸 Q1 MLP + PPO 训练

`20261124_q1_bear_baige_001` 在百舸三张 A800 完成 300 轮 PPO，11,059,200 控制步，约 4 分 01 秒。512–256–128 MLP 使用 005 对应的反馈数据做初始化，训练通过 Actor 的 22 维关节角度修正控制原厂 Q1。MuJoCo 原生 CPU 采样，三卡执行 Actor、Critic 和 PPO 梯度。`model_200.pt` 通过正常和四种短推力回放，5.6 秒内无摔倒、无非足部触地，最后双脚接地，交叉时序各为 10/12。第一处交叉仍偏短。模型、末轮检查点和验证视频均已回传，三卡训练进程退出。后续若需进一步提升，先按第一处支撑与着地时序调整参考，再沿相同条件评估。 [训练与选模回执](../runs/20261124_q1_bear_baige_001/evidence.md)

## 2026-11-24 P1/P3 4080 写实 RGB-D 导航仿真

新增同场景的从示教图复走。NavDP 定点实走通过窄口，接触前经过选定的门后木柜旁目标，取 12 张沿途图及 3 个阶段，选定末帧距目标 0.028 m。复走时用实时相机与参考图确认进度，VLN 按当前阶段生成目标或轨迹。`teach-internvla-001` 实走 8.09 m，穿过窄口并进入 0.42 m 终点范围，误差 0.372 m，无异常接触。第二张参考图提前匹配，实际轨迹核对通过。LightNav-0 在窄口接触停止，NavDP 原生图像目标对照未起步。从本轮起每次交付含真实等待与仿真时间两种录像。 [成对录像、示教记忆与回执](../runs/20261124_p1_teaching_rgb_replay_001/evidence.md)

替换为固定前视 RGB 的 LightNav-0，并在同一住宅场景、元仔模型、起点和 0.32 m/s 速度上限试跑。中文复跑 41 次请求平均 0.252 秒，在 13.81 秒里实走 2.37 米；英语同义对照 52 次请求平均 0.275 秒，18.79 秒里实走 3.51 米。两趟均由模型在门前发出 STOP，末帧目标都指向门前沙发旁的桌子区域。中文首趟左后轮触发扫描表面接触停止，走 1.76 米。三趟均无程序触发的低头切换，完整口令未通过。后续可保留同场景和录像口径验证显式的过门阶段完成条件。 [实际录像、选点与验证](../runs/20261124_p1_lightnav_scene4_001/evidence.md)

完成纯 NavDP 与 InternVLA-N1 + NavDP 的同设置墙钟复跑。首次有效画面到结束分别 33.293、63.714 秒，计入实际请求等待。纯 NavDP 累计等 18.107 秒，通过窄口后触发接触结束。中文指令模式累计等 System 2 50.104 秒、NavDP 5.947 秒，System 2 提前 STOP，未过门。两部 20 fps 双视角全解码，视频时长与记录墙钟误差小于一帧。 [对照录像和时序证据](../runs/20261124_p1_wall_clock_comparison_001/evidence.md)

4080 的 Scene-N1 场景 4 已接通 InternVLA-N1 System 2 和 NavDP。输入原句「穿过门，到右边桌旁」，System 2 根据机载画面选择像素，NavDP 从对应 RGB-D 生成实际轮式导航轨迹。无手输终点或途经点。最新 `internvla-scene4-zh-007` 核对了 32 次真正更新的低头观测和 32 段 NavDP 执行，元仔走了 16.2 秒、4.34 米，无记录到异常接触，System 2 提前在门前发出 `STOP`。过门和桌旁停靠未完成。后续可用保留的逐次目标和最终机载帧诊断完成判断。 [双视角](../runs/20261124_p1_internvla_scene4_007/dual-view.mp4) · [选点](../runs/20261124_p1_internvla_scene4_007/language-decisions.jpg) · [复跑入口和回执](../runs/20261124_p1_internvla_scene4_002/evidence.md)

已把元仔 T1-V2 双轮模型导入 Isaac Sim 6.2。保留原厂网格、车轮与既有轮式姿态。为 PhysX D6 关节显式锁定旧 MJCF 中没有的横滚和俯仰。早期导入试跑因两个轴意外自由而倾倒，补齐后 4.8 秒短测保持直行及轮地支撑。长测 `t1-isaac-office-route-001` 由 640×480 机载 RGB-D 驱动 NavDP，使用两轮电机走过 17.01 米和三个途经点，实际仿真 49.2 秒。末端误差 0.563 米，进入本次 0.65 米范围。334 个场景碰撞体启用，无记录到的非支撑接触。办公场景使用局部裁切，外部视角可见裁切边缘，录像覆盖家具旁绕行和转弯。 [双视角](../runs/20261124_p1_rgbd_nav_4080_001/t1-isaac-office-route-001/dual-view.mp4) · [复跑与回执](../runs/20261124_p1_rgbd_nav_4080_001/t1-isaac-office-route-001/evidence.md)

4080 的 Scene-N1 访问已开通。下载了官方 240,655,484 字节的 Matterport3D 室内试跑包 `gradio_scene_assets.zip`，核对 SHA-256 和 ZIP 内各文件 CRC。包内四个去顶扫描 GLB 保存在 4080 的 `~/lumina-rgbd-nav/scenes/scene-n1-demo/scene_assets`。选用 `scene4_no_ceiling.glb`，转换成米制 Z-up USD，读回同刻 640×480 RGB-D。整套住宅评测 `internscenes_home` 的四个归档合计 50.76 GB，整库 147 GB，此轮只下载试跑包。 [Scene-N1 文件及条款](https://huggingface.co/datasets/InternRobotics/Scene-N1/tree/main) · [导入场景俯视](../runs/20261124_p1_rgbd_nav_4080_001/scene-n1-floorplan-004/overview.png)

扫描场景保留原三角形碰撞网格。修正 PhysX 接触预报和轮地支撑的判定，并在扫描场景运行时使用 PhysX 自身的 CPU 调度。长测 `scene-n1-t1-route-006` 以真实仿真轮地接触走 12.04 米、42.8 秒，越过约 0.70 米宽的扫描窄口，两轮均有支撑，无记录到的异常接触。末端误差 0.723 米，未进入 0.65 米范围。正常入口复跑 `scene-n1-t1-route-007` 执行满 58 秒且无异常接触，停在窄口内，通行 1/2。下一项保留同一碰撞几何与终点阈值，比较窄口入口横向偏差与局部轨迹，核对可重复性。 [通过录像](../runs/20261124_p1_rgbd_nav_4080_001/scene-n1-t1-route-006/dual-view.mp4) · [复跑命令与证据](../runs/20261124_p1_rgbd_nav_4080_001/scene-n1-t1-route-006/evidence.md)

从运行 006 的首个导航请求导出 640×480 输入与 224×224 网络预处理图、彩色点云及 24 路点的对照。上游此次使用 8 帧 RGB 和当前深度，点云从已保存深度离线反投影。 [请求图像](../runs/20261124_p1_rgbd_nav_4080_001/scene-n1-t1-route-006/navdp-first-rgbd.png) · [点云与轨迹](../runs/20261124_p1_rgbd_nav_4080_001/scene-n1-t1-route-006/navdp-first-pointcloud.png)

用户选定 RTX 4080 电脑做仿真。已通过 SSH 读回 Ubuntu 26.04、RTX 4080 SUPER 16 GB、约 62 GB 系统内存。项目独立目录为 `~/lumina-rgbd-nav`。NavDP 上游 `bff5eb8857f50e082243fb455d312409daabc3aa` 及作者公开的预训练权重已到位。用旧 MuJoCo 电梯场景的一帧米制 RGB-D 实测 CUDA 推理约 0.24 秒，得到 16 条候选，每条 24 个路点。推理网络无缺失权重，原权重另含四个推理未用的辅助头参数。 [4080 推理回执](../runs/20261124_p1_rgbd_nav_4080_001/policy-smoke.json)

4080 上已用原厂 T1-V2 模型的双轮与旧简化电梯场景完成 NavDP 闭环。实时 640×480 RGB-D 持续生成轨迹，执行 2,800 个物理步，从 `(0.95, 0.0)` 穿过 `x=2.15` 的 1 米门洞，全程无非地面穿透碰撞。当模型停止给出可走轨迹时到达 `(2.876, -0.035)`，距目标 `(3.4, 0.0)` 仍 0.525 米，未满足该趟 0.25 米范围。19 项 T1 原厂模型文件远程 SHA-256 逐项一致。 [双视角](../runs/20261124_p1_rgbd_nav_4080_001/dual-view.mp4) · [轨迹回执](../runs/20261124_p1_rgbd_nav_4080_001/receipt.json) · [资源清单](../runs/20261124_p1_rgbd_nav_4080_001/t1-assets.json)

早期在等待 Scene-N1 授权时，采用 NVIDIA 公共 Office 场景的局部 USD。Isaac Sim 4.2 在驱动 595.99.02 上初始化 Hydra 相机渲染段错误。切换到 Isaac Sim 6.2.0 专用环境后，保持主机驱动，取得同分辨率彩色图与光轴米制深度，并接入同一个 NavDP 服务。第一趟 Dingo 接触桌台后未到点。第二趟按渲染俯视图改到桌旁通道，恢复该裁切场景的 334 个静态网格碰撞体，实际执行 312 个物理步和 13 次导航规划，无记录到的非支撑接触。模型停止生成可走轨迹时离目标 0.457 米，未进入本轮的 0.35 米范围。52 帧 1280×360 的双视角视频全解码验证，首帧 RGB/深度均为 640×360。 [写实闭环视频](../runs/20261124_p1_rgbd_nav_4080_001/isaac-office-002/dual-view.mp4) · [本次回执](../runs/20261124_p1_rgbd_nav_4080_001/isaac-office-002/receipt.json) · [第一次桌台接触](../runs/20261124_p1_rgbd_nav_4080_001/isaac-office/receipt.json) · [旧版故障](../runs/20261124_p1_rgbd_nav_4080_001/inspect-isaac-aligned.log)

早期办公场景的 Dingo 复跑在 4080 的 `~/lumina-rgbd-nav` 下执行 `bash run-isaac62-trial.sh --scene previews/office-local.usda --static-mesh-root /Root --start -3.55 1.8 .08 --heading -90 --goal -3.55 -.30 --observer -4.05 .36 2.40 20 63 --max-plans 40 --output logs/isaac62-office-replay`。脚本随每次试验启停 NavDP 本地服务。 [Isaac 入口](../tools/sim_nav/isaac_navdp_trial.py) · [T1 MuJoCo 入口](../tools/sim_nav/mujoco_navdp_trial.py)

## 2026-11-24 P2 Q1 狗熊哆嗦毛模仿策略

`20261124_q1_bear_imitation_002` 使用 005 完整物理回放作为示范，并在同一 Q1 模型上离线生成状态偏差修正标签，本机 RTX 4060 完成 450 次监督更新。保存的模型独立输出每个电机目标。无扰动及四种 60 ms 小扰动均跑完 5.6 秒，交叉同拍 10/12，无倒地或非足部触地，双脚站稳。关闭反馈重复两次侧推分别在 2.560 和 2.774 秒倒地。对同一模型独立回放的两例逐步一致。舞步仍继承教师第一处交叉偏短的限制，后续可改善教师的首次落脚，再蒸馏和同口径重验。 [模型、视频及验收回执](../runs/20261124_q1_bear_imitation_002/evidence.md)

## 2026-11-24 P2 Q1 狗熊哆嗦毛闭环重规划

本轮改用同一真人参考及 004 电机目标做初值，按交叉步时相增加双脚横向次序、前后错位和手腕轨迹的物理预测评分。选用 `20261124_q1_bear_refine_005`，三组交叉均出现，与参考同拍的交叉帧从 6/12 增至 10/12。足底 RMS 由 4.21 降至 3.94 cm，手腕 RMS 由 8.69 降至 4.45 cm。自由基座完整运行 5.6 秒，无摔倒及非足部触地，末段两脚持续接地。力矩触顶步数从 90 增至 177。最终入口 007 复跑 2,800 步电机目标、位姿、力矩逐值一致。下一项是第一处交叉后半拍的支撑与落脚时序，以及第二处提前进入交叉。 [三段同步视频](../runs/20261124_q1_bear_refine_005/human-old-new.mp4) · [验证及复跑入口](../runs/20261124_q1_bear_refine_005/evidence.md)

## 2026-11-24 P2 Q1 狗熊哆嗦毛 PPO 训练

运行 `20261124_q1_bear_ppo_001` 的 PPO 训练已按损失走势停在第 525 轮检查点，离线舞步验收未通过。RTX 4060 并行 512 个环境，各阶段合计 716 次 PPO 更新，8,798,208 个控制步。奖励加重双踝位置、左右脚交叉、摆腕和骨盆跟踪。试过关节目标、参考关节目标修正量及追加骨盆位置误差和机身线速度。最后分支的价值损失中位数四个 50 轮窗口从 0.1721 升至 0.2808，末段为 0.27805。PPO 450、500、525 在固定起点分别 2.20、2.06、2.04 秒摔倒，均无交叉帧。004 MPC 可执行完整 5.6 秒，后两组交叉可见，仍漏第一组。若继续 P2 舞步，从第一组交叉支撑下的实际机身位移和落脚误差入手，沿同一参考与回放验收。 [本轮回执](../runs/20261124_q1_bear_ppo_001/evidence.md) · [训练入口和复跑](HUMAN_DANCE_SIM.md#2026-11-24-q1-狗熊哆嗦毛-ppo)

## 2026-11-24 P2 双机舞步连续原帧复跑

用户要求两个智能体并行复跑，沿用 T1 Pro 原版闪身步、Q1 狗熊哆嗦毛和真人输入。仿真先保留原幅度，出现实际失败后局部修改。对齐每个原始帧时间戳，检查交叉、宽站及跟脚连续片段。T1 原幅度试验在 3.096 秒失稳，复跑补上观察到的轮地支撑，完整持续 8.0 秒。相对上版横向误差 25.9→19.4 mm，末速 48.2→26.6 mm/s。四次跨开峰值最大时差 67→100 ms，力矩触顶步数 37→176。Q1 解除固定脚间距与全局压幅，并按真人两脚前后次序修正实际观察到的重叠。试验 004 完整持续 5.6 秒，足底跟踪均方根 6.9→4.2 cm，首次交叉仍漏拍。两版独立重放的 6800 步位姿及力矩误差均为零。 [更新的对照视频与复跑命令](HUMAN_DANCE_SIM.md#2026-11-24-连续原帧与局部接触修正) · [验收](../runs/20261124_q1_human_bear_004/parent-acceptance.json)

下一项是依据两段原片时序改善 T1 支撑轮跟脚期间的侧移、Q1 第一处交叉及落脚后过渡，再考虑训练。仿真质量按原动作顺序、支撑、幅度、抖动和收步复验。

## 2026-11-23 P2 真人示范到 T1 Pro 闪身步与 Q1 狗熊哆嗦毛

同一公开视频直接提取两段人体动作，无 G1 轨迹输入。T1 Pro 自由双轮接触模型跑完 7.2 秒原版闪身步和 0.8 秒收尾，四次跨开峰值与真人最大差 67 ms，横移范围 33.4 cm。无倒地或其他部位触地，最后 0.25 秒双轮接地、平均余速 4.8 cm/s。Q1 跑完 4.0 秒狗熊哆嗦毛片段、0.8 秒自编收势及 0.8 秒物理收稳，无倒地或非足部触地，末段双脚接地，平均骨盆速度 1.7 cm/s。Q1 落脚误差均方根 6.6 cm、峰值 21.6 cm。 [两个视频与复跑入口](HUMAN_DANCE_SIM.md) · [两趟电机指令独立重放](../runs/20261123_t1_q1_shanshenbu_001/independent-verification.json)

本轮均为离线采样式 MPC。T1 采用原厂 T1-V2 资产的双轮支撑形态，试验 002 将电机触顶步数从 1202 降至 37。Q1 用原厂 V3 模型，横向位移和抬脚量取人体单目估计的 72%，其中 0.8 秒站姿过渡为自编。下一项按需要缩小 T1 末速、Q1 快速落脚误差后再开展训练。 [T1 试验](../runs/20261123_t1_human_shanshenbu_002/receipt.json) · [Q1 试验](../runs/20261123_q1_human_bear_001/evidence.md)

## 2026-11-23 P2 启元 Q1 闪身步仿真

用户已明确后续不用 G1 轨迹，并询问从零制作办法。新参考待从 Q1 原厂模型、足地接触顺序、落脚点和关节限位直接生成。首个验证动作可用单侧跨步、跟脚和双脚停稳，再加入腾空与上身节奏。下列回执和训练参考来自此前的 G1 重定向试验。

离线验证 `20261123_q1_shanshenbu_002`。启元 Q1 V3.0 在 MuJoCo 自由基座仿真完成公开标准版「闪身步」7.2 秒及 0.8 秒收步。采用原厂模型和原厂力矩上限，由采样式 MPC 输出关节 PD 目标。记录 3 次双脚同时离地、无倒地或非足部触地。最后 0.25 秒双脚持续接地，骨盆平均速度为 0.0128 m/s。4000 步电机指令独立重放的位姿差为零。PD 对照约 1.00 秒倾倒。 [实现与运行入口](Q1_SHANSHENBU_SIM.md) · [仿真视频](../runs/20261123_q1_shanshenbu_002/q1_shanshenbu_physics.mp4) · [物理回执](../runs/20261123_q1_shanshenbu_002/mpc_receipt.json) · [重放校验](../runs/20261123_q1_shanshenbu_002/verification.json)

此前的 50 Hz 参考已通过官方入口转换并读回 359 帧，本机采样式 MPC 解算耗时 74.6 秒。自行生成的 Q1 轨迹完成动力学验证后，可送入同一原厂训练入口 `Q1-Tracking-No-State-Estimation`。 [历史 50 Hz 参考](../runs/20261123_q1_shanshenbu_001/q1_shanshenbu_50hz.npz)

## 2026-11-24 P4 多人语音指令规则评审稿

已整理多人发令的规则草案，覆盖唤醒和正文归属、重叠时排序、重复和改口、执行中调整、停稳、人脸与音频异常及会话恢复。下一步根据评审结论确认规则，再对照既有工作台入口和现场音视频回执验证。 [规则评审稿](ACTIVE_LISTENING_RULES_DRAFT.md)

已整理给接手同学的开发交接，包含 Windows 回放与现场入口、模型依赖、成功与失败证据、真机只读项目及验收顺序。 [开发交接](ACTIVE_LISTENING_HANDOFF.md)

主动倾听源码、专项测试和规则已同步至私有 GitHub 的 `main`，代码基线 `cf0e919444ee70ed8afb4a406c05ab567af41a0a`。38 项专项测试通过。随后发布含仓库地址、获取命令和本机证据说明的交接文档，提交 `4c17656d7169a26b16e1567e550da4a6cb615b1d`。两次均读回远端分支和文件对象核对。运行产物留在本机。 [代码提交](https://github.com/1lumiao/lumina-t1-pro-project/commit/cf0e919444ee70ed8afb4a406c05ab567af41a0a) · [GitHub 交接文档](https://github.com/1lumiao/lumina-t1-pro-project/blob/main/docs/ACTIVE_LISTENING_HANDOFF.md)

## 2026-11-24 P4 ESPN 分屏辩论右侧目标

回放 `20261124_p4_espn_right_001` 使用 Google 论文演示页发布的 18.00 秒 ESPN 原始混音。固定 `-TargetX 0.75 -Language en` 后，450 帧均选择右侧轨迹 1，提取音轨 17.84 秒。导出视频完整解码通过，画面流哈希与输入一致。与作者发布的分离版本对照，提取转写保留右侧发言，仍有错词。画面底部球员小图也被现有人脸检测器识别为候选。 [源视频](https://looking-to-listen.github.io/supplemental/audio_visual/espn/CGUpPyA48jE_orig.mp4) · [提取回执](../runs/20261124_p4_espn_right_001/fixed-right/receipt.json) · [提取视频](../runs/20261124_p4_espn_right_001/fixed-right/target-video.mp4)

同一混音用 `-Cue Who -Language en` 回放。两个分析窗报告归属不清，最终触发一次，正确归到右侧轨迹 1，转写为 `Who doesn't know that?`。词起点 13.40 秒，到首次确认约 17.91 秒。该结果用于英语分屏回放验证。后续原定现场普通话验收与真机读回照旧。 [唤醒回执](../runs/20261124_p4_espn_right_001/wake-who.json) · [作者分离输出转写](../runs/20261124_p4_espn_right_001/author-output-asr.json)

复核播放版，MoMuSE 浮点 WAV 最后约一秒出现 3.90 倍满幅峰值，原 MP4 解码也越过满幅。重新导出播放版时加峰值限制，48 kHz 解码峰值为满幅的 0.8545 倍，画面流哈希一致，前 16 秒与原提取音轨的互相关峰值位于零延迟。用作者发布的分离结果对照，原 WAV 与作者左侧输出相似度下降，与右侧输出的相似度也下降，转写差异也已在原 WAV 上观察到。作者分离输出用于对照，不作为干净真值。 [修正播放版](../runs/20261124_p4_espn_right_001/fixed-right/target-video-limited.mp4) · [播放和波形核验](../runs/20261124_p4_espn_right_001/playback-audit.json)

将 Google 预先发布的 Speaker A/B 分离音轨按已知左右位置接入现有回放的唤醒识别，固定词 `Who`，保留原 ESPN 画面并预设两条音轨与人物轨迹的映射。只触发一次，归属右侧轨迹 1，转写 `Who doesn't know that?`，各窗口无归属冲突。首个命中窗口结束于素材 14.12 秒，本窗识别耗时 0.77 秒，带画面回放的确认耗时约 9.23 秒。本轮测到的是已分离音轨接唤醒，尚未取得 Google 官方可运行模型权重。 [唤醒回执](../runs/20261124_p4_espn_right_001/google-output-wake-who.json) · [音轨来源与逐窗读回](../runs/20261124_p4_espn_right_001/google-output-wake-inputs.json)

已用 Google 的右侧分离音轨导出 18 秒回执标注视频，从源片 14.12 秒起显示右侧框和识别文字。已核对命中前后的画面、完整解码和音轨。 [唤醒标注视频](../runs/20261124_p4_espn_right_001/google-wake-who-preview.mp4)

另导出同一 10.0–15.6 秒片段的对照，依次播放原始混音和 Google 已分离的右侧音轨。两段各 5.6 秒，经完整解码并核对相同画面和切换标签。 [原混音与右侧音轨对照](../runs/20261124_p4_espn_right_001/google-wake-who-mix-comparison.mp4)

## 2026-11-24 P4 MoMuSE 作者双人样本 video3

回放 `20261124_p4_momuse_official_video3_001` 使用作者演示页原样发布的 `video3/mix.mp4`。固定 `-TargetX 0.25 -Language en` 后，208 帧均选中左侧轨迹 2。与作者左侧 `Target_1.mp4` 在共同的 133,004 个样本上比较，SI-SNR 从混音的 −4.81 dB 提高到 9.85 dB。已导出原画面配左侧提取声的 8.33 秒 MP4，完整解码通过，画面流哈希与输入一致。 [作者演示](https://mrjunjieli.github.io/demo_page/MoMuSE/index.html) · [衡量结果](../runs/20261124_p4_momuse_official_video3_001/fixed-left-score.json) · [提取视频](../runs/20261124_p4_momuse_official_video3_001/fixed-left/target-video.mp4)

同一混音再以 `-Cue We -Language en` 回放。触发 2 次，均归属左侧轨迹 2。首次确认在识别词起点后约 6.08 秒，第二次转写仍有否定词错误。该试次验证一段作者公开演示样本的分离与英语触发。下一项仍按实际条件验收两位真人的普通话重叠发指令。 [唤醒回执](../runs/20261124_p4_momuse_official_video3_001/wake-we.json)

## 2026-11-24 P4 普通话双人重叠朗读

回放 `20261124_p4_mandarin_overlap_001` 使用 ActiveExtract §2.1.1 的前 30 秒 `Mixture`，源 MP4 SHA256 为 `65bc4b2877bfde02e8ad837071cf8ea006da5fa2f3d397a38e60a6e444f977a0`。先以 `-TargetX 0.25 -Language zh` 固定画面左侧。750 帧均选中左侧轨迹 1，输出 30 秒单声道 16 kHz WAV。转写能辨认左侧朗读的大意，存在串音和错字。 [作者视频](https://activeextract.github.io/video/FullyOverlapp.mp4) · [提取回执](../runs/20261124_p4_mandarin_overlap_001/fixed-left/receipt.json) · [提取音频](../runs/20261124_p4_mandarin_overlap_001/fixed-left/target.wav)

已导出同一画面的原始混音与左侧提取音轨对照。左侧版完整解码成功，画面流 SHA256 与混音片段一致，两路均从 0 秒开始。 [左侧提取视频](../runs/20261124_p4_mandarin_overlap_001/fixed-left/target-video.mp4) · [原始混音片段](../runs/20261124_p4_mandarin_overlap_001/mixture-0-30s.mp4)

随后同一混音以 `-Cue 李光头 -Language zh` 回放。正常入口和诊断复跑均跟踪两人，触发次数为 0。诊断中左侧转写出现「离光头」「跌光头」「李光徒」等，两个候选轨都未输出准确的触发词。原始素材为公开朗读录制。待真人现场执行原验收，真机接口读回按现场授权。 [唤醒回执](../runs/20261124_p4_mandarin_overlap_001/wake-li-guang-tou.json) · [逐轨迹转写](../runs/20261124_p4_mandarin_overlap_001/wake-track-transcripts.json)

## 2026-11-24 P4 五人重叠语音单词触发

Windows 回放 `20261124_p4_oxford_five_speaker_001` 使用牛津大学 VGG 的 20 秒五人分屏混音。每趟用 `-Cue` 指定一个源视频里的英文词。两趟均跟踪到五人。`Almost` 由右数第二位说出，未触发，复跑的五条候选轨转写均未出现该词。根据候选轨结果另选 `Okay` 复跑，触发一次并正确归属到最左侧的轨迹 3。从识别词起点到首次确认约 17.1 秒，正文与作者参考轨存在明显差异。实际回执送入 Tk 预览验证生成最左侧绿框及对应文字。 [作者样本](https://www.robots.ox.ac.uk/~vgg/demo/theconversation/demos/mvlrs/37/demo.html) · [Almost 回执](../runs/20261124_p4_oxford_five_speaker_001/headless.json) · [逐轨迹转写](../runs/20261124_p4_oxford_five_speaker_001/track-transcripts.json) · [Okay 回执](../runs/20261124_p4_oxford_five_speaker_001/okay.json) · [预览核验](../runs/20261124_p4_oxford_five_speaker_001/okay-preview-validation.json)

此轮只改回放启动参数。五人重叠条件下触发、文字和延迟均尚不稳定。下一项仍按现场条件验证真人双人中文重叠，板端读回需现场授权。

## 2026-11-24 P4 双人中文现场试用准备

已从 Windows 正常入口重新打开「元仔主动倾听」，等待两位现场参与者点「开始」。下一项是两人持续同框并同时说中文，左侧发「元仔，取外卖」，右侧再发「元仔，回工位」。现场核对左右人物编号、绿框及转写，停止后读回本趟归属、约略确认耗时和停止状态。既有英文回放、双设备读回及独立中文候选轨证据见下节。 [现场步骤和回执](ACTIVE_LISTENING.md#windows-现场监听)

从文章第 03 节和 MoMuSE §3.3 核对了说话人表征记忆。已整理原厂 ASR 结果与召回入口、8 声道 PCM、相机时间戳及 MoMuSE 的职责。板端仍需现场授权读回方位接口、音视频时基、原厂 ASR 的输入与事件契约，以及推理资源，然后做只识别的真机双人试验。 [真机接口](ACTIVE_LISTENING.md#真机语音接口与读回项目) · [说话人记忆](ACTIVE_LISTENING.md#讲座中的-memory-bank)

## 2026-11-23 P4 Windows 摄像头与麦克风现场监听

`tools/run_active_listening_live.ps1` 打开实时预览。两人初始均用灰框，按下「开始」后分别跟踪并提取两人的语音。识别到「元仔」和指令正文时，绿框与最新指令一起更新。另一人随后发出指令时可以原地切换。「元仔」为本次设置，可用 `-Cue` 改。每条轨迹沿用 MoMuSE 论文的 1 秒初始化、2.7 秒上下文、0.2 秒步进和 0.7 记忆更新阈值，跨窗口复用已提取数据。点「停止」释放设备并生成文字和时间回执。 [操作入口](ACTIVE_LISTENING.md#windows-现场监听)

验证 `20261123_p4_active_listening_live_001`。电脑摄像头与内置麦克风同开读出 25 帧 1280×720 和 21,104 个 16 kHz 样本。作者双人同期混音通过现场程序的回放入口完成轨迹 1→2 归属切换，两个触发分别在其开头约 5.8 秒和 4.3 秒后首次确认，个别正文用词有识别偏差。中文合成语音验证了左发指令、右发指令和纯聊天三种情况。原离线 `-Demo` 的目标 WAV 与用户上一趟逐字节相同。 [双设备读回](../runs/20261123_p4_active_listening_live_001/device-smoke.json) · [双人回放](../runs/20261123_p4_active_listening_live_001/replay-final.json) · [中文单项](../runs/20261123_p4_active_listening_live_001/mandarin-gpu.json) · [离线入口回归](../runs/20261123_p4_active_listening_live_001/offline-regression/receipt.json)

同一英文回放经实际 Tk 窗口核对绿框和文字同时从人物 1 切到人物 2。CUDA 环境 36 项主动倾听专项测试通过。基础环境的 140 项 unittest 中 137 项通过，3 项新增 MoMuSE 测试因该环境的 PyTorch DLL 加载失败而跳过，已在 CUDA 环境通过。直接在 CUDA 环境运行全项目发现其中缺少其他模块测试所需的 pytest。Windows 现场窗口已打开并等待用户点「开始」。现场代码保存在本机共享索引，源文件和归档副本逐项 SHA-256 一致。 [窗口回放](../runs/20261123_p4_active_listening_live_001/ui-verified.json) · [窗口启动](../runs/20261123_p4_active_listening_live_001/launch.json) · [专项测试](../runs/20261123_p4_active_listening_live_001/torch-gpu-tests.txt) · [基础回归](../runs/20261123_p4_active_listening_live_001/tests.txt) · [归档核验](../runs/20261123_p4_active_listening_live_001/code-provenance.json)

下一项由两人对本机摄像头和麦克风现场试说「元仔，取外卖」与「元仔，回工位」，两人原地交换发指令者，按当次显示和停止回执核对归属、转写及等待。元仔板端的主动倾听与语音召回联调待现场授权和设备契约读回。

## 2026-11-23 P4 Windows 主动倾听本机程序

自动选人、MoMuSE 目标提取与本地 Whisper 转写已从 `tools/run_active_listening.ps1` 接通。输入带混音的同期多人视频，保存目标 WAV、逐轨迹分段与原时间戳。MoMuSE 权重和论文参数沿用。上游未给出的视觉阈值和 Whisper 接入由本机实现并记录。基线 `20261123_p4_active_listening_002` 含 8 个目标用例和 1 个无人脸用例，`20261123_p4_active_listening_003` 复验换人预备、常规演示与无人脸分支，最终 116 项本机回归通过。 [本机入口](ACTIVE_LISTENING.md) · [九个用例评分](../runs/20261123_p4_active_listening_002/20261123_p4_active_listening_002-score.json) · [当前源码核验](../runs/20261123_p4_active_listening_003/code-provenance.json) · [回归](../runs/20261123_p4_active_listening_003/tests.txt)

同一混音交换人物位置后取得不同目标，短时重新见到跟踪人时保留同一记忆，两人都被遮挡时继续提取原目标。针对 2.16 秒提前换人的串音，用已连续看到的新目标前 25 帧独立建立首窗，新目标段由 −3.82 dB 提高到 10.28 dB。2.16、6.96 秒的切换时刻和之前的输出逐样本一致，两位目标各自转写。现为 Windows 离线文件入口。TS-Encoder 原始权重和配置仍待取得。 [提前换人](../runs/20261123_p4_active_listening_003/center-left-loss/receipt.json) · [后段换人](../runs/20261123_p4_active_listening_003/center-left-switch/receipt.json)

用户明确最终部署在元仔上。先用现成演示或同一台设备录下的中文多人视频验证选人和转写。SDK 已提供板端 PulseAudio 原始麦克风录制契约（48 kHz、8 通道，包括回采和麦克），现有示教语音召回读取原厂 ASR 文本。真机下一项是按现场授权核对原始麦克风流、现有相机的帧率和时钟，以及板端推理支持。用这组读回决定实时输入适配和推理部署，再从元仔做只识别的多人试验。当前未验证板端主动倾听。 [原厂录音契约](../references/factory/sdk/接口说明.md#2215-tcp音频录制) · [现有语音召回入口](../src/lumina/t1_teaching_voice.py)

用户在本机 PowerShell 运行 `-Demo`，回执 `20261123_194921_293671_p4_active_listening` 为 `completed`。14.24 秒双人视频耗时 17.16 秒，从开头选中画面中心的 1 号人物，两段英文转写均归同一轨迹，目标 WAV 和转写文件已生成。 [本次演示回执](../runs/20261123_194921_293671_p4_active_listening/receipt.json)

用该趟的原画面、逐帧选择框和实际输出 WAV 导出了 28.48 秒对比视频。前 14.24 秒为原始混音，后 14.24 秒为提取结果。已检查两段画面和音轨对应关系。 [可播放对比](../runs/20261123_194921_293671_p4_active_listening/demo-comparison.mp4)

在同一演示输入使用 `-TargetX 0.17` 重新运行，确认锁定画面左侧 2 号人物并输出两段英文转写。与作者参考音频对照，提取结果对左侧人物的 SI-SNR 为 9.64 dB，对另一人物为 −27.06 dB。 [左边人物对比视频](../runs/20261123_p4_active_listening_demo_left/left-person-comparison.mp4) · [本次回执](../runs/20261123_p4_active_listening_demo_left/receipt.json)

用户提出两人都在画面内时，应随发指令的人切换。当前演示可按画面位置选人，并在已选目标持续不可见时切换。原厂 `AsrResult` 有时间戳、识别文本和事件编号，无说话人轨迹。下一项为同期音频窗口和人脸轨迹增加指令归属，用同团队 TalkNet 的视听说话活动检测定位候选人，重叠时核对哪条提取音轨包含本次触发词或有效指令。保留 MoMuSE 及按轨迹转写，术语和实现以实际验收为准。 [原厂语音结果定义](../references/factory/sdk/aimdk_msgs/agent/msg/AsrResult.msg) · [TalkNet](https://arxiv.org/abs/2107.06592) · [关键词引导提取](https://arxiv.org/abs/2602.07977)

## 2026-11-23 P4 主动倾听与 MoMuSE 本机回放

沿用同团队公开的 MoMuSE 模型和权重，对照论文 §3.3、§4.1–4.2 在本机实现 1 秒初始化、2.7 秒滑窗、0.2 秒步进及说话人表征记忆。两段作者双人混音分别指定两个人脸轨迹，每个目标各回放完整画面以及保留首秒画面两种输入。四路视觉中断后，相对同段混音的 SI-SNR 增益为 10.19–17.83 dB。RTX 4060 Laptop GPU 实测每次回放的步进耗时中位数为 67.7–76.7 ms。 [技术路线和运行入口](ACTIVE_LISTENING.md) · [本机回执 001](../runs/20261123_p4_momuse_local_001/receipt.json) · [本机回执 002](../runs/20261123_p4_momuse_local_002/receipt.json)

本机输入为同步混音与已选定的脸部轨迹，输出为目标音频。尚未接入工作台实时双路输入、自动选人与切换或语音识别。下一项可用同刻录下的本机多人音视频验证目标跟踪和选人输入，再按 P4 现有入口联调识别。TS-Encoder 演讲结果的正式公开权重、配置和对应实验尚待确认。

## 2026-11-26 VLN 课件元仔案例衔接版

第 7 页用机载画面交代启元 T1 Pro「元仔」的过门右转任务，第 16 页接着算第二次门前停靠的坐标。第 70–76 页用同一任务页眉串起门口几何、示教视角与实机执行。第 53–54 页明确 Isaac Sim 使用轮式模型执行送袋回合。按用户截图删去原第 98 页「启元 T1 上的系统分工」，实机章从机载观测与导航接口讲起，新第 102–112 页用「元仔的取外卖返程」页眉串起现场、路线和交接。重排页码后共 120 页，本机导出核对 38 页，文本无越界，课件包检查通过。后续试讲从第 7、16、70 和 98 页核对各案例的引入。 [课件](<../ppt/第3讲 视觉语言导航（元仔案例衔接版）.pptx>) · [提示词](<../ppt/第3讲 VLN课件重制提示词.txt>) · [过门右转记录](../runs/board_20261112_121122_teaching_b2b1577a/execution-evidence.json) · [返程轨迹](../runs/20261122_p1_doorway_follow_001/return-door-tracks.png)

## 2026-11-26 VLN 课件 Isaac 仿真衔接版

第 53 页承接前面的 nDTW 路线评测，用原指令和编号轨迹图对应前台接袋、打印机观察、会议室门口的条件分支和室内交付点。第 54 页用 023 双视角回放解释持袋、过坡、到点与接收支架承重这几项执行结果，注明门开和蓝盒在位为回放输入，并引出下一节闭环策略。已导出核对两页图文，文本无越界，课件包通过检查。全套 121 页中仅这两页的内容部件改变，轨迹和动图沿用 023 原素材。后续试讲以衔接版的第 52–55 页为仿真与模型章的过渡。 [课件](<../ppt/第3讲 视觉语言导航（Isaac 仿真衔接版）.pptx>) · [提示词](<../ppt/第3讲 VLN课件重制提示词.txt>) · [023 试验结果](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-023/receipt.json)

## 2026-11-26 VLN 课件 Isaac 仿真更新版

按用户指定，将第 53–54 页换成 Isaac Sim 023 版。第 53 页用实际轨迹说明从前台经打印机、横廊到新会议室的路线。第 54 页内嵌双视角动图，节选通过坡道、停稳和支架承重后松手的过程。该仿真采用预编排路线，门开和蓝盒在位为给定条件。课件共 121 页，仅更新这两页。已在本机演示软件导出并检查两页排版，课件包检查通过，内嵌动图核对为 197 帧循环动画。后续试讲可用完整录像回看前台接袋和打印机段。 [课件](<../ppt/第3讲 视觉语言导航（Isaac 仿真更新版）.pptx>) · [提示词](<../ppt/第3讲 VLN课件重制提示词.txt>) · [023 仿真结果](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-023/receipt.json) · [完整双视角录像](../runs/20261124_p1_p2_p3_p5_pyrua_room_002/isaac72/relayout-open-023/wall-clock-source.mp4)

## 2026-11-26 VLN 课件原理与算例修订版

调整 33 页。第 16 页补机身位移旋转后得到的地图增量，第 48–51 页用同一路线对照 SR、SPL 和 nDTW 并演示配对，第 68 页依指令与通行约束筛选动作。第 69–70 页改用可编辑图，分别讲到门前才可以停止、穿行目标要设在门后。第 72 页用俯视图对应停靠位姿公式，第 74–76 页补过门与右转的阶段判据。位置与朝向误差沿用原有实测数据并补代入。媒体、母版和页序沿用课堂表述版。在 PowerPoint 逐页导出 121 页，文本无越界，相关公式与算例已核对。 [新版课件](<../ppt/第3讲 视觉语言导航（原理与算例修订版）.pptx>) · [制作提示词](<../ppt/第3讲 VLN课件重制提示词.txt>)

## 2026-11-24 VLN 课件课堂表述修订版

从 LaTeX 公式版逐页审阅 121 页，修改 59 页的标题、正文、图注和流程框。第 74 页用连续画面讲靠近后门洞边界变得难辨，第 75–76 页分开解释停靠、过门和通行空间。第 102、108–115 页改用导航机制、轨迹现象和交接条件讲部署与返程。校正第 16、111 页中的行内位姿公式文字转义。母版、媒体及章节顺序保持原样，第 53–54 页只改写说明。已在 PowerPoint 导出 121 页，文本无越界。 [修订课件](<../ppt/第3讲 视觉语言导航（课堂表述修订版）.pptx>) · [制作提示词](<../ppt/第3讲 VLN课件重制提示词.txt>)

## 2026-11-24 VLN 课件 LaTeX 公式版

扫描 121 页后重排涉及公式的 24 页，公式、代入值和图中计算以原生数学对象保存。第 25 页为曲率分式，第 51 页修复 nDTW 指数项的多余空槽，第 68 页修正最大化算子，第 71 页校核齐次向量括号。PowerPoint 逐页导出，核对空框、裸命令和文字边界。沿用教学顺序版本的母版、图片和回放。 [课件](<../ppt/第3讲 视觉语言导航（LaTeX 公式版）.pptx>) · [提示词](<../ppt/第3讲 VLN课件重制提示词.txt>)

## 2026-11-24 VLN 课件课堂顺序修订版

按试讲反馈调整案例引入顺序。第 39 页用同一厨房路线讲两种基准动作，第 53–54 页放成一组讲元仔的 MuJoCo 重建。第 69 页讲完双门算例后，第 70–76 页集中讲开口定位、位姿、机载画面和阶段回执。取外卖返程集中在第 103–113 页，桌边目标和位置、朝向误差使用同一趟回执。第 93、101 页更正 NaVILA 的演示平台为加速进化 Booster T1，比较实际运动接口。PowerPoint 已导出核对 121 页，母版、6 张表、2 段动图和无讲者备注已核验。后续根据试讲反馈定位具体过渡。 [课件](<../ppt/第3讲 视觉语言导航（课堂顺序修订版）.pptx>) · [提示词](<../ppt/第3讲 VLN课件重制提示词.txt>) · [NaVILA 作者页](https://navila-bot.github.io/) · [返程执行记录](../runs/dialogue_20261122_184412_teaching_89d6d4f5/board-readback/execution-evidence.json)

## 2026-11-24 VLN 课件启元案例贯通版

完成 121 页课件和配套提示词。第 16 页用过门右转记录换算机身到地图的目标位姿，第 38 页对齐 R2R、VLN-CE 与元仔的动作接口，第 47–48 页将同一示教重建为仿真并核对阶段关卡，第 60 页将真机连续帧对应到两次停靠请求，第 94–95 页比较四项研究输出和实机分层接口，第 103、107、109–112 页用同一桌边目标、原厂回执和过门轨迹区分目标绑定、跟踪中止与交接完成。证据来自归档，不涉及新增真机执行。在 PowerPoint 打开并导出 121 页，文本均在边界内；保留原母版、6 张表和 2 段内嵌动图。后续按试讲反馈调整。 [课件](<../ppt/第3讲 视觉语言导航（启元案例贯通版）.pptx>) · [制作提示词](<../ppt/第3讲 VLN课件重制提示词.txt>) · [右转记录](../runs/board_20261112_121122_teaching_b2b1577a/result.json) · [仿真协议](../runs/20261112_p5_elevator_model_benchmark_001/protocol.json) · [返程回执](../runs/dialogue_20261122_184412_teaching_89d6d4f5/board-readback/execution-evidence.json)

## 2026-11-23 VLN 课件学术图文完整版

根据试讲反馈完成 110 页课件。三个并行模块分别核对导航基础、仿真评测及模型研究的原始图与文献，实机章节使用元仔既有机载录像、地图与到位证据。第 28 页展示 R2R 回合，第 32 页包含两种仿真对照动图，第 70 页展示 DUET 原论文图 4，第 97–98 页是元仔机载回放和过门对照。保留原课件母版，逐页在 PowerPoint 导出核对，6 张表用于实验数据。当前为试讲稿，后续按授课反馈修订。 [完整版](<../ppt/第3讲 视觉语言导航（学术图文完整版）.pptx>) · [更新后的提示词](<../ppt/第3讲 VLN课件重制提示词.txt>)

## 2026-11-23 VLN 课件试讲版

已按《第3讲 导航大模型》母版制作 41 页学术课件。正文覆盖导航基础、R2R 与 VLN-CE 仿真、VLM 决策、代表性方法和元仔部署。第 15 页为仿真对照回放，第 35 页为机载门口回放，第 36 页为三趟实测轨迹。两段回放为内嵌动图，文件已在 PowerPoint 重新打开并逐页导出核对。后续按试讲反馈调整。原试讲稿《第3讲 视觉语言导航（基础仿真研究与实机部署）.pptx》（已被后续修订版替换） · [制作提示词](<../ppt/第3讲 VLN课件重制提示词.txt>)

---

## 历史状态归档

2026-11-05 至 2026-11-22 的历史记录已完整归档至 [历史状态归档（2026-11-05 至 2026-11-22）](history/STATUS_ARCHIVE_20261105_20261122.md)。
