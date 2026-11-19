# P0 源码与资产审阅

更新：2026-11-05。运行记录：`runs/20261105_p0_source_audit_001/`。全部为离线静态审阅，没有导入原项目运行代码、反序列化其pickle、安装依赖或连接设备。

## 1. 已固定的资料

| 资料 | 固定状态 | 记录 |
|---|---|---|
| BUMBLE | commit `4ff5ac0d8475b233179ad71bda82cddbb568f5af`，Git tree `993c54e69b71e79fbcc5252c06e6aac5d435d52b` | `references/bumble/source-lock.json` |
| 原项目文件 | 54个文件逐一计算Git blob SHA1并匹配上游树；源码压缩包保留 | `third_party/bumble/`，不是Git工作树，不声称包含Git历史 |
| 原厂资料 | 原始ZIP SHA256固定；提取103个文档、消息、示例和URDF文本 | `references/factory/manifest.json`；该目录不是完整SDK/mesh发布包 |
| 论文 | 用户提供的2410.06237v1原文件及SHA256 | `references/paper/manifest.json` |
| yuanzai | 初始28个参考文件及11个静态导入依赖 | `references/yuanzai/manifest.json`及`dependencies/manifest.json` |
| 实机固件/机载扩展消息 | 未取得本轮实机版本与定义 | 仍待P1只读采集，不能根据SDK目录名推断固件版本 |

此前计划中的`4ff5ac0…`现在已通过GitHub提交元数据确认是commit；真实Git tree为`993c54e…`。两者在锁文件中分开记录。

## 2. 上游可复用范围

36个Python文件均可由当前解释器进行AST语法解析。这只证明语法可解析，不证明其依赖、ROS环境或实际运行通过。

- `bumble/tiago/skills/selector.py`：子任务和技能选择prompt、短/长期历史提示。
- 八项技能文件：参数选择prompt、标记语义与原始技能描述。
- `bumble/tiago/prompters/object_bbox.py`、`direction.py`：SoM与方向提示相关实现。
- `wrappers.py`：GroundingDINO/SAM-HQ封装，模型权重及相关外部仓库仍未准备。
- `rw_eval.py`：任务/指令和试次组织参考，执行器、人工交互和保存方式需审阅适配。

原始资料保持不改；T1实现放`src/`，适配依据和差异单列。

## 3. 已发现的运行与复现差异

1. **ROS与机器人绑定**：原技能直接依赖`rospy`、ROS1 actionlib、move_base、PAL/TIAGo控制和关节配置。不能直接安装原requirements后当作T1可执行环境。T1执行链保持原厂ROS2接口。
2. **打包配置**：上游`setup.py`只保留名称以`src`开头的包，而仓库代码在`bumble/`下。这个静态不一致需要独立环境验证，不在参考目录直接修补。
3. **人工交互**：除了试次开始和结束标注，技能也调用`U.confirm_user`；`OpenDoor`、`PushObsGr`有额外暂停。`UseElevator`在模型楼层解析为空时会要求人工输入。AST中的输入位置详见source-audit，须进一步区分条件分支、执行确认、参数替代与评测标注。
4. **接触反馈**：`use_elevator.py:544`传入`force_z_th=-10.0`，绑定原机器人腕部反馈。这个值及坐标方向不能直接迁到T1关节effort。
5. **地图与姿态**：原项目包含实验楼宇、楼层、地标和TIAGo姿态约定。T1需自己的建筑/楼层/地标配置，原样保留的是任务语义和决策方法。
6. **评测变体**：入口提供`ours`、`llm_baseline`、`ours_no_markers`，并有短期历史与长期历史开关；没有在仓库中找到专门命名的COME入口或完整独立OfflineSkillDataset评测脚本。不能把某个开关直接命名为COME，需要与论文/原COME实现逐项对应。
7. **外部资源**：54个已跟踪文件里未见OfflineSkillDataset目录、地标图片数据集、GSAM模型权重或原始正式评测试次。它们属于待获取资源，不是下载漏失。
8. **长期记忆文件**：原库提供pickle历史样例，本轮仅校验字节完整性；未解包执行。后续按需要审阅格式并使用可检查的数据格式迁移，原样例和T1开发记忆要分开。

## 4. yuanzai依赖审阅结果

初始18个参考Python模块的本地静态导入闭包还需要11个模块：command_stream、depth、factory_mapping、frontiers、local_path、mapping_launch、mapping_slam、motion、push_alignment、push_heading、visual_navigation，均保留原`deepseek_`文件名并单独记录来源。

补齐这些文件只解决静态导入资料缺失，仍不包含原厂运行库、配置、姿态CSV、消息生成结果、HTTP常驻服务、地图或设备标定。`deepseek_spatial_bridge`等旧应用协议不能当作厂家接口。当前参考副本不是可部署包。

## 5. 本阶段待完成

- 完成需求/技能/接口映射（见SKILL_INTERFACE_MAP与FACTORY_INTERFACE_CONTRACT）。
- 首次设备在线后只读记录固件版本、原厂扩展接口定义、实际发布者与地图状态，补完平台锁定。
- 评测前获取原始离线集、COME实现/协议、模型checkpoint可用性及楼宇安排。

P0离线资产与静态审阅可以完成，P0的实机固件锁定仍待设备采集；P1真机退出条件尚未通过。
