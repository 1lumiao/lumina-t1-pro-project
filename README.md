# Lumina：启元 T1 一次示教、自主学习与长程记忆

目标为启元 T1「元仔」从一次示教视频拆解任务、生成可执行程序，并保存可重启恢复的任务记忆。Codex 在学习阶段编写程序。执行阶段由程序调用板端已有的定位、规划、避障、动作和观测能力，根据回执推进，目标是无需 Codex 接手。以后通过语音或对话召回任务。具体任务由示教决定，「88」视频里的跑腿路线是应用示例。执行技能优先采用原厂能力。

- [新 Windows 电脑安装与工作台启动](docs/TEACHING_WORKBENCH.md#新-windows-电脑首次使用)
- [给接手人的示教操作流程](docs/TEACHING_HANDOFF.md)
- [Codex 控制与地图核验交接](docs/HANDOFF_CONTROL.md)
- [Codex 真机直接控制](docs/TEACHING_WORKBENCH.md#codex-直接控制)
- [项目实施计划](docs/PROJECT_PLAN.md)
- [最近交接、当前状态与下一步](docs/STATUS.md)
- [主动倾听本机程序与技术路线](docs/ACTIVE_LISTENING.md)
- [主动倾听开发交接](docs/ACTIVE_LISTENING_HANDOFF.md)
- [本机 Codex 示教学习与任务执行](docs/TEACHING_WORKBENCH.md#本机-codex-对话执行)
- [示教工作台启动与检查](docs/TEACHING_WORKBENCH.md)
- [地图工作台与原厂导航](docs/T1_MAP_WORKBENCH.md)
- [Isaac Sim 示教导航仿真](docs/STATUS.md#2026-11-24-p1p3-4080-写实-rgb-d-导航仿真)
- [T1 Pro 和 Q1 真人舞步仿真](docs/HUMAN_DANCE_SIM.md)
- 视频内容与时间证据（本地项目路径 `runs/20261109_p3_agent_preview_001/evidence.md`）
- [原 BUMBLE 论文复现计划（历史）](docs/history/PROJECT_PLAN_BUMBLE_20261110.md)
- [旧项目复用清单](docs/REUSE_INVENTORY.md)
- [源码与资产审阅](docs/SOURCE_AUDIT.md)
- [八项技能接口映射](docs/SKILL_INTERFACE_MAP.md)
- [原厂接口契约](docs/FACTORY_INTERFACE_CONTRACT.md)
- [定位记录离线检查](docs/LOCALIZATION_RECORD.md)
- [SSH板端只读采集程序](docs/READONLY_CAPTURE.md)
- [Windows端SSH部署与回收](docs/WINDOWS_SSH.md)
- [P3 离线决策回放](docs/P3_REPLAY.md)
- [参考副本来源与 SHA256](references/yuanzai/manifest.json)

`references/yuanzai/` 是筛选后的历史参考副本，包含未验收或已回退的历史记录，不能直接视为可部署版本。实际适配代码后续进入 `src/`，不修改参考副本。
原厂资料原始包保留在根目录 `primebot-t1.zip`；现有 `bumble_translation/` 保留本次视频转写材料，本轮不清理或搬动既有文件。

`third_party/bumble/` 固定为上游commit `4ff5ac0d8475b233179ad71bda82cddbb568f5af`，使用源码快照保存，逐文件哈希见`references/bumble/source-lock.json`；不在这里修改上游代码。

论文参考资产的离线验证使用 `python tools/verify_project.py`，依赖本机归档资产。项目回归使用 `python -m pytest -o "pythonpath=src tools" tests`，按所测模块安装其依赖。两项均在本地运行。

Windows部署预览：`python tools/ssh_readonly.py plan --board brain`，该操作不解密密码或连接设备。当前板端包的统一入口是`configs/readonly_delivery.json`；实际SSH操作与中断回收见WINDOWS_SSH。
