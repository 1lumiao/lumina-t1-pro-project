# 起点不动：条件作用范围修复

真实运行 `20261112_114700_teaching_dbb6cdac` 在起点连续三次建议接近门洞，但均被标为 needs_revision，motion_commands_sent=false，随后取消。目标、地标和位姿核对均为 true；全局 conflicts 却包含“下一阶段尚未到达，但不因此报冲突”的解释。阶段 entry 也因全局终点说明未进入 running。

停靠核对改为四项独立 supported/evidence/conflicts。只将当前动作适用的条件用于放行；final_stop 且准备操作时仍要求下一技能条件。实际目标、地标或位姿存在冲突、缺少依据时仍拒绝。旧格式保持原先的严格冲突检查。阶段起点由本帧 entry 检查确认，阶段结束仍要求真实执行回执、新观测与有序路线完成，不因起点通过而完成任务。

验证证据位于 `runs/20261112_p5_goal_scope_fix_001/`：

- 185 项项目测试通过，含新增 22 项条件作用范围与真实冲突回归。首次未限定 tests 的收集误入外部参考依赖、缺 hypothesis，随后按项目 tests 范围运行；未安装无关依赖。
- 原始失败输入首次真实 DS 回放仍把“不是冲突”的说明放入 landmark_supported.conflicts，记录保存在 goal-replay-initial。进一步明确 supported 与 conflicts 一致性及解释写入 evidence 后，同一原输入真实 API 回放为 ready，耗时 3.922 s。没有按关键词删除冲突或覆盖模型结果。
- 使用原始阶段模型回复回放生产 StageExecution：entry_confirmed=true，exit_confirmed=false。此项是归档回复回放，不是新的视觉推理。
- 本地发布清单 31 文件，语法、相对依赖、运行时导入及 CLI 通过。已部署 `/home/run/.lumina-agent/releases/4f12e58439dce731`，31 文件读回 SHA256 一致，板端语法、运行时/ROS/OpenCV 导入、CLI 与方向计算通过；详见 deployment.json、imports.json 和 entrypoint.json。

本轮不重新启动已取消的运动。上述结果验证本次错误拦截修复，不代表实机路径、停靠精度或完整示教任务已通过；下一步由用户在工作台重新运行原任务，检查实际动作回执与动作后场景。
