# 真人示范到 T1 Pro 和 Q1 的舞步仿真

用户指定 T1 Pro 做原版闪身步，Q1 做狗熊哆嗦毛。两套参考独立从同一个公开教学视频的对应人体片段生成。读取 MediaPipe 单目关键点，用原厂 MJCF 的几何、脚部或轮部接触和关节限位做重定向，再通过采样式 MPC 控制自由基座模型。 [源视频及时间线](../runs/20261123_t1_q1_shanshenbu_001/source-evidence.md)

## 2026-11-24 Q1 拍手续训

在原片 27.4、28.8 秒各核对一次头顶拍手。以 Q1 左右手的原厂碰撞面求双臂姿态，通过物理重规划生成带接触示范，用手部碰撞面间距奖励从原 Q1 MLP 继续训练 150 轮 PPO。新模型无扰动跑满 5.6 秒，两个时段均通过 MuJoCo 接触力验收，交叉时序 10/12。五组短扰动与无扰动回放中四组拍齐，前推漏第一下。 [回放与慢放](../runs/20261124_q1_bear_clap_003/q1-ppo-claps.mp4) · [模型、参考和验收](../runs/20261124_q1_bear_clap_003/evidence.md)

## 2026-11-24 百舸 Q1 MLP + PPO

三张 A800 完成 300 轮 PPO 共 1,106 万个控制步。Actor 为 512–256–128 MLP，每 20 ms 读取当前身体状态和舞步阶段，输出 22 个关节目标修正。先以已验收的同源动作和反馈做监督初始化，再用真实物理仿真执行 PPO 更新。选出的第 200 号模型在相同的五组初始与推力条件下均完成 5.6 秒，交叉帧 10/12。百舸保存所有检查点，本机保留该模型、最后模型和回放。 [回执与链接](../runs/20261124_q1_bear_baige_001/evidence.md)

## 2026-11-24 Q1 模仿训练与反馈验证

用物理验收后的 005 电机目标拟合动作曲线。再对同一 Q1 动力学求局部反馈，用人工状态偏差与教师修正量训练按舞步阶段的线性反馈。训练用本机 RTX 4060。可独立加载的策略文件约定 20 ms 反馈、2 ms 电机目标和同一段参考状态。无扰动及四个小推力场景均实际完成 5.6 秒，并在参考的 12 个交叉帧中匹配 10 个。重复两次侧推时，关闭反馈会跌倒。 [模型、视频与验收](../runs/20261124_q1_bear_imitation_002/evidence.md)

安装环境沿用现有 CUDA PyTorch。下列命令用最终参数复跑，策略验收程序从磁盘模型加载。

```powershell
$run = 'runs/q1_bear_imitation_replay'
New-Item -ItemType Directory -Force -Path $run | Out-Null
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/q1_bear_imitation_sim.py prepare `
  runs/20261124_q1_bear_refine_005/refined-trace.npz "$run/teacher.npz"
$q1PriorPythonPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = 'D:/anaconda3/envs/torch_gpu/Lib/site-packages'
    & .venv/q1-training/Scripts/python.exe tools/q1_dance/train_q1_bear_imitation.py "$run/teacher.npz" $run
} finally {
    $env:PYTHONPATH = $q1PriorPythonPath
}
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/q1_bear_imitation_sim.py evaluate "$run/q1-bear-policy.npz" "$run/replays"
```

## 2026-11-24 Q1 交叉步与摆腕重规划

从原 MPC 004 的可行动作开始，增加随参考时相变化的交叉深度和两脚前后错位目标，以及手腕空间目标。每 40 ms 按当前真实模拟状态重新预测。005 与真人参考同拍的交叉帧为 10/12，三组都有可见交叉，手腕相对骨盆的 RMS 为 4.45 cm，完整执行 5.6 秒并站稳。第一处持续偏短，第二处提前，电机触顶比原版多。默认运行入口 007 与 005 的 2,800 步命令、位姿和力矩逐值一致。 [播放真人、原 MPC 及新版](../runs/20261124_q1_bear_refine_005/human-old-new.mp4) · [指标和复跑](../runs/20261124_q1_bear_refine_005/evidence.md)

## 2026-11-24 Q1 狗熊哆嗦毛 PPO

运行 `20261124_q1_bear_ppo_001` 使用 004 真人重定向参考，经启元的 CSV 转换器生成 239 帧 50 Hz 参考。参考包含四秒真人舞段和约 0.8 秒收势。训练沿用启元的 Q1 V3、原厂电机关节目标、PPO 网络和初始状态随机化。把脚踝世界位置、左右脚的带符号横向间距、相对骨盆的手腕位置和手腕速度分别加入奖励，并提高骨盆位置误差的区分度。动作变化、关节限位和自碰撞代价沿用原厂设置。训练参考补一秒站姿，与舞蹈段一起采样。

本机运行入口在 `tools/q1_dance/train_q1_bear_ppo.py`。以原厂训练仓库 `tmp/q1_shanshenbu/primebot_rl_mjlab` 为工作目录，Python 使用项目 `.venv/q1-training`。`PYTHONPATH` 依次包含原厂仓库、本项目 `.venv/q1-training-compat` 的 TensorDict 0.8.3、现有 CUDA PyTorch 2.7.1 的 `D:/anaconda3/envs/torch_gpu/Lib/site-packages`。`CUDA_VISIBLE_DEVICES=0`，`WARP_CACHE_PATH` 指向 ASCII 路径 `tmp/q1_warp_cache`。当前训练 512 个并行环境，每轮 24 步，每 25 轮保存一个 PyTorch 检查点。启动时调整固定关节限位张量的批次维度，保留原厂限位数值。训练检查点用平台无关的路径原子写入。 [训练入口](../tools/q1_dance/train_q1_bear_ppo.py) · [本轮实际训练日志](../runs/20261124_q1_bear_ppo_001/tuned-cont.log)

检查点由 `tools/q1_dance/replay_q1_bear_ppo.py` 从首帧在原厂 Q1 自由基座物理环境执行 5.6 秒。回放固定起点、关闭随机扰动和自动重置，对比实际双脚和手腕路径。`tools/q1_dance/review_q1_bear_ppo.py` 在 Q1 渲染模型用相同定义核对 PPO 与 MPC 的 30 Hz 足底中心、横向交叉、相对骨盆的手腕和末速。先看真实运动，再结合同一奖励配置下的损失和奖励走势决定是否到平台期。 [回放入口](../tools/q1_dance/replay_q1_bear_ppo.py) · [对照入口](../tools/q1_dance/review_q1_bear_ppo.py)

逐步试验使用同一份参考、物理模型和评分方法。第 75 轮起允许手脚位置偏差后继续采样，由奖励评价纠正效果。随后以 `--reference-offset` 从零训练在参考关节目标上的修正量。第 250 轮的回放在首次交叉附近向后漂移并摔倒，足底相对重定向目标均方根 17.1 cm。MPC 004 同定义为 4.2 cm，完整完成 5.6 秒。第 300 轮训练权重加上两个原厂观测项，分别是相对参考的骨盆位置和机身线速度。用 `append_base_state.py` 给第一层补零连接、扩展归一化统计与优化器状态，从原策略继续训练。该分支回放传入 `--reference-offset --base-state`。 [第 250 轮对照](../runs/20261124_q1_bear_ppo_001/replay/tuned-residual-model_250.json) · [MPC 004 同口径对照](../runs/20261124_q1_bear_ppo_001/mpc-004.json) · [权重衔接工具](../runs/20261124_q1_bear_ppo_001/append_base_state.py)

实际停训时保存第 525 轮检查点。最后分支的价值损失在约 0.28 附近，固定起点评估中的第 450 轮撑到 2.20 秒，第 525 轮在 2.04 秒摔倒。两者都没有实现交叉步。 [训练回执、并排视频和模型](../runs/20261124_q1_bear_ppo_001/evidence.md)

## 2026-11-24 连续原帧与局部接触修正

用户要求仿真先尽量保留原幅度和动作时序，出现实际偏差再修改。逐帧对齐真人、目标和执行时间轴。T1 216 帧和 Q1 120 帧均与原视频解码时间戳对齐，最大误差小于 0.05 ms。动作很快的阶段逐个检查相邻原帧，保留跨出、着地和跟脚的顺序。 [原片时间戳核验](../runs/20261124_q1_human_bear_002/source-timing.json) · [T1 四个关键段](../runs/20261124_t1_human_shanshenbu_001/) · [Q1 原幅度试跑](../runs/20261124_q1_human_bear_002/evidence.md)

T1 第一趟在 3.096 s 失稳，轮足参考与真人宽站期的支撑事件不符。第二趟在同一原片参考上联合求解双轮和机身高度，按足地阶段跟踪轮位。完成 8.0 s，横向误差从 25.9 降至 19.4 mm，起始半秒垂直晃动范围从 26.4 降至 12.1 mm，收尾平均余速从 48.2 降至 26.6 mm/s。四次宽站峰值最大时差从 67 增至 100 ms，电机触顶步数从 37 增至 176。跟脚时支撑轮仍有横向漂移。 [最终物理视频](../runs/20261124_t1_human_shanshenbu_002/free-base-physics.mp4) · [连续时序对照](../runs/20261124_t1_human_shanshenbu_002/time-aligned-review.mp4) · [两版验收](../runs/20261124_t1_human_shanshenbu_002/comparison-verification.json)

Q1 取消固定 9.4 cm 左右足横向间距及 0.72 全局幅度系数。放开后的第一趟定位了 7 帧参考脚部几何重叠，按真人摆动脚前后顺序进行局部三维求解，消除这 7 帧参考重叠。使用实际脚底中心和手臂任务目标的试验 004 执行 5.6 s，单就 4 秒人体区间，足底轨迹误差均方根由旧版 6.9 降至 4.2 cm。运动学参考中有 12 帧脚中心横向越过，实际实现 6 帧，第一次交叉仍漏拍。实际脚部接触步数 76，试验 003 为 183。选择 004 用于查看整体运动，保留 003 作为交叉行为对照。 [004 物理视频](../runs/20261124_q1_human_bear_004/q1-bear-physics.mp4) · [连续时序对照](../runs/20261124_q1_human_bear_004/time-aligned-review.mp4) · [所有 Q1 记录](../runs/20261124_q1_human_bear_004/comparison.json)

最终两趟从原厂模型重新施加 6800 步保存的电机指令，位姿和力矩数据完全复现。 [独立验收](../runs/20261124_q1_human_bear_004/parent-acceptance.json)

```powershell
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/simulate_t1_human_shanshenbu.py runs/20261123_t1_q1_shanshenbu_001/human-landmarks.npz runs/t1_grounded_contact_replay --reference-style grounded-contact --controller support-tracking
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/simulate_q1_human_bear.py runs/20261123_q1_human_bear_001/human-landmarks.npz runs/q1_crossing_replay --task-space
```

## 2026-11-23 首次实现

| 仿真 | 动作参考 | 物理验收 |
| --- | --- | --- |
| T1 Pro 原版闪身步 | 人体 2.50–9.70 s，216 帧 | 7.2 秒动作及 0.8 秒收尾。四次跨开峰值跟真人最大差 67 ms，横移范围 33.4 cm。无倒地和非轮部位触地。最后 0.25 秒双轮持续接地，平均机身余速 4.8 cm/s。双轮同时离地峰值约 7 mm。 [物理视频](../runs/20261123_t1_human_shanshenbu_002/free-base-physics.mp4) · [帧对照](../runs/20261123_t1_human_shanshenbu_002/beat-comparison.json) · [回执](../runs/20261123_t1_human_shanshenbu_002/receipt.json) |
| Q1 狗熊哆嗦毛 | 人体 25.50–29.50 s，120 帧。侧移和抬脚量取单目估计的 72%，另补 0.8 秒收势 | 5.6 秒物理运行，无倒地和非足部触地。末段双脚持续接地，平均骨盆速度 1.7 cm/s。足底中心跟踪误差均方根 6.6 cm，峰值 21.6 cm。录像能看出侧倾、交叉步和举臂，快速落脚仍有明显误差。 [物理视频](../runs/20261123_q1_human_bear_001/q1-bear-physics.mp4) · [回执及证据](../runs/20261123_q1_human_bear_001/evidence.md) |

T1 首趟臂部力矩触顶较多，修改上肢伺服增益和终段速度目标权重后，触顶步数从 1202 降至 37，总步数同为 4000。最终两趟重新加载对应的原厂模型，从首帧起仅按记录施加电机指令，共 6800 步，全部位姿与电机力矩复现误差为零。两个结果是单一初始状态、单一场地下的离线验证，均尚未进入 PPO 或实机试验。 [T1 首趟](../runs/20261123_t1_human_shanshenbu_001/receipt.json) · [独立验收回执](../runs/20261123_t1_q1_shanshenbu_001/independent-verification.json)

## 本机复跑

从 Lumina 根目录运行。以下入口读本次保留的人体关键点。使用新运行目录保存每次结果，视频重放和关节、接触、力矩时序会一起写出。

```powershell
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/simulate_t1_human_shanshenbu.py runs/20261123_t1_q1_shanshenbu_001/human-landmarks.npz runs/t1_human_flash_replay
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/simulate_q1_human_bear.py runs/20261123_q1_human_bear_001/human-landmarks.npz runs/q1_human_bear_replay
& .venv/q1-sim/Scripts/python.exe runs/20261123_t1_q1_shanshenbu_001/verify_physics.py runs/t1_human_flash_replay/physics.npz runs/q1_human_bear_replay/mpc_trace.npz runs/t1_human_flash_replay/verification-both.json
```

读取新视频时用 `tools/q1_dance/extract_shanshenbu_pose.py SOURCE.mp4 pose_landmarker_heavy.task landmarks.npz --start 秒 --end 秒`。保留原视频的实际时间和可见性。涉及被遮挡的着地、手腕或转体时，先校对源时序和目标再优化物理执行。T1 Pro 下一项可缩小末端余速和躯干误差。Q1 下一项优先缩小快速落脚误差，再决定是否将该片段用于原厂 PPO 跟踪训练。 [提取脚本](../tools/q1_dance/extract_shanshenbu_pose.py)
