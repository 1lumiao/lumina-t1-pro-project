# 真人示范到 T1 Pro 和 Q1 的舞步仿真

用户指定 T1 Pro 做原版闪身步，Q1 做狗熊哆嗦毛。两套参考独立从同一个公开教学视频的对应人体片段生成。读取 MediaPipe 单目关键点，用原厂 MJCF 的几何、脚部或轮部接触和关节限位做重定向，再通过采样式 MPC 控制自由基座模型。 源视频及时间线（本地项目路径 `runs/20261123_t1_q1_shanshenbu_001/source-evidence.md`）

## 模型与复跑输入

T1-V2 的原厂模型在 [references/primebot-t1-model](../references/primebot-t1-model)。Q1 复跑需要 [启元 Q1 URDF 与 MJCF 固定版本](https://github.com/PrimebotTech/primebot-q1-urdf/tree/88853553312577e071c3905a8a65ae22b2c3e8ee)，将该版本的目录内容放在 `references/q1-shanshenbu/primebot-q1-urdf/`，保留 XML 与网格的相对位置。人体关键点、训练轨迹和模型检查点按下文运行编号取得。

当前百舸版入口为 [训练](../tools/train_q1_bear_baige.py)、[拍手参考生成](../tools/q1_bear_clap.py)和[自由基座回放](../tools/replay_q1_bear_baige.py)。先运行 `--help` 核对本地运动参考、模型与检查点参数。

## 2026-11-24 Q1 拍手续训

在原片 27.4、28.8 秒各核对一次头顶拍手。以 Q1 左右手的原厂碰撞面求双臂姿态，通过物理重规划生成带接触示范，用手部碰撞面间距奖励从原 Q1 MLP 继续训练 150 轮 PPO。新模型无扰动跑满 5.6 秒，两个时段均通过 MuJoCo 接触力验收，交叉时序 10/12。五组短扰动与无扰动回放中四组拍齐，前推漏第一下。 回放与慢放（本地项目路径 `runs/20261124_q1_bear_clap_003/q1-ppo-claps.mp4`） · 模型、参考和验收（本地项目路径 `runs/20261124_q1_bear_clap_003/evidence.md`）

## 2026-11-24 百舸 Q1 MLP + PPO

三张 A800 完成 300 轮 PPO 共 1,106 万个控制步。Actor 为 512–256–128 MLP，每 20 ms 读取当前身体状态和舞步阶段，输出 22 个关节目标修正。先以已验收的同源动作和反馈做监督初始化，再用真实物理仿真执行 PPO 更新。选出的第 200 号模型在相同的五组初始与推力条件下均完成 5.6 秒，交叉帧 10/12。百舸保存所有检查点，本机保留该模型、最后模型和回放。 回执与链接（本地项目路径 `runs/20261124_q1_bear_baige_001/evidence.md`）

## 2026-11-24 Q1 模仿训练与反馈验证

用物理验收后的 005 电机目标拟合动作曲线。再对同一 Q1 动力学求局部反馈，用人工状态偏差与教师修正量训练按舞步阶段的线性反馈。训练用本机 RTX 4060。可独立加载的策略文件约定 20 ms 反馈、2 ms 电机目标和同一段参考状态。无扰动及四个小推力场景均实际完成 5.6 秒，并在参考的 12 个交叉帧中匹配 10 个。重复两次侧推时，关闭反馈会跌倒。 模型、视频与验收（本地项目路径 `runs/20261124_q1_bear_imitation_002/evidence.md`）

安装环境沿用现有 CUDA PyTorch。下列命令用最终参数复跑，策略验收程序从磁盘模型加载。

```powershell
$run = 'runs/q1_bear_imitation_replay'
New-Item -ItemType Directory -Force -Path $run | Out-Null
& .venv/q1-sim/Scripts/python.exe tools/q1_bear_imitation_sim.py prepare `
  runs/20261124_q1_bear_refine_005/refined-trace.npz "$run/teacher.npz"
$q1PriorPythonPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = 'D:/anaconda3/envs/torch_gpu/Lib/site-packages'
    & .venv/q1-training/Scripts/python.exe tools/train_q1_bear_imitation.py "$run/teacher.npz" $run
} finally {
    $env:PYTHONPATH = $q1PriorPythonPath
}
& .venv/q1-sim/Scripts/python.exe tools/q1_bear_imitation_sim.py evaluate "$run/q1-bear-policy.npz" "$run/replays"
```

## 2026-11-24 Q1 交叉步与摆腕重规划

从原 MPC 004 的可行动作开始，增加随参考时相变化的交叉深度和两脚前后错位目标，以及手腕空间目标。每 40 ms 按当前真实模拟状态重新预测。005 与真人参考同拍的交叉帧为 10/12，三组都有可见交叉，手腕相对骨盆的 RMS 为 4.45 cm，完整执行 5.6 秒并站稳。第一处持续偏短，第二处提前，电机触顶比原版多。默认运行入口 007 与 005 的 2,800 步命令、位姿和力矩逐值一致。 播放真人、原 MPC 及新版（本地项目路径 `runs/20261124_q1_bear_refine_005/human-old-new.mp4`） · 指标和复跑（本地项目路径 `runs/20261124_q1_bear_refine_005/evidence.md`）

## 2026-11-24 连续原帧与局部接触修正

用户要求仿真先尽量保留原幅度和动作时序，出现实际偏差再修改。逐帧对齐真人、目标和执行时间轴。T1 216 帧和 Q1 120 帧均与原视频解码时间戳对齐，最大误差小于 0.05 ms。动作很快的阶段逐个检查相邻原帧，保留跨出、着地和跟脚的顺序。 原片时间戳核验（本地项目路径 `runs/20261124_q1_human_bear_002/source-timing.json`） · T1 四个关键段（本地项目路径 `runs/20261124_t1_human_shanshenbu_001`） · Q1 原幅度试跑（本地项目路径 `runs/20261124_q1_human_bear_002/evidence.md`）

T1 第一趟在 3.096 s 失稳，轮足参考与真人宽站期的支撑事件不符。第二趟在同一原片参考上联合求解双轮和机身高度，按足地阶段跟踪轮位。完成 8.0 s，横向误差从 25.9 降至 19.4 mm，起始半秒垂直晃动范围从 26.4 降至 12.1 mm，收尾平均余速从 48.2 降至 26.6 mm/s。四次宽站峰值最大时差从 67 增至 100 ms，电机触顶步数从 37 增至 176。跟脚时支撑轮仍有横向漂移。 最终物理视频（本地项目路径 `runs/20261124_t1_human_shanshenbu_002/free-base-physics.mp4`） · 连续时序对照（本地项目路径 `runs/20261124_t1_human_shanshenbu_002/time-aligned-review.mp4`） · 两版验收（本地项目路径 `runs/20261124_t1_human_shanshenbu_002/comparison-verification.json`）

Q1 取消固定 9.4 cm 左右足横向间距及 0.72 全局幅度系数。放开后的第一趟定位了 7 帧参考脚部几何重叠，按真人摆动脚前后顺序进行局部三维求解，消除这 7 帧参考重叠。使用实际脚底中心和手臂任务目标的试验 004 执行 5.6 s，单就 4 秒人体区间，足底轨迹误差均方根由旧版 6.9 降至 4.2 cm。运动学参考中有 12 帧脚中心横向越过，实际实现 6 帧，第一次交叉仍漏拍。实际脚部接触步数 76，试验 003 为 183。选择 004 用于查看整体运动，保留 003 作为交叉行为对照。 004 物理视频（本地项目路径 `runs/20261124_q1_human_bear_004/q1-bear-physics.mp4`） · 连续时序对照（本地项目路径 `runs/20261124_q1_human_bear_004/time-aligned-review.mp4`） · 所有 Q1 记录（本地项目路径 `runs/20261124_q1_human_bear_004/comparison.json`）

最终两趟从原厂模型重新施加 6800 步保存的电机指令，位姿和力矩数据完全复现。 独立验收（本地项目路径 `runs/20261124_q1_human_bear_004/parent-acceptance.json`）

```powershell
& .venv/q1-sim/Scripts/python.exe tools/simulate_t1_human_shanshenbu.py runs/20261123_t1_q1_shanshenbu_001/human-landmarks.npz runs/t1_grounded_contact_replay --reference-style grounded-contact --controller support-tracking
& .venv/q1-sim/Scripts/python.exe tools/simulate_q1_human_bear.py runs/20261123_q1_human_bear_001/human-landmarks.npz runs/q1_crossing_replay --task-space
```

读取新视频时用 [人体关键点提取](../tools/extract_shanshenbu_pose.py)。运行时指定源视频、MediaPipe 模型、输出 NPZ 和源视频的起止时间，并保留原始时间戳及关键点可见性。
