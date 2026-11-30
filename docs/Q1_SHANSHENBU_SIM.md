# 启元 Q1「闪身步」MuJoCo 仿真

本次采用 SuperMimic-Repro-Sim2Real 公开的标准版「闪身步」参考，216 帧、30 Hz，播放时长 7.2 秒。参考数据从舞蹈视频重定向到 G1，再由本项目重定向到启元 Q1 V3.0。该仓库另有「闪身步 Pro」变体。 [标准版轨迹说明](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/docs/CUSTOM_MOTIONS.md) · [原厂 Q1 模型及网格](https://github.com/PrimebotTech/primebot-q1-urdf/tree/88853553312577e071c3905a8a65ae22b2c3e8ee) · [本机资产与哈希](../references/q1-shanshenbu/manifest.json)

## 本机运行

在项目根目录使用本机 Python 3.12 环境。首行从标准版参考生成 Q1 训练 CSV、运动学视频及自由基座 PD 对照结果，次行以同一份参考运行带平衡反馈的控制器。

```powershell
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/simulate_q1_shanshenbu.py runs/q1_shanshenbu_reference
& .venv/q1-sim/Scripts/python.exe tools/q1_dance/track_q1_shanshenbu.py runs/q1_shanshenbu_reference/trace.npz runs/q1_shanshenbu_physics
```

在其他机器上可用 Python 3.12 安装 `mujoco==4.0.1 numpy==2.2.6 scipy==1.17.1 imageio-ffmpeg`。渲染需要本地 OpenGL，可用 `--no-video` 只运行并输出回执及轨迹。两条入口均在本地运行。

## 动作实现

1. 在 G1 的公开 MJCF 上用正运动学恢复两脚的位置、姿态和离地高度。根据 Q1 与 G1 的中性髋高比约 0.530 缩放步幅，把 Q1 自身站距偏差补入落脚点。用 Q1 的腿部雅可比矩阵和关节限位逐帧求逆解，原参考的关节名称用于映射腰和手臂。Q1 没有 G1 的腰俯仰和腕部主动自由度，这些轴省略。生成参考轨迹的足底目标平均位置残差为 12.3 mm，最大 23.1 mm，无参考关节限位越界。
2. 在原厂带力矩上限的模型中初始化首帧，机身保持六自由度，重力与地面接触由 MuJoCo 解算。直接用原厂跟踪增益做关节 PD 对照，约在 1.00 秒发生倾倒。 [PD 回放](../runs/20261123_q1_shanshenbu_001/q1_shanshenbu_pd_test.mp4) · [参考与对照回执](../runs/20261123_q1_shanshenbu_001/receipt.json)
3. 使用采样式模型预测控制。每 40 ms 按当前仿真状态预演未来 0.40 s，三轮各试 112 组关节目标偏移，按骨盆位置、姿态、速度、关节误差与控制平滑度选出首个控制段。MuJoCo 动力学步长为 2 ms，执行器逐步计算 PD 力矩并按原厂上限限制。舞段结束后继续解算 0.8 s，逐渐提高速度和控制变化的惩罚、缩小采样幅度。 [采样式 MPC 方法出处](https://arxiv.org/abs/2212.00541) · [本项目控制入口](../tools/q1_dance/track_q1_shanshenbu.py)

启元官方 `csv_to_npz.py` 已在 Windows 用 CPU 完成 30→50 Hz 转换，输出 359 帧，含 22 个关节和 26 个刚体的位置与速度。接下来可把该 NPZ 作为 `Q1-Tracking-No-State-Estimation` 的 `motion_file` 训练全身跟踪策略。该原厂流程源于 BeyondMimic。G1 的策略权重依赖 G1 的本体和观测，Q1 需要自己的策略。本次尚未训练 PPO。 [50 Hz 训练参考](../runs/20261123_q1_shanshenbu_001/q1_shanshenbu_50hz.npz) · [转换日志](../runs/20261123_q1_shanshenbu_001/official-conversion.log) · [启元模仿训练项目](https://github.com/PrimebotTech/primebot_rl_mjlab/tree/78977a1a09f18c7f6ce1ab03444571bc58e70ab9) · [BeyondMimic 原论文](https://arxiv.org/abs/2508.08241)

## 仿真结果

`20261123_q1_shanshenbu_002` 跟完 7.2 s 舞段并保持末帧目标 0.8 s。3 次双脚同时离地持续 38、66、32 ms，全程未倒地，未发生非足部触地。相对 Q1 参考的骨盆位置均方根误差为 11.3 mm，22 个关节角的跟踪均方根误差为 3.7°。最后 0.25 s 双脚持续接地，骨盆平均速度 0.0128 m/s。PC 上规划与解算耗时 74.6 s。按记录的 4000 个电机位置目标从首帧重新积分，每步的完整位姿与原运行一致。结果为单一初始状态、场地和采样种子下的离线物理验证。 [8 秒仿真视频](../runs/20261123_q1_shanshenbu_002/q1_shanshenbu_physics.mp4) · [运动学参考视频](../runs/20261123_q1_shanshenbu_001/q1_shanshenbu_reference.mp4) · [物理回执](../runs/20261123_q1_shanshenbu_002/mpc_receipt.json) · [独立重放验收](../runs/20261123_q1_shanshenbu_002/verification.json)
