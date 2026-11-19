# 任务 B · 冻结观测与两阶段决策

## 当前结果

| 项目 | 结果与证据 |
| --- | --- |
| 真实模型的合成场景验证 | ACE-BRAIN-6 先选 `pick_up_object`，再选 `A`。Lumina 把 `A` 对应到实例 `12`，参数校验通过。输入是固定的合成 RGB-D 与已有实例掩码。两次 API 返回的模型标识均为 `ACE-BRAIN-6`，返回没有给出更细的 checkpoint 版本。 |
| 原始模型回复 | 第一次技能回复是说明文字，缺少 JSON，见 `runs/20261107_b_pickup_no_reply_001/selection.ace-reply.txt`。补充格式提示后，技能回复见 `runs/20261107_b_selection_format_retry_001/selection.ace-response.json`。参数回复见 `runs/20261107_b_pickup_stage2_002/parameters.ace-response.json`。两份 API 回复文本与 `case-with-live-replies.json` 中的回复内容一致，仅换行形式可能不同。 |
| 最终参数 | `runs/20261107_b_pickup_validated_001/result.json`。本次校验从磁盘读取已保存的真实回复，因此记录 `validated_replay` 与 `model_invocations: 0`。 |
| 归档 T1 感知复核 | `runs/20261107_b_t1_camera_check_001/`。在原始光轴深度及历史 GSAM 掩码哈希校验通过后，重新生成了 180° 纠正的 RGB、SoM 和原始像素网格掩码。显示图中 `A` 的中心映回原始像素 `(307, 357)`，该点没有有效深度。掩码内中位光轴 Z 为约 0.431 m，只作诊断。底盘距离为空。 |
| 本机 GSAM 重跑 | `runs/20261107_b_t1_gsam_cpu_003/`。核验锁定源码和 8 份资产后，在 CPU 上运行 GroundingDINO 与 HQ-SAM。重新生成的实例掩码与历史掩码逐像素一致。SoM 和中心深度缺失均复现。设备、版本与前两次失败日志见 `runs/20261107_b_delivery_001/`。 |
| 一次命令运行 | `tools/replay_bumble.py --ace-model` 复用现有回放流程，按实际回复生成下一阶段提示，保存实例掩码、原版提示、实际请求、原始响应及解析结果。可选 JSON 格式提醒独立记录。PowerShell 入口是 `tools/run_bumble_ace.ps1`。 |
| 自动化验证 | `runs/20261107_b_delivery_001/unittest.log`。50 项测试中 49 项通过，1 项因缺少可选 SSH 库跳过。新增测试覆盖按真实回复推进、格式拒绝、中心深度拒绝和 HTTP 错误记录。新入口的网络传输在测试中用替身，ACE 真实调用证据来自上面的人工串接运行。 |

## 复跑

在项目根目录运行。输出目录每次用一个新名字。

```powershell
& .\tools\run_bumble_ace.ps1 -Case runs/20261106_p3_replay_001/fixtures/pickup.json -Output runs/20261107_b_pickup_live_001 -SelectionFormatHint
python tools/check_t1_perception.py runs/20261106_p3_t1_live_005 --output runs/20261107_b_t1_camera_check_002
```

本机已验证的 GSAM 环境与模型资产位于 `C:/Users/12242/Documents/ChatGPT/PrimeBot/tmp/lumina_b_task`。可在该目录运行下列命令重新生成掩码。默认仍沿用交接方案的 HQ-SAM CUDA 设置，本机复核显式选择 CPU。CUDA 12.8 wheel 下载未通过哈希校验。

```powershell
Set-Location 'C:/Users/12242/Documents/ChatGPT/PrimeBot/tmp/lumina_b_task'
$env:OMP_NUM_THREADS = '4'
$env:MKL_NUM_THREADS = '4'
& .\.venv\gsam-cpu\Scripts\python.exe tools/check_t1_perception.py runs/20261106_p3_t1_live_005 --output runs/20261107_b_t1_gsam_cpu_004 --gsam cpu --sam-device cpu
```

## 真实观测验收

任务 A 尚未交付通过验证的采集时刻 `base_from_optical` 与完整 `case.json`。现有真实归档 `20261106_p3_t1_live_005` 用于相机坐标系复核。拿到 A 的观测后，把第一条命令中的案例换成 A 的文件并使用新的运行目录。需要当次生成分割时，可在上述 GSAM 工作副本中运行，追加 `-Gsam cpu -SamDevice cpu -Python .venv/gsam-cpu/Scripts/python.exe`。入口从当前进程的 `LUMINA_ACE_API_KEY` 读取凭据，未设置时由 PowerShell 隐藏输入。

从同一运行目录核对原始输入、实例掩码、两轮提示图、模型原始回复和参数校验。无效深度须保留拒绝记录。各批结果保持执行关闭。
