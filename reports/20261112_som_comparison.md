# 本地 GSAM＋SoM 与 DS＋ACE 比较

**后续纠正**：本报告比较了调用次数不同的完整流程，不能据此判断 ACE 与 GSAM 定位器本身的速度。用户要求取消第二次 DS 选择并固定输入后，已完成逐目标受控重测，见 `reports/20261112_grounding_controlled.md`。原数据保留为不同流程的历史结果。

日期：2026-11-12，P3/P5。本轮只在用户 Windows 电脑运行真实视觉模型与云 API，未连接机器人、未部署或运动，生产运行流程未切换。

## 设备和范围

本机显卡实读 **NVIDIA GeForce RTX 4060 Laptop GPU，8188 MiB**。旧配置为 CPU GroundingDINO＋CUDA HQ-SAM；本轮额外在比较进程内使用 GroundingDINO 上游已有的纯 PyTorch deformable attention 函数执行 CUDA 推理，以避开本机缺失的编译扩展。没有更改上游仓库或模型权重。全 CUDA 比较峰值 PyTorch 分配约 3.669 GiB，此值不代表进程总显存或机器人需求。

机器人与电脑分开：2026-11-06 大脑板实际读到 `NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super`，见 `runs/20261106_p1_firstlink_004/brain-identity-calibration.json`。该系列具有 NVIDIA GPU、支持 CUDA（[NVIDIA CUDA 设置说明](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/setup_cuda.html)）。当前板端可供本项目使用的 CUDA/框架、内存余量、原厂占用和分割速度没有在本轮核验，不能引用电脑的 0.7 s 作为机器人速度。

## 固定方法

沿用上一轮 F04/F06/F10/F12 的纠色 RGB、7 个存在目标、4 个缺失目标及原参考框。它们都是同一录像的已查看开发样本，参考框由助手视觉复核，属于近似框而非独立人工金标准。评价框 IoU≥0.5、平均 IoU、缺失目标拒绝以及每张图整个定位流程耗时。未标注像素级真值，因此不报告分割 mask IoU，也不声称三维定位或导航通过。

`evaluation-manifest.json` 的参考坐标只由评分脚本读取；模型调用只读 `inference-manifest.json` 中图像、目标名称及查询。冻结图像 SHA256，模型不接收真值坐标和目标存在性。所有真实原响应、候选掩码、预测框、图像与失败均保存，未人工替换返回框或选择编号。

固定查询试验分别使用 `all objects` 和按各帧全部测试类别（含缺失目标）组成的英文查询。DINO box threshold 0.3、text threshold 0.25，未按单图调阈值。两种掩码处理预先声明：

- **stock**：沿用原 BUMBLE 的 3×3 核腐蚀/膨胀各三次、合并实例后保留面积≥200像素的分量。
- **small_objects**：开发变体，取消形态学开运算，保留每个 SAM 实例面积≥16像素的连通分量。适应图中细小按钮/把手，不是未经修改的论文配置。独立分量可能导致同一物体的局部与整体都成为候选，相关失败保留。

SoM 为候选区域画框并编号，DS 同时接收原图和编号图，只返回候选编号或 null。图中位置全部来自分割掩码，未让 DS 补画坐标。另保存“即使选到最好候选是否能达标”的候选覆盖率，以区分分割失败与编号选择失败。

## 按用户指出的顺序补测

[BUMBLE 原文 III-B](https://arxiv.org/html/2410.06237v1#S3.SS2)先预测子任务和技能，随后用技能相关查询生成候选参数，例如按钮，再通过 SoM 让 VLM 选择。本轮是对已给定目标的定位子流程比较，不是完整 BUMBLE 的任务、记忆及技能复现。

用户提醒后，新增 `_003`：DS 看原图预选可见目标并生成英文检测查询，逐目标 GSAM 分割，汇总编号后 DS 再选目标。先前固定类别的 `_001/_002` 保留为不同条件，不能冒称已经包含 DS 预选。前置 DS 调用全部计时，未手改其查询；比如 DS 将门帘查询为 `red vertical banner with gold Chinese characters`，把手为 `black vertical door handle`，此后找到原固定 `curtain . door handle . sofa` 联合查询遗漏的两个目标。

## 结果

耗时为每张图完成该图全部测试目标的中位数，不包含一次性模型加载，也不包含机器人取图或执行。真实运行的第一帧初始化开销保留在样本中，没有为提高速度剔除。

| 方案 | 达标目标 / 7 | 平均框 IoU | 缺失正确 / 4 | 中位定位总耗时 |
|---|---:|---:|---:|---:|
| DS 直接框（本轮重测） | 2 | 0.304 | 4 | 1.508 s |
| DS 确认＋ACE 细化（本轮重测） | 7 | 0.740 | 4 | 3.013 s |
| CPU DINO＋GPU SAM，固定类别＋SoM，small_objects | 4 | 0.382 | 4 | 6.225 s |
| 全 GPU，固定类别＋SoM，small_objects | 4 | 0.382 | 4 | 2.033 s |
| 全 GPU，DS 预选→分割→SoM，stock | 4 | 0.434 | 4 | 3.551 s |
| 全 GPU，DS 预选→分割→SoM，small_objects | 5 | 0.534 | 4 | 3.741 s |

全 GPU 一次本地检测分割约 0.7 s；CPU DINO 配置约 5 s。针对多个目标分别分割会累加本地时间：最后一行每张图本地阶段中位 1.213 s，还需前置 DS 与后置 DS 两次请求。全 GPU 两批一次性加载约 10.24 s、9.84 s；CPU 批次首次加载 32.85 s，包含读取和验证权重，不能把批次差异全归因于设备。

直接使用 `all objects` 的泛类别方案为 3/7；固定任务类别＋stock 为 3/7。完整数字见各批 `scores.json`，没有隐藏它们。

此前 DS＋ACE 中位 7.242 s，本轮为 3.013 s，框结果相同。云端请求时延会随运行变化；本表使用同轮重测对照，不能把两轮耗时差归因为算法优化，也不能固定宣称大晓总会额外花 5.3 秒。本轮每种条件每图调用一次，未做延时置信区间。

## 剩余失败

最后一行产生的候选中，理论上有 6/7 达标候选，DS 最终选对 5/7：

1. F10 远处电梯呼叫面板：DINO 未生成候选。这个参考区域在 480×360 图中约 7×16 像素，保留小掩码也无法补回检测器未产生的对象。
2. F10 盆栽：完整盆栽候选 IoU 0.696 已存在，但 DS 选了仅花盆局部的编号，最终 IoU 0.183。SoM 仍存在语义选错或部分/整体歧义。

F04 门帘与把手分别为 0.983、0.615；F06 灭火器箱 0.654；F12 面板与电梯门分别为 0.541、0.764。实例图在 `_003/local/*/preselected/*-som.png`，与 DS/ACE 并排的实际输出在 `_003/comparisons/`。

## 证据与结论

- `runs/20261112_p3_som_comparison_001/`：CPU DINO、CUDA SAM；固定类别；同轮 DS/ACE 基线真实调用。
- `runs/20261112_p3_som_comparison_002/`：相同查询及权重的 CUDA PyTorch 注意力分支；DS SoM 重新实际调用，基线注明复用 `_001`。
- `runs/20261112_p3_som_comparison_003/`：真实 DS 目标预选→逐目标 GPU 分割→真实 DS 编号选择；基线同样明确来自 `_001`。
- `tools/benchmarks/benchmark_som_local.py`、`tools/benchmarks/benchmark_som_api.py`、`tools/benchmarks/score_som_benchmark.py`：可重跑入口。每批协议先于该批推理保存，后续改动保留在下一批。

本地 CV 能明显缩短候选生成时间，用户指出的目标预选也改善候选覆盖。当前配置在该小样本中仍未达到 DS＋ACE 的目标完整性，包含两次 DS 调用时总耗时也没有领先。维持已有生产流程，不据此扩大部署。下一步先在现场授权下核对 Orin 的 CUDA 环境和原厂运行资源，再以可行的板端模型/分辨率测相同指标；对于小目标漏检和盆栽部分/整体歧义应另设开发与验证样本，避免在这 4 张图上继续调到通过后当作泛化成绩。
