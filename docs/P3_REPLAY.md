# P3 离线决策回放

Windows 端用 Python、NumPy 和 OpenCV 回放冻结观测。命令读取已有实例分割和预录回复，生成提示词、SoM 标记图、解析参数和校验结果。缺少回复时在对应阶段停下并保存该阶段的提示。

```powershell
python tools/replay_bumble.py runs/20261106_p3_replay_001/fixtures/push.json --output runs/replay_push_local
```

输出必须是 `runs/` 下尚不存在的目录。输入被拒绝时退出码为 1，`result.json` 记录失败阶段和原因。可在 `results/push/` 逐步对照 `selection`、`parameters` 和 `push_direction` 的 JSON 与 PNG。

## 输入

主文件是版本为 1 的 JSON。字段可参考 [推物样例](../runs/20261106_p3_replay_001/fixtures/push.json) 和 [电梯样例](../runs/20261106_p3_replay_001/fixtures/ride.json)。开发输入与正式评测输入分开归档。

| 字段 | 含义 |
| --- | --- |
| `schema_version`、`sample_origin` | 格式版本和样本来源 |
| `task`、`floor`、`step` | 长程指令、当前楼层整数、从零开始的步骤索引 |
| `max_skew_ns` | 同一时钟下 RGB、深度与 TF 时间戳的最大差值 |
| `observation` | NPZ 相对路径 `file`、三个时间戳、RGB/深度 optical frame、TF 源/目标 frame、底盘 frame、时钟域，及 `scene` 分割类型 |
| `parameter_observation` | 可选的独立参数观测。两项电梯技能需要 `buttons` 分割及显式的 `destination_floor` |
| `landmarks` | 地标技能所需的当前楼层、带字母标记的拼图、有效标记列表和楼层文字摘要 |
| `replies` | 按 `selection`、`parameters`、`push_direction` 保存预录的模型回复文本 |

NPZ 的 `rgb` 为 RGB uint8，`depth_m` 为对齐至 RGB 的光轴 Z 深度，单位是米。无效深度可用 NaN 表示。`instances` 为同尺寸的整数掩码，0 表示背景，电梯面板使用 0–255 的标签。`intrinsics` 为校正后针孔内参矩阵，`base_from_optical` 是将 optical 坐标变换到底盘坐标的 4×4 刚体矩阵。冻结输入由导出端保证配准和共享时钟，回放验证其形状、frame 和时间条件。

## 与上游对齐

- 从已固定哈希的 BUMBLE 源码直接加载提示函数和标记绘制函数，沿用原技能列表和字段名。推物先选物体，再把选中的实例标为 A，附带方向箭头交给下一条回复。
- 场景实例按目标框左上角先横向、再纵向排序。按钮使用原版连通域和面积筛选，保留最多四个，按纵向位置标记。
- 对目标框中心反投影，计算点在底盘 XY 平面上的距离。若中心落在背景或深度无效，标为距离不可用，选择该目标时返回拒绝。
- 参数校验还要求楼层回复与输入指定的目标楼层一致。回放历史为空，地标拼图和摘要由案例提供，T1 抓取可达性与实际执行另行验收。

首批使用合成 RGB-D 与预录回复，覆盖八条技能路径、八个拒绝案例和一个等待回复案例。回放与输入、标记图的哈希一并存档。 [批次汇总](../runs/20261106_p3_replay_001/summary.json)

## 使用本机 GSAM 生成分割

第二批在相同命令加入 `--gsam cpu`。此时输入 NPZ 可省略 `instances`，回放验证 RGB、深度和 TF 后才加载模型。输出的 `selection_instances.npy` 和必要时的 `parameters_instances.npy` 保存筛选前的分割标签。回执记录实际查询、候选数量、掩码和权重 SHA256。选技能先查 `all objects`，结果为空再查 `all objects and floor`。电梯参数使用独立的按钮面板观测和 `buttons` 查询。语言模型阶段继续读取预录回复或等待回复。

原项目使用 GroundingDINO Swin-B 和 HQ-SAM ViT-B。上游 BUMBLE README 未指定 Grounded-SAM 代码提交，本项目锁定一个包含所需模型实现和本地 BERT 路径的提交。权重采用发布方记录的 SHA256，配置和分词器根据发布版本中的 Git blob 核验后固定 SHA256。Windows 首轮用 GroundingDINO 的 CPU 路径与 CUDA 上的 HQ-SAM ViT-B，等编译并验证 GroundingDINO CUDA 扩展后可选 `--gsam cuda`。 [固定源码与权重清单](../configs/gsam.json)

在项目根目录准备环境和资产。现有电脑已创建 `.venv/gsam`，其 Python 3.10 复用 `torch_gpu` 的 CUDA PyTorch。

```powershell
$torchEnv = 'D:/anaconda3/envs/torch_gpu'
$env:Path = "$torchEnv;$torchEnv/Library/bin;$torchEnv/Scripts;$env:Path"
& '.venv/gsam/Scripts/python.exe' -m pip install --only-binary=:all: -r configs/gsam-requirements.txt
& pwsh -NoProfile -File tools/fetch_gsam_assets.ps1 -UseVerifiedMirror -TimeoutSeconds 900 -MaxAttempts 8
& '.venv/gsam/Scripts/python.exe' tools/replay_bumble.py runs/20261106_p3_replay_001/fixtures/ride.json --gsam cpu --output runs/gsam_local
```

下载中断会保留 `.partial`。脚本会从断点自动重试暂时性的连接错误和服务端限流，服务器提供 `Retry-After` 时按它等待，重试和校验结果写入运行日志。`TimeoutSeconds` 是单次传输时限，`MaxAttempts` 是每个文件的尝试次数。文件通过固定 SHA256 后才会进入模型加载路径。示例中的合成输入供检查程序是否能运行。真实 T1 验收需要单独保存校正 RGB、同帧配准深度、内参及采集时刻的相机到底盘 TF。

真实权重已通过开发照片测试。照片没有测量深度，真实 GSAM 掩码可用于生成 SoM 提示图。用同一掩码回放预录回复时，无效深度会拒绝近物技能的目标参数，合成的 1.2 m 深度样例通过参数检查。 [本机真实分割与回放结果](../runs/20261106_p3_gsam_004/summary.json)

## 从原厂 RGB 和点云生成冻结观测

`freeze_t1_rgbd.py` 读取已归档的原厂校正 RGB 和解码后的原厂 XYZ 点云。板端订阅仍待首次实机只读核对，当前入口在 Windows 读取归档文件。它沿用旧项目的针孔投影和最近表面规则。每个像素保留最近点的光轴 Z，未覆盖像素写为 NaN。

```powershell
python tools/freeze_t1_rgbd.py runs/20261106_p3_gsam_003/fixtures/factory_synthetic/capture.json --output runs/frozen_factory_local
& '.venv/gsam/Scripts/python.exe' tools/replay_bumble.py runs/frozen_factory_local/case.json --gsam cpu --output runs/frozen_factory_replay
```

输入 JSON 及同目录 NPZ 的字段如下，合成样本可直接复跑第一条命令。 [采集清单示例](../runs/20261106_p3_gsam_003/fixtures/factory_synthetic/capture.json)

| 输入 | 要求 |
| --- | --- |
| NPZ | `rgb` 为 H×W×3 RGB uint8，`cloud_xyz_m` 为 N×3 浮点 XYZ，单位为米。`intrinsics` 为 3×3 校正针孔矩阵。两个 4×4 矩阵分别为 `optical_from_cloud` 与 `base_from_optical` |
| 相机来源 | `image_processing` 为 `factory_rectified`，`calibration_image_wh` 和 `calibration_source` 来自与实际 RGB 匹配的标定 |
| 时间与坐标系 | `rgb_ns`、`cloud_ns`、`cloud_transform_ns`、`transform_ns` 为同一时钟域的正整数纳秒时间。静态变换使用它在采集时刻的有效查询时间。两段变换分别声明源和目标 frame |
| 回放信息 | `schema_version` 为 1，提供 `file`、`sample_origin`、`task`、`floor` 和 `max_skew_ns` |

转换结果保存为 `case.json` 和 `observation.npz`，回执记录原始采集文件哈希和有效深度像素数。光轴 Z 的时间戳来自原始点云。没有测到的深度继续交由回放的无效深度检查处理。

## 交接后新增的回放入口

已有真机归档缺少底盘变换时，用 `check_t1_perception.py` 复核相机系。它按归档记录旋转显示图，把掩码映射回原始网格后查光轴深度，输出 SoM 图和参数拒绝原因。需要重新分割时可用 `--gsam cpu --sam-device cpu`。几何验收条件见 [A 几何验收](A_GEOMETRY_ACCEPTANCE.md)。

```powershell
python tools/check_t1_perception.py runs/20261106_p3_t1_live_005 --output runs/t1_camera_check
python tools/replay_bumble.py runs/20261107_b_pickup_no_reply_input/case-with-live-replies.json --output runs/ace_recorded_replay
```

B 在合成 RGB-D 观测上取得 ACE-BRAIN-6 的两阶段实际回复。上述第二条命令复用这两条归档回复并检查参数。需要实际调用 ACE Hub 时使用 `tools/replay_bumble.py --ace-model ACE-BRAIN-6`，从当前进程的 `LUMINA_ACE_API_KEY` 读取凭据；`tools/run_bumble_ace.ps1` 可交互输入。该模式会将提示图和提示词发送至 ACE Hub，回执记录请求和模型结果。启用 `--selection-format-hint` 时，选择阶段会追加已试过的 JSON 格式要求。 [B 决策报告](../reports/20261107_B_reasoning.md)

## T1 Agent 任务回放

用户提供的启元 T1 演示中，00:22 可见任务进度和当前技能，00:38 并排展示按钮接触和 T1 第一视角，00:56 将楼层与门状态单列，02:40 汇报交付。采用任务时间线与动作证据的组织方式。视频保留在工作区原位置，取样时间及文件哈希见 [来源记录](../runs/20261109_p3_agent_preview_001/video-source.json)。

```powershell
python tools/replay_t1_agent.py runs/20261109_p3_agent_preview_001/inputs/episode.json --output runs/agent_replay_local
```

打开输出中的 `index.html`，展开每一步可查看 SoM 图、已校验的参数、预录反馈、对应楼层和原始提示词。`result.json` 保存结构化时间线，`step_001/` 等目录保留现有 BUMBLE 回放证据。命令在缺回复、缺技能反馈或楼层冲突时停在当前步骤，保存已完成的记录。

输入为 schema 1 的合成 `episode.json`，包含任务 `task`、起始楼层 `initial_floor` 与顺序 `steps`。每项指向一个现有格式的 `case`，案例任务、楼层和步骤序号须与当前状态一致。`feedback` 记录 `skill`、`outcome`（`succeeded` 或 `failed`）、`floor_after` 和 `detail`。只有乘梯技能成功并且反馈楼层与已校验的目标楼层一致时，下一步才使用新楼层。

每一步仍经过固定版本的 BUMBLE 选择与参数校验。短期历史采用上游选择器的反馈模板，当前以文本形式进入离线提示。示例回放六步，预录了一次呼梯失败及随后重试、乘梯与取物。模型回复、观测和技能反馈均来自离线输入。真机多模态历史、原厂执行回执、楼层与地图验证归 P4/P5，仍需现场数据与验收。
