# P4 主动倾听本机复现

2026-11-24 调整顺序。真机先验证元仔原厂语音识别与任务召回。下文的多人归属方案暂缓。 [当前接续](STATUS.md#2026-11-24-p4-先接入元仔原厂语音)

## 2026-11-24 专项对话交接

目标是让元仔在两人同框、可同时讲话时识别实际发指令的人。起初可没有锁定目标，左边和右边任意一方说有效任务都应切换到对应人脸轨迹，并给出文字。项目先从 Windows 现场程序复核，之后按实机授权接元仔自身麦克风与相机。资料来源为李海洲 ACM MM 2026 演讲归档和 MoMuSE 等原论文。原文已给参数沿用，工程补充设置及验证范围分别登记。

Windows 入口 `tools/run_active_listening_live.ps1` 已用作者双人同期素材验证指令归属切换，摄像头与麦克风同时采集也已验证。中文使用合成语音核对过触发与过滤，下一项是在现场由两人同时说中文，一人闲聊、一人发出「元仔，取外卖」，然后交换说话人再说「元仔，回工位」。根据绿框、转写、切换耗时与停止回执核对效果。

部署沿用原厂 ASR 和语音召回链。已核对公开 SDK 的识别和原始音频接口，以及 Windows 端逐轨迹的 MoMuSE 记忆。真机音视频对时、声源方向和 ASR 接入待现场授权后读回。 [项目状态](STATUS.md) · [真机语音接口](#真机语音接口与读回项目) · [说话人记忆](#讲座中的-memory-bank)

依据为李海洲《Listening the Chinese Way》、归档文章第 02–06 节及其中的课件。归档中的 MP4 是约 127 秒的现场演讲片段。实验使用作者另行发布的双人混音和逐人干净参考，避免从演讲录音估计分离成绩。 [大会摘要](https://2026.acmmm.org/site/keynotes.html) · [文章](../references/article.html)

[元仔多人语音指令规则评审稿](ACTIVE_LISTENING_RULES_DRAFT.md) 列出重叠发令、先后不清、改口、任务冲突、执行中插话和设备异常时拟采取的行为。

[主动倾听开发交接](ACTIVE_LISTENING_HANDOFF.md) 汇总接手顺序、环境、GitHub 基线与实测证据。

## Windows 现场监听

在项目根目录运行 `.\tools\run_active_listening_live.ps1`，窗口打开后点「开始」。等画面出现后，让两人在原位持续同框。右边讲话时，左边同时说「元仔，取外卖」，核对绿框和最新指令。再让左边继续讲话，右边同时说「元仔，回工位」，核对绿框和文字是否一起切换。记下画面上左、右对应的人物编号，两个结果显示后点「停止」。

默认用「元仔」作为发指令时的称呼，可以用启动参数 `-Cue` 修改。两人都在画面里时，程序分别用已跟踪的嘴部画面提取候选声音，再根据哪一路说出了口令及正文来选择。每个人的 MoMuSE 记忆跨窗口保留，模型按论文 1 秒初始化、2.7 秒上下文、0.2 秒步进及 0.7 记忆更新阈值处理新增音视频。本机使用 PyAV 和 FFmpeg DirectShow 同步读取摄像头与麦克风，Whisper 在 CUDA 上识别每条轨迹最近最多 6 秒的已提取音频。点击停止后，`runs/` 中记录识别到的指令、归属和时间范围。

停止后界面显示「已停止」，本趟回执为 `runs/<时间>_p4_active_listening_live/receipt.json`。用 `frames` 和 `audio_samples` 核对采集，按现场记录的左右人物编号核对 `commands` 中的 `track_id` 和 `text`。用 `reported_at_s - start_s` 估算从话语开头到程序首次确认的耗时。回执未记录画面左右位置或界面渲染时刻。

同框双人英文回放已通过完整入口核对两条指令的归属切换，两个触发分别在其开头约 5.8 和 4.3 秒后首次确认。另验证了本机摄像头和麦克风同时输入，以及独立中文合成语音候选轨的触发与过滤。两位真人对同一支麦克风同时说中文待现场验证。 [启动脚本](../tools/run_active_listening_live.ps1) · [实时入口](../tools/active_listening_live.py) · [双人回放回执](../runs/20261123_p4_active_listening_live_001/replay-final.json) · [中文候选轨回执](../runs/20261123_p4_active_listening_live_001/mandarin-gpu.json) · [设备读回](../runs/20261123_p4_active_listening_live_001/device-smoke.json)

## 真机语音接口与读回项目

| 环节 | 已核对的接口与现场待确认项 |
| --- | --- |
| 原厂 ASR 与召回 | `/aima/agent/asr_result` 发布文本、中间或最终结果、置信度、语言、事件 ID 和消息头时间。现有语音召回等置信度至少 0.6 的匹配最终文本，再使用已选定的示教任务版本。SDK 未说明该时间对应语音开始、结束还是结果生成，也未提供发声方位、人脸轨迹或向 ASR 提交分离后 PCM 的接口。 |
| 声源方向 | 已核对 SDK 的 ASR 消息与麦克风采集章节。麦克风阵列能提供多通道信号，现场是否提供方位输出、角度坐标系、时间戳和更新方式待查。方向用于关联画面中的候选轨迹，重叠发言时仍需核对指令归属。 |
| 原始音视频 | SDK 的 PulseAudio 本机输入为 48 kHz、8 声道 S16LE。ch1–2 是回采，SDK 示例混合主要拾音 ch5–6。`parec` 输出的 PCM 字节流未带源时间戳。现有相机订阅 `/percep/stereo/right` 并保存消息头时间。真机需核对音频时基与延迟、相机帧率与时基、两路偏移及漂移。 |
| MoMuSE | 输入同一时间轴上的 16 kHz 混音和 25 帧/秒目标画面，为各候选轨迹提取语音。Windows 当前用本地 Whisper 读出各路文字并核对指令归属。真机采用原厂 ASR 的哪种接法，取决于现场能否获得分离音频输入契约，或能否将原厂 ASR 事件与目标轨迹可靠关联。还需读回板端推理环境。 |

[原厂录音与 ASR 契约](../references/factory/sdk/接口说明.md#2215-tcp音频录制) · [ASR 消息](../references/factory/sdk/aimdk_msgs/agent/msg/AsrResult.msg) · [召回入口](../src/lumina/t1_teaching_voice.py) · [相机采集](../src/lumina/t1_teaching_capture.py)

## 讲座中的 Memory Bank

公众号归档第 03 节描述的是李海洲团队用来留存说话人特征的 Memory Bank。机器人初次接触某人时从语音建立表征，后续用历史表征追踪该人的声音。归档未给出存储格式、跨会话保存期限或跨设备检索设置。 [公众号归档第 03 节](../references/article.html)

MoMuSE 论文 §3.3 给出可复现的窗口级做法。首窗为目标建立表征锚点，后续将当前和历史表征融合。当前表征的平均注意力大于 0.7 才更新锚点。本机对当前会话内的各人脸轨迹分别维护这个状态。Lumina 的 SQLite 任务记忆按召回词保存示教草案及版本。两者的数据和生命周期可从现有实现核对。 [MoMuSE §3.3](https://arxiv.org/html/2412.08247v1#S3.SS3) · [逐轨迹分离](../tools/active_listening_live.py) · [示教任务记忆](../src/lumina/teaching_memory.py)

## Windows 本机程序

从 Lumina 项目根目录运行。已有模型与运行环境位于本机，音视频推理不需要账号。

```powershell
.\tools\run_active_listening.ps1 -Demo
.\tools\run_active_listening.ps1 -Video 'D:\录制\多人对话.mp4'
```

输入同一容器里的画面和混音。画面需有可见的人脸，首个被选中的人应尽早开口，以便 MoMuSE 用首秒建立说话人表征。程序在 `runs/` 中新建运行目录，保存 `target.wav`、`transcript.txt` 和 `receipt.json`。回执包含逐帧人脸位置、选中轨迹、遮挡和换人事件、音频窗参数及识别时间。画面一直没有可用目标时，只写回执。

默认在画面中心附近自动选人。可用 `-TargetX 0.2` 把初始关注点移到画面左侧，用 `-Language zh` 指定中文。省略语言参数时由识别器判断。需要指定输出目录时用 `-OutputDirectory`。完整 Python 接口可通过 `python -m tools.active_listening --help` 查看。

| 阶段 | 参数来源及本机实现 |
| --- | --- |
| 自动选人与跟踪 | 演讲第 06 节给了画面中心作为初始线索。本机选择距关注点最近且连续可见 5 帧（0.20 秒）的脸，离线回放保留这 5 帧，避免剪掉开头。YuNet 检测阈值 0.8，SFace 余弦阈值 0.363 取自 OpenCV 的 LFW 参考。嘴部裁剪按同一人平滑中心和尺度，使用当前帧权重 0.10，保留原图的旋转角度。脸部匹配仅在当前文件中使用。 |
| 遮挡与换人 | 短时丢脸时输入零像素视觉帧，继续同一 MoMuSE 记忆。当前目标持续缺失至少 25 帧、同一替代者也连续可见 25 帧时切换。新目标使用独立记忆。前 25 帧都看得到该候选人时，先用这 1 秒初始化，音频和文字仍从切换确认时刻开始。原资料没有给出换人阈值与预备策略，这些属于本机设置。 |
| 音频提取 | 直接加载 MoMuSE 作者权重。保持论文的 16 kHz、25 帧/秒、1.0 秒初始化、2.7 秒滑窗、0.2 秒步进、0.7 记忆更新阈值。 |
| 目标语音转写 | 使用多语言 Whisper small 和 faster-whisper 1.2.1，在 CPU 上以 CTranslate2 INT8 运行。默认自动辨语种、beam 5、temperature 0，关闭上一段文字提示，使用 Silero VAD。模型只加载一次，换人后按所选音频区间独立解码，分段回到原视频时间轴并保留轨迹编号。演讲未给出可核实的 TS-Encoder 权重和实验配置，本项目将此段标记为 Windows 本地组合方案。 |

原始研究来源见 [MoMuSE](https://arxiv.org/html/2412.08247v1) 和 [Whisper](https://arxiv.org/abs/2212.04356)。运行模型见 [OpenCV 人脸检测与识别](https://docs.opencv.org/4.x/d0/dd4/tutorial_dnn_face.html) 和 [SYSTRAN 转换权重](https://huggingface.co/Systran/faster-whisper-small/tree/536b0662742c02347bc0e980a01041f333bce120)。执行入口为 [PowerShell](../tools/run_active_listening.ps1) 和 [Python](../tools/active_listening.py)。

目标视觉的开发设置还包括 640 像素的检测输入长边、2 秒的非当前人脸轨迹保留时间、检测框高度 1.5 倍的裁剪范围。SFace 在同一个视频内匹配人脸，0.363 是 OpenCV 在 LFW 上的余弦参考值。在全黑或换人时，不会用原混音作为识别输入。识别采用 faster-whisper 内置 VAD 的默认阈值与静音参数。精确的模型路径、检测阈值和生效值可从当次回执读回。

本机使用已存在的 `D:/anaconda3/envs/torch_gpu/python.exe`，包含 CUDA PyTorch 2.7.1+cu118、OpenCV 4.13、NumPy、faster-whisper 1.2.1 和 CTranslate2 4.9.1。视觉权重已缓存并校验，识别权重位于 `.cache/active-listening/asr/faster-whisper-small/`，其中 `model.bin` 的 SHA-256 为 `3e305921506d8872816023e4c273e75d2419fb89b24da97b4fe7bce14170d671`。

### 完整入口实测

`20261123_p4_active_listening_002` 使用两组作者双人混音拼接同框视频，单独改变目标人物位置和遮挡，原混音保持逐样本一致。从 PowerShell 入口完成 8 个含目标用例和 1 个无人脸用例。之后 `20261123_p4_active_listening_003` 通过同一入口复验换人初始化、常规演示与无人脸分支。

- 交换第一组画面中两人的位置，自动切换初始目标。SI-SNR 分别为 18.60 和 7.06 dB。原始裁剪的右目标开头三秒为 −17.40 dB，使用因果平滑后为 2.24 dB，两边都生成对应文字。
- 两人都在 1.20 秒后从画面消失时仍保持原目标，遮挡段 SI-SNR 为 18.66 dB。单个目标短遮挡 10 帧后重新找到，轨迹编号和记忆继续。
- 在 2.16 秒提前换人时，新目标切换后 SI-SNR 从 −3.82 dB 升到 10.28 dB，头一秒达到 12.00 dB。在 6.96 秒切换时，新目标由 9.35 dB 升到 9.60 dB。两次切换时刻和切换前输出逐样本一致，转写均含两个轨迹的内容，初始化的音频和文字未重复写出。
- 第二组此前未用于裁剪参数试验，两种初始目标的 SI-SNR 分别为 11.92 和 11.89 dB。无人脸用例只返回 `no_target_span`，无音频和文字产物。
- 整条管线通过英文同框材料验证。独立中文转写使用微软本机 TTS 的已知文本，忽略标点有 25/26 字正确，「工位」写成「公位」。录制文件回放和实时工作台的麦克风、相机采集仍是不同入口。

[九个用例评分](../runs/20261123_p4_active_listening_002/20261123_p4_active_listening_002-score.json) · [换人前后逐样本对照](../runs/20261123_p4_active_listening_003/20261123_p4_active_listening_003-switch-context.json) · [提前换人回执](../runs/20261123_p4_active_listening_003/center-left-loss/receipt.json) · [后段换人回执](../runs/20261123_p4_active_listening_003/center-left-switch/receipt.json) · [双语转写回执](../runs/20261123_p4_active_listening_002/asr-validation.json) · [116 项回归](../runs/20261123_p4_active_listening_003/tests.txt)

## 演讲中的技术路线

1. **确定要听谁。** 视频可用时，选中目标人物并追踪其脸部或唇部。同步的姿态和伴随手势也可充当视觉线索。可替换的提示还有目标参考语音、文本等。文章第 06 节提到机器人用画面中心或突出的声音作初始选择，并在发现选错时调整。资料只给出这些候选线索，未给出机器人自动选人、判断错误和切换的实现参数。 [唇部同步](https://arxiv.org/abs/2106.07150) · [伴随手势](https://arxiv.org/abs/2203.16840) · [文章第 06 节](../references/article.html)
2. **提取目标的语音。** 参考语音路线用说话人编码器表征目标，并根据该表征给混合语音的编码特征估计掩码，再解码得到目标波形。视觉路线用同刻画面引导掩码估计。MoMuSE 利用当前唇部线索估计说话人表征，建立历史锚点，后续按注意力权重融合并选择性更新锚点。 [SpEx](https://arxiv.org/abs/2004.08326) · [MoMuSE §3](https://arxiv.org/html/2412.08247v1)
3. **引入语言知识或直接识别目标语音。** ELEGANCE 的三种语言指导都在训练中使用语言模型，推理时移除。TSE-Omni 按序预测目标语音的语义 token，同步唇动或手势可继续引导，缺失时历史预测仍参与，随后用非自回归声学阶段和编解码器重建波形。演讲的 TS-Encoder 示意图将参考语音条件注入混音的编码，再送入语音大模型。报道给出 Libri2Mix clean 的 WER 70.55%、WeSep 级联 12.53%、TS-Encoder 10.67%。这组结果来自报道，本轮未核实 TS-Encoder 对应的正式公开论文、权重或实验配置。 [ELEGANCE §III](https://arxiv.org/html/2511.06288v1) · [TSE-Omni §III](https://arxiv.org/html/2609.29238v1) · [文章第 05 节与图 20](../references/article.html)
4. **独立的脑电条件路线。** EEG 解码给出注意目标的线索，再引导提取。归档所说的约 200 ms 属于现场脑电演示。本机回放未使用 EEG。 [NeuroHeed](https://arxiv.org/abs/2307.14303) · [文章第 04 节](../references/article.html)

## 本机实现与论文对照

选择 MoMuSE 作为演讲第 03 节「视觉锁定、历史表征跟踪」的可核对实现。它是同一研究团队公开的模型。这里保留作者权重的单项评测入口，输入已裁好的目标人脸轨迹，按窗驱动并保存 WAV 和记分。TSE-Omni、ELEGANCE、TS-Encoder 和 EEG 尚无本地复现结果。 [运行入口](../tools/momuse_replay.py) · [作者代码](https://github.com/mrjunjieli/MoMuSE/tree/64cbe1c867f5a6739be5b0c5825fe689ac896168)

| 参数或行为 | 本机生效值与出处 |
| --- | --- |
| 输入 | 一路单声道混音 16 kHz，已同步且居中的目标脸轨迹 25 帧/秒。干净参考仅在推理后记分。论文 §4.1 |
| 视觉处理 | 转灰度并缩放到 224×224，中心裁剪 112×112，均值 0.4161、标准差 0.1688。作者的 `dataload.py` 和 `evaluate_online_one.py` |
| 初始化、滑窗上限、步进 | 1.0 秒、2.7 秒、0.2 秒。首窗严格按论文 §3.3、§4.2 在 1.0 秒结束，作者评测脚本的循环首窗包含额外一个 0.2 秒块。本机尾段仍对齐完整音视频帧 |
| 记忆更新 | 当前表征平均注意力大于 0.7 时，作者模型更新对应块的锚点。论文 §3.3 式 (6)、(7) 及 §4.2 |
| 音量连续性 | 按作者评测代码对重叠段的能量比做缩放，再写入新步进。静音除零时保留有限输出 |
| Windows 容器外执行 | FP32，兼容作者代码中的 Apex FP32 装饰器。原模型权重以严格模式加载全部 705 个状态项，权重内 epoch 字段为 28 |

对于两条输入线索，论文的当前表征与历史表征分别为 `E_c`、`E_a`，音视频注意力给出逐时刻权重 `a_c`、`a_a`。送入掩码估计的条件为 `E_m = a_c · E_c + a_a · E_a`。首次窗口使用当前表征初始化锚点，后续沿用同一会话维护锚点。 [论文式 (3)–(7)](https://arxiv.org/html/2412.08247v1)

默认缓存位于 `.cache/active-listening/momuse/`。作者发布的主权重 `MoMuSE.pt` 的 SHA-256 为 `9ef20175ea08456652c01675029ecaeb03e41a879acc9f1a7fa7a8e4b4ac0095`。上游快照中的视觉前端 `src/MuSE/pretrain_networks/visual_frontend.pt` 的 SHA-256 为 `ecd35282c023504583d7c65742c913abbac7d41cb05f9db7961aae3557856f23`。新机器需从固定提交取得 `src/` 并下载作者权重。 [官方权重](https://drive.google.com/drive/folders/1uScU7r46VIkl6SNE-gS7bogj6RCiyhg8)

## 从项目根目录运行

本机使用 `torch_gpu` 环境（PyTorch 2.7.1+cu118、OpenCV、NumPy），并沿用 PATH 上的 FFmpeg 和 FFprobe。

```powershell
$demo = '.cache/active-listening/momuse/demo'
& 'D:/anaconda3/envs/torch_gpu/python.exe' tools/momuse_replay.py `
  --mixture "$demo/demo2_mix.mp4" `
  --target speaker1 "$demo/demo2_left.mp4" "$demo/demo2_left.mp4" `
  --target speaker2 "$demo/demo2_right.mp4" "$demo/demo2_right.mp4" `
  --drop-visual-after 1 `
  --out-dir 'runs/momuse_replay'
```

一条 `--target` 指定标签、人脸轨迹、干净参考。没有干净参考时最后一项填 `-`。人脸轨迹从音频同一起点开始，首秒需要可用画面。实验中使用作者演示页的两组双人输入，分别为 `video2/{Mix,Target_1,Target_2}.mp4` 及 `{Mix_M_M,Target_1,Target_2}.mp4`。 [作者样本](https://mrjunjieli.github.io/demo_page/MoMuSE/index.html)

## 本机证据

两段混音每段分别指定两位目标。每个目标都完整回放两次，一次保留全部视觉线索，一次只保留前 1 秒。下表全段列为 SI-SNR，遮挡后增益只比较第 1 秒之后的提取与混音，单位均为 dB。SI-SNR 衡量波形与干净参考的接近程度，与演讲所报告的识别 WER 分属不同指标。

| 作者样本 | 目标 | 混音 | 视觉完整 | 仅首秒视觉 | 遮挡后相对混音增益 |
| --- | --- | ---: | ---: | ---: | ---: |
| video2（14.24 秒） | 1 | 8.23 | 18.60 | 18.51 | 10.19 |
| video2（14.24 秒） | 2 | −8.54 | 8.80 | 9.22 | 17.83 |
| Mix_M_M（14.88 秒） | 1 | −0.18 | 11.87 | 11.58 | 11.58 |
| Mix_M_M（14.88 秒） | 2 | 0.01 | 11.33 | 11.91 | 11.79 |

RTX 4060 Laptop GPU 上，八趟回放的常规步进耗时中位数为 67.7–76.7 ms，整个模型回放的实时因子为 0.319–0.367。计时不含视频解码、权重加载、首窗累计信号、音频写出和识别。实测为离线文件重放，未测相机、麦克风和工作台端到端延迟。 [video2 回执](../runs/20261123_p4_momuse_local_001/receipt.json) · [Mix_M_M 回执](../runs/20261123_p4_momuse_local_002/receipt.json)
