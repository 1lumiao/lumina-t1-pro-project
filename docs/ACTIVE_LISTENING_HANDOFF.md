# 元仔主动倾听开发交接

**交接日期 2026-11-24 · Lumina P4 · 启元 T1「元仔」**

当前先接通元仔原厂语音识别和任务召回。下文保留多人主动倾听的开发交接，等恢复该专项时接续。 [当前接续](STATUS.md#2026-11-24-p4-先接入元仔原厂语音)

接手任务是让元仔在两个人同框、都可能说话的情况下，知道**哪一个人在对它发指令、说了什么**。第一轮验收只显示发令者、转写和耗时。左边聊天时右边发令，随后两人原地交换发令者，人物框和文字都要随实际发令者切换。两人都发任务时，另行验证归属、先后和排队。原厂 ASR、任务召回和原厂运动控制仍是集成入口。

## 从 GitHub 获取项目

仓库为私有的 `1lumiao/lumina-t1-pro-project`，开发交接使用 `main`。本次主动倾听代码基线为 `cf0e919444ee70ed8afb4a406c05ab567af41a0a`。该版含 Windows 入口、分离与识别代码、专项测试和规则评审稿。发布前本机运行 38 项专项测试，全部通过。接收人的 GitHub 账号需要有该私有仓库的读取权限。 [仓库](https://github.com/1lumiao/lumina-t1-pro-project) · [代码基线](https://github.com/1lumiao/lumina-t1-pro-project/commit/cf0e919444ee70ed8afb4a406c05ab567af41a0a)

```powershell
git clone --branch main https://github.com/1lumiao/lumina-t1-pro-project.git
Set-Location lumina-t1-pro-project
```

已有克隆时，切到 `main`，再执行 `git pull --ff-only origin main`。仓库包含源码、无密钥配置和文档。下文标注 `runs/` 的文件是本机实验材料，由交接方按需提供。公开模型和示例可按文档链接重新获取。

## 接手后先做什么

1. **先在 Windows 跑通原入口。** 用同一段已知回放确认能看到目标框、识别文字和回执，然后用电脑摄像头及同一支麦克风录一趟真人双人中文试验。一人保持闲聊，另一人说「元仔，取外卖」。两人原地交换发令者，另一人说「元仔，回工位」。两条识别显示后点停止，记下左右人物编号和说话时间。若漏词、框错人或延迟大，按同一趟的采集、分离、ASR 和触发回执定位问题。
2. **真机现场授权后，先做只读采集和只识别。** 读回元仔的麦克风阵列、相机、原厂 ASR 及实际推理资源。对时后复做同一双人场景，用结果判断在哪一侧接入和是否需要分离。首轮在工作台只观察声源归属和文字。
3. **规则评审完成后再接任务。** 草案已有 47 种情况。优先实现两条重叠任务的同人校验、源时间排序、去重及待澄清状态。在可重复的 Windows 回放中检查这些行为，再接现有的示教任务召回和停止入口。 [规则评审稿](ACTIVE_LISTENING_RULES_DRAFT.md) · [现场步骤和技术路线](ACTIVE_LISTENING.md) · [最新状态](STATUS.md)

## 本地环境与运行命令

在 Lumina 项目根目录启动。主动倾听使用单独的 CUDA Python 环境。先安装适合本机 CUDA 环境的 PyTorch，再用该解释器执行 `-m pip install -r configs/active-listening-requirements.txt`。原机通过验证的 PyTorch 版本为 2.7.1+cu118。实时版 Whisper 用 CUDA 的 `int8_float16`，固定方向离线版的 Whisper 用 CPU INT8，两个入口的 MoMuSE 均使用 CUDA。实时界面需要 Tk，Windows 摄像头及麦克风采集需要支持 DirectShow 的 FFmpeg。FFmpeg 和 FFprobe 可位于 PATH，也可给固定方向脚本传 `-FFmpeg` 和 `-FFprobe`，给实时脚本传 `-FFmpeg`。新设备用 `-PythonExecutable` 指向自己的环境，放在 `.venv/active-listening` 时脚本可以直接找到。

```powershell
# 摄像头与麦克风现场入口。打开窗口后点「开始」，完成后点「停止」。
.\tools\run_active_listening_live.ps1 -Cue '元仔' -Language zh

# 新机器可直接取作者公开样本。这段以 We 检查左侧发令。
$demoDirectory = '.cache/active-listening/momuse/demo/official-video3'
New-Item -ItemType Directory -Force -Path $demoDirectory | Out-Null
Invoke-WebRequest 'https://mrjunjieli.github.io/demo_page/MoMuSE/videos/video3/mix.mp4' `
  -OutFile "$demoDirectory/mix.mp4"
.\tools\run_active_listening_live.ps1 -Replay "$demoDirectory/mix.mp4" `
  -Cue 'We' -Language en -Headless -Receipt 'runs/active-listening-handoff/replay.json'

# 离线选画面右侧。适用于单独核对分离音质。
.\tools\run_active_listening.ps1 -Video "$demoDirectory/mix.mp4" `
  -TargetX 0.75 -Language en -OutputDirectory 'runs/active-listening-handoff/fixed-right'

# 在同一 CUDA 环境运行专项回归。
python -m unittest discover -s tests -p 'test_active_listening*.py' -v
python -m unittest discover -s tests -p 'test_momuse_replay.py' -v
```

模型资源在 `.cache/active-listening/`。MoMuSE 的源码使用作者仓库固定提交 `64cbe1c867f5a6739be5b0c5825fe689ac896168` 下完整的 `src/`，放到 `momuse/src/`，其中含视觉前端权重。作者发布的 `MoMuSE.pt` 放到 `momuse/MoMuSE.pt`，SHA-256 为 `9ef20175ea08456652c01675029ecaeb03e41a879acc9f1a7fa7a8e4b4ac0095`。Whisper 权重放在 `asr/faster-whisper-small/`。YuNet、SFace 的下载地址和哈希由视觉入口管理。内置 `-Demo` 使用另一个本机缓存视频 `.cache/active-listening/acceptance/center-left.mp4`。 [作者源码](https://github.com/mrjunjieli/MoMuSE/tree/64cbe1c867f5a6739be5b0c5825fe689ac896168) · [作者权重](https://drive.google.com/drive/folders/1uScU7r46VIkl6SNE-gS7bogj6RCiyhg8) · [Whisper 权重版本](https://huggingface.co/Systran/faster-whisper-small/tree/536b0662742c02347bc0e980a01041f333bce120) · [视觉模型入口](../tools/active_listening_vision.py)

## 代码从哪里看

| 环节 | 文件与职责 |
| --- | --- |
| Windows 采集和回放 | [active_listening_capture.py](../tools/active_listening_capture.py) 把相机和麦克风的时间戳放到同一输入时间轴。录制文件和实时设备共用音视频包格式。 |
| 人脸跟踪和切换 | [active_listening_vision.py](../tools/active_listening_vision.py) 跟踪人脸并生成嘴部输入。[active_listening_live.py](../tools/active_listening_live.py) 管理近期音视频窗口、候选轨迹、触发去重和回执。[active_listening_live_ui.py](../tools/active_listening_live_ui.py) 显示人物框和最新指令。 |
| 分离、转写和触发 | [momuse_replay.py](../tools/momuse_replay.py) 加载作者模型，[active_listening_stream.py](../tools/active_listening_stream.py) 按人物轨迹维护 MoMuSE 状态。[active_listening_asr.py](../tools/active_listening_asr.py) 加载 Whisper，[active_listening_commands.py](../tools/active_listening_commands.py) 从各路转写匹配口令和正文。 |
| 固定方向试验 | [active_listening.py](../tools/active_listening.py) 用 `-TargetX` 设置初始关注点，生成 `target.wav`、`transcript.txt` 和带逐帧轨迹的 `receipt.json`。坐标归一化，0 靠左，1 靠右。 |
| 板端语音召回 | [t1_teaching_voice.py](../src/lumina/t1_teaching_voice.py) 订阅原厂 ASR 最终结果，等待预选任务的完整召回词。[t1_agent.py](../tools/t1_agent.py) 管实际任务选择、语音等待回执和执行。Windows 实时入口当前只显示结果。 |

MoMuSE 参数沿用论文的 16 kHz 单声道、25 帧/秒视觉、1 秒初始化、2.7 秒滑窗、0.2 秒步进及 0.7 说话人记忆更新阈值。每条当前人脸轨迹的说话人状态用来继续提取声音。项目另有按召回词和版本存储的示教任务记忆。两者对应不同的数据和用途。当前代码已具备同一句跨窗口去重，普通任务队列和评审稿里的多任务规则还待实现。 [MoMuSE 论文](https://arxiv.org/html/2412.08247v1) · [本机参数和出处](ACTIVE_LISTENING.md#本机实现与论文对照) · [任务记忆](../src/lumina/teaching_memory.py)

## 已跑过的结果

| 输入与入口 | 结果及可查证据 |
| --- | --- |
| Windows 英文双人实时回放及本机双设备采集 | 同一回放里人物 1→2，实际 Tk 窗口绿框与文字一起切换。两个事件约在 5.8、4.3 秒后首次确认。摄像头和麦克风同开有数据。另有独立合成中文候选音轨的触发测试。本机 `runs/20261123_p4_active_listening_live_001/` 中的 `replay-final.json`、`ui-verified.json`、`device-smoke.json`。 |
| ActiveExtract 演示里的普通话双人重叠朗读 | 取前 30 秒原始混音，用本机 MoMuSE 固定左侧，750 帧选择一致，语音仍有串音和错字。以实际说出的「李光头」触发 0 次，转写出现「离光头」「李光徒」等错写。本机 `runs/20261124_p4_mandarin_overlap_001/` 中的 `fixed-left/target-video.mp4`、`wake-li-guang-tou.json`。 [原视频](https://activeextract.github.io/video/FullyOverlapp.mp4) |
| MoMuSE 作者公开的英文样本 video3 | 固定左侧与作者逐人参考相比，SI-SNR 从混音的 −4.81 dB 提到 9.85 dB。以 `We` 回放，触发两次均归左侧，首次约 6.08 秒，正文仍有错词。本机 `runs/20261124_p4_momuse_official_video3_001/` 中的 `fixed-left-score.json`、`wake-we.json`。 [作者演示](https://mrjunjieli.github.io/demo_page/MoMuSE/index.html) |
| ESPN 实际分屏辩论 | MoMuSE 固定右侧时正确选人，目标音质和转写仍有失真。用 `Who` 回放曾两窗归属不清，最终归右，确认约 17.91 秒。画面下方球员小图也进过候选。本机 `runs/20261124_p4_espn_right_001/` 中的 `wake-who.json`、`playback-audit.json`。 |
| ESPN 改用 Google 已分离的两条音轨 | 预先把左、右音轨与人物编号对应后，复用项目的 ASR 和触发，`Who` 命中一次并正确归右，整段带画面回放确认约 9.23 秒。本机未运行 Google 的分离模型。本机 `runs/20261124_p4_espn_right_001/` 中的 `google-wake-who-mix-comparison.mp4`、`google-output-wake-who.json`。 [发布样本出处](https://looking-to-listen.github.io/supplemental/index.html) |

论文发布的视频、论文作者和本机实际运行的模型要分别标明。ActiveExtract 是普通话素材出处。Google Looking to Listen 的成品作为分离效果对照，目前未找到该 Google 模型可直接使用的官方权重。本机实测的分离模型是 MoMuSE。真人中文重叠现场、板端录音对时、实际设备时延和多人语音召回都还待验证。

## 真机接入要读回的内容

| 核对项 | 到场后先取得的证据 |
| --- | --- |
| 麦克风和相机 | 原厂 PulseAudio 本机源是否可用，实际通道、设备、采样率和缓冲延迟。SDK 是 48 kHz、8 通道、S16LE，其中 ch1–2 为回采，示例主要取 ch5–6。现有相机入口为 `/percep/stereo/right`。PCM 字节流本身不带源时间戳，应同步测相机时间基准、音频接收与采样位置的关系、偏移和漂移。 |
| 原厂 ASR 与方向 | `/aima/agent/asr_result` 的事件 ID、文本、是否最终、置信度、语言和消息头时间。要核对时间代表哪一刻，以及实机是否有声源方向、坐标系、时间戳及更新方式。SDK 中现有结果消息未暴露说话人轨迹及分离后 PCM 的提交入口。 |
| 推理与组合 | 读回大脑板上可用的推理环境、延时和资源。单人清楚时沿用原厂语音链。多人重叠时保留短时音视频，用方向、脸部轨迹和同一人说出的唤醒词及正文做归属，必要时才试分离。实机确认原厂可以接收目标 PCM 后，再评估前置分离。只有结果接口可用时，先验证旁路归属和原厂事件是否能可靠关联。 |
| 原厂召回、停止及发布 | 复用现有工作台和 SSH/SCP 部署入口。现场授权后操作实机。新增或移除板端文件时同步维护 `configs/t1_agent_files.json`。部署先检查依赖和读回，首次试验只显示识别。现场急停沿用原厂控制，应用停止沿同一运行读到停稳，再推进下一项。 |

[原厂接口和待读回项](ACTIVE_LISTENING.md#真机语音接口与读回项目) · [停止与工作台](TEACHING_WORKBENCH.md#codex-直接控制) · [Windows 部署](WINDOWS_SSH.md) · [板端文件清单](../configs/t1_agent_files.json)

## 交付与验收

- **第一份结果要能回看。** 保留一段同步双人录像、人工标注的左右发令者和源时间、程序的轨迹与候选转写、最终触发、停止状态和设备信息。Windows 回执中 `reported_at_s - start_s` 是从词起点到确认的估算，同时记录分离、转写和总耗时。
- **先验收基本切人，再验收两边都发任务。** 基本用例要在两人仍同框的情况下，左、右各自成功发令一次。规则确认后加入先喊后说完、右先左后、先后分不清、只有一条有效、重复、改口、任务冲突、运行中来新任务、画外发令和停止。顺序依据各路唤醒起点和对时证据。无法判先后时询问用户，普通任务依次执行。
- **失败保留原样。** 记录漏唤醒、错人、串音、转写错词、误触发、真机不出流或不够实时发生在哪一环。相同前端、素材和入口下比较修改前后。真机结果单独标记只读、只识别和实际执行通过的范围。
- **随交接提供项目副本和必要样本。** 文档链接按 Lumina 目录结构组织。接收人需要源码、规则草稿、可共享的样本及对应回执。公开模型优先由原出处恢复。现场访问和凭据走独立授权渠道。更新进展时在 [项目状态](STATUS.md) 写明运行编号、结论与下一步。
