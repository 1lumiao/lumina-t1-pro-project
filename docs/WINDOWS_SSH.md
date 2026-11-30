# Windows端SSH部署与结果回收

实现：`tools/ssh_readonly.py`、`src/lumina/platform/ssh_delivery.py`和`credentials.py`。

工具运行在 Windows，上传的只读程序运行在机器人 Linux/ROS2 环境。运控板已通过实际 SSH、SFTP 和 ROS 图盘点。当前阶段及证据见 [STATUS](STATUS.md)。

## 大脑板相机恢复

当只读采集发现校正右目和点云均为零帧，且原厂日志显示双目输入不可用时，可在 T1 保持静止的现场显式运行以下命令。使用已核验的 SSH 路径和本机加密凭据。每次用新的运行编号。

```powershell
$run = Get-Date -Format 'yyyyMMdd_HHmmss'
python tools/recover_t1_camera.py --inventory-run 20261106_p1_firstlink_004 --run-id "${run}_p3_camera" --confirm-stationary
```

脚本确认机器人状态为静止且未跌倒，调用原厂 YAMO 依次停止并启动 `hal_camera`、`percep`，核对各自新 PID，再复采一次 RGB、点云和状态。`runs/<运行编号>_recovery/result.json` 保存恢复结果，`runs/<运行编号>/capture.json` 与 `transfer.json` 保存采集和回收证据。遇到启动失败或无法确认远端完成时，先核对原厂进程状态和回执，再安排后续恢复。本工具是显式故障恢复入口，适用于出现双目零帧的启动。

## 1. 登录与目标配置

板卡的 `run` 账号信息保存到 `.private/robot-access.dpapi.json`。密码由录入时的 Windows 用户用 DPAPI 加密。Git 下载版首次使用时，在自己的 Windows 账号下录入，由项目负责人提供当前网络的板卡地址、已核验的 OpenSSH SHA256 指纹和 SSH 密码。地图工作台与示教程序从这份本机配置连接。

### 新电脑首次录入

按工作台文档装好环境后，在项目根目录打开 PowerShell，将命令中的地址和指纹替换为实际值。每条命令提示输入对应板卡的密码，输入时不显示。元仔走运控板中转时按以下顺序配置。 [工作台安装](TEACHING_WORKBENCH.md#新-windows-电脑首次使用)

```powershell
$WorkbenchPython = '.\.venv\Scripts\python.exe'
& $WorkbenchPython -X utf8 tools/ssh_readonly.py configure --board motion_control --host '运控板地址' --host-key-sha256 '运控板SHA256指纹' --set-password
& $WorkbenchPython -X utf8 tools/ssh_readonly.py configure --board brain --host '大脑板地址' --host-key-sha256 '大脑板SHA256指纹' --via-motion-control --set-password
& $WorkbenchPython -X utf8 tools/teach_t1_board.py --map
```

确认电脑可直连大脑板时，仅配置 `brain`，把 `--via-motion-control` 换成 `--direct`。连接完成后在工作台点「新建地图」。改地址或指纹时可省略 `--set-password`，沿用该板在此 Windows 账号下已录入的密码。录入不连接机器人。

每个板卡分别保存 host、port（默认 22）和 host_key_sha256。两板使用各自独立核验的 OpenSSH SHA256 指纹。

### 运控板固定局域网名称

当前元仔在接入外部 Wi-Fi 的 `wlan0` 接口发布 `yuanzai-motion.local`。新电脑录入运控板时可直接把它填到 `--host`，并沿用该板已核验的 SSH 指纹。电脑和元仔换到能互访、允许 mDNS 的局域网后，工作台继续用同一个名称连接。

已有 Windows 配置仍使用 IP 时，现场授权并确认运控板可连后，从项目根目录运行一次。工具用已配地址及指纹安装或更新运控板的专用 Avahi 服务，然后实际通过新名称登录，成功后才更新本机地址。

```powershell
python -X utf8 tools/ssh_readonly.py setup-motion-mdns
```

需要修复名称发布且原目标暂时不可达时，可为这次部署指定 `--bootstrap-address`，参数为现场已确认的运控板 IPv4。工具仍用原指纹验证这次连接，工作台的地址始终由名称验证结果决定。

专用 Avahi 服务开机启动，只在 `wlan0` 发布 DHCP IPv4 地址。机器人自带热点使用另一个 AP 接口 `p2p0`，热点上的 SSH 还需要电脑实际接入后核对。 [板端配置](../configs/t1_motion_mdns.json) · [换网验证](../runs/20261126_p1_motion_mdns_001/after-network-switch.json)

已有密码时可只修改私有文件里的目标元数据：

```powershell
python tools/ssh_readonly.py configure --board brain --host <已确认地址> --host-key-sha256 <已核实的SHA256指纹>
```

运动控制板使用`--board motion_control`单独配置。原厂ROS环境脚本沿用已保存资料中的`/opt/ros/humble/setup.bash`和`/robot/software/interface/setup.bash`；远端运行前检查存在性。缺失时退出并保留结果，不改装系统或猜别的路径。实际固件路径不同要先记录依据再适配。

## 2. 离线计划

```powershell
python tools/ssh_readonly.py plan --board brain
```

该操作校验 `configs/readonly_delivery.json` 指向的包、包内白名单及逐文件 SHA-256。干净副本缺少默认的历史 ZIP 时，从当前九个白名单文件在内存生成包并校验，回执的 `bundle_source` 为 `workspace_sources`。显式传 `--delivery` 时使用它指定的归档与哈希。尚未录入本机凭据时，离线计划返回相应配置缺项。此步骤只读本机数据，`ready_to_connect` 表示本地目标配置检查结果。板卡可达性和真机验收另查实测回执。

## 3. 上传并执行只读采集

设备在线、两板地址与主机身份明确且进入授权只读联调后，先对相应地址做有界在线检测，再执行：

```powershell
python tools/ssh_readonly.py capture --board brain --run-id <新的运行编号>
```

Windows 经运控板访问大脑板内网地址时，在 `capture` 和 `fetch` 命令中都加 `--via-motion-control`。中转和目标各自核对已保存的主机指纹。

该操作确实会连接设备并在账号自己的独立目录写入应用文件，但不会发布运动命令、修改原厂文件或启动/停止原厂模块。顺序为：

1. 核对本地采集包与目标，随后读取加密凭据。
2. SSH验证主机指纹后认证；不搜索SSH agent或其他私钥。
3. 从已认证SFTP会话取得账号目录，在其下`.lumina-readonly/<run-id>-<板卡>-<包哈希前缀>/`创建新目录。
4. 通过SFTP按白名单逐文件上传，重新读取远端文件并核对哈希；不覆盖旧应用或旧试次。
5. 加载已知ROS环境，运行固定的只读inventory程序。
6. 下载采集记录和控制台输出，并生成本轮传输回执和文件哈希。

完成首次inventory契约核对且取得独立expected-map后，可显式选择`--mode localization --expected-map <文件>`。该工具没有任意远程命令、运动、模式切换或原厂服务管理入口。

默认SSH连接/banner/认证超时各10秒，SFTP操作15秒，采集命令等待120秒。配置采样时长3–30秒，接口发现等额外耗时由板端程序控制。程序退出非零时仍尝试回收错误记录，CLI返回非零并保留真实退出码。

## 4. 中断后回收，不重复采集

```powershell
python tools/ssh_readonly.py fetch --board brain --run-id <已有运行编号>
```

fetch从原transfer.json定位该运行的远端目录，重新核对目标地址和指纹，只取回已有文件，不重新启动程序。命令超时或SSH断开不等于远端进程已经退出，回执会标记运行结果未知/待回收，不能直接重跑同一个编号。

下载只接受采集器定义的平面JSON/TXT文件，拒绝符号链接、陌生路径和超限文件。相同内容可重复回收；本地已有不同内容时拒绝覆盖。当前不自动删除远端/本地目录。

结果保存到`runs/<run-id>/boards/<板卡>/`：

- transfer.json：包版本、目标指纹、远端目录、阶段、退出码和下载文件SHA256；不含密码。
- console.stdout.txt、console.stderr.txt：固定采集器输出；厂家环境脚本输出不进入这两个文件。
- capture/：原始板端记录。

## 5. 离线验证与未完成项

模拟验证覆盖包哈希拒绝、独占目录、逐文件读回、符号链接拒绝、重复回收、不同结果不覆盖、异常路径、命令引用、指纹校验、禁用agent/私钥搜索、超时不重试、原程序非零退出仍回收、超时回执后fetch恢复、换目标拒绝及凭据不进输出。

本机已有Paramiko 2.8.1，本轮没有升级全局依赖；实际依赖版本另存运行环境记录。已验证现有DPAPI配置可由当前Windows用户读取，但这不是机器人登录成功的证明。

两块板均已通过真实 SSH/SFTP、ROS 环境脚本和板端 ROS 图采集。大脑板使用经运控板的 SSH 通道。实际采集证据与剩余依赖见 [STATUS](STATUS.md)。

实现依据：[Paramiko SSHClient](https://docs.paramiko.org/en/stable/api/client.html)、[Paramiko SFTP](https://docs.paramiko.org/en/stable/api/sftp.html)、[Microsoft CryptUnprotectData](https://learn.microsoft.com/en-us/windows/win32/api/dpapi/nf-dpapi-cryptunprotectdata)。
