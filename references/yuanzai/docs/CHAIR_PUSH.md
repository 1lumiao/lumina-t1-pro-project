# 分步推椅子（2026-10-30，已初次部署，未完成真机接触验收）

当前版本5使用DS逐轮调用厂家能力：识别人和椅子→同帧RGB-D/map定位→
原厂导航绕行对齐→原厂2015双肩双肘抬起保持→原厂MC短步→新观察→继续或原厂100收臂。
“推到我面前”以目标人的实际位置为依据，由DS选择停靠侧与停止时机。
18777/18776均为真实控制页面。DS双臂空载短步约0.141m及收臂已真机通过；
接触推动、椅子移动和最终可坐性尚未验证。下文固定接触profile和分时短推属于历史方案，
旧push_chair未暴露给模型，当前不要求其用旧方案完成双臂任务。

当前本地版本4已准备同一1014模式下的空载持臂短步、常驻会话及快速动作入口，
尚未连接或部署。分时推椅流程仍保留；联动验收通过后才接实际接触任务。
开机前已准备内容见READY_FOR_ROBOT.md；不在启动时自动执行动作。

用户当前允许推椅任务存在几度关节误差。后续大幅空载功能测试已在本地改为0.08rad到位容差，
仍须确认真实移动、收臂和原厂控制交还；不继续以精确45°为任务验收重点。尚未部署此策略。

最新现场更正：SDK把FL标为左臂，但用户明确反馈本次FL_KNEE_Joint试验移动的是机器人自身右肘。
正式左右映射待核，不交换控制通道。以下历史“左肘”表述是按SDK命名，不能当作本机物理侧验收。
直接复用官方SDK publish_pose：小幅请求5.73°实测3.23°；随后按用户明确要求45°，实测约41.44°。
两轮均未满足0.01rad跟随门槛，但均已确认回撤成功、300/WBC/RUNNING、holding_upper=false。
未执行抬臂与行走联动或接触推椅。完整分析见[原厂联动说明](FACTORY_UPPER_LOCOMOTION.md)。

当前版本为`2026.10.30-chair-push-3`，已在用户重新开机后部署到两板。
最新原厂联动依据与本轮真实结果见[原厂上肢与行走联动](FACTORY_UPPER_LOCOMOTION.md)。
本轮0.1rad左肘请求测得约0.05005rad位移，目标跟随未通过；用户手动趴下后连接中断，未做行走联动。
第二版已部署并进行真实导航及上肢空载测试；0.03rad测试只观察到约0.0003rad变化，
0.1rad测试未跟随。用户随后关机，较大幅度测试未取得WBC回撤最终确认。
真实接触姿态仍为空，未执行带载推椅。

第三版依据官方`examples/python/upper_body_control.py`补齐每帧递增的header.sequence，
对齐BEST_EFFORT/Volatile/Depth10，改为独立线程按100Hz调度。序号遗漏是明确代码差异，
尚不能证明它就是未跟随的全部原因；新发送器仍需真机验收。
空载跟随门槛由旧0.04rad误差改为0.01rad，避免0.03rad请求在未动作时也通过。
失败记录保留真实角度和跟随误差；明确回撤使用切换1014后实测初态，避免追逐切换前不同姿态。
空载失败时若新鲜反馈证明仍在实测入口姿态附近，可直接交还WBC并保持测试失败回执；
有部分位移或反馈缺失时不盲目切换模式，保留明确回撤入口。

目标：绕到同一把椅子的另一侧，然后把椅子推回出发侧。此处“另一侧”按出发位置到椅子的方向定义，
不依赖椅背朝向识别。导航仍使用既有原厂Nav2、RGB-D测量及目标跟踪。

新增的是上肢短推及任务编排，没有完成真机接触标定，不能称已经能把椅子推来供人坐下。
真实接触可能引起失稳、夹手、碰撞及电机过载；真机首次空载与接触测试遵循SDK《友好用户使用声明》。

## 采用的厂家能力

依据本地官方 `docs/primebot-t1/sdk/sdk_t1-v1.0.0.0/接口说明.md`：

- §2.1.1.1：`SetMcAction`切换300/WBC与1014/BIPED_CUSTOM_UPPER，`GetMcAction`核实RUNNING。
- §2.1.1.5：`/aima/mc/custom/joint/command`，McCustomJointCommand，完整六个上肢关节，100Hz连续发布。
- 关节状态话题章节：JointStateArray包含位置、速度、effort与电机/线圈温度。Iceoryx只读回显组件提供本机反馈。
- §2.1.1.3：原厂MC速度接口负责收臂后的底座短步，不接管底层腿部关节。

公开SDK未提供“推椅子”任务或已标定的手掌接触力接口。
重新开机后读取到原厂1014同时加载行走WBC与custom_upper，已找到复用原厂控制器联动的配置依据；
联动尚未真机验收。以下是当前已实现的分时流程，并非对原厂能力的限制：

1. 完成椅子远侧导航，并重新定位同一目标。
2. 在WBC模式下按相机距离和方向对齐到实测接触距离。
3. 底座保持不动，进入1014；从切换后实时六关节初态开始，平滑经过ready、contact、extended。
4. 收回ready及本轮原始姿态，再回到300/WBC。
5. 重新读RGB-D。仅将这次底座静止短推前后的相机距离变化作为**推送进度估计**。
6. 必要时底座按原厂速度链路跟进一次0.2秒，再观察，继续下一次短推。

effort反馈用于限制异常负载，不等于已标定的手掌力，更不是末端力控。
相机距离变化也可能包含机身平衡补偿，因此不当作精确世界位移；`chair_motion_verified`与
`seating_ready_verified`不会在没有真机验证时置true。

## 两块板的程序

大脑板运行原有deeptouch助手，新增`push_chair`工具、`ChairPushController`和RGB-D观察后端。
运控板运行`deepseek_push_arm.py`，默认使用JointEchoProcess/Iceoryx反馈；启用执行后才发布官方MC上肢命令。

两板之间使用本应用自定义ROS话题：

- `/deeptouch/push_arm/request`，std_msgs/String JSON：id、operation、profile_id。
- `/deeptouch/push_arm/response`：相同id与result或error。
- 操作：capture（只读）、status（只读）、stroke（短推）、cancel（中止轨迹）、release（收臂交还WBC）。

上述两个话题是应用协议，**不是厂家接口**。不新增HTTP点云桥或凭据。
同一时刻只运行一个本应用上肢worker，执行推送时关闭其他自定义上肢发布器，原厂MC继续运行。

## 本轮反馈联调与待测优化

高频JSON逐行读取曾积压约5秒。读取器改为批量取帧、跳过已被替代的完整帧后，
实测约0.3秒；仍未稳定通过运动使用的0.25秒门槛，没有通过放宽门槛启用动作。

机载AimRT v1.2.0的proxy在订阅建立后、发布表登记前就运行回调，会发生初始化竞争。
配置使用time_wheel执行器，线程在运行时Start阶段才启动，独立只读试验避开了该崩溃。
随后短测534帧，源年龄约0.002–0.114秒；持续运行又积压到约12秒，不能视为已解决。

第二版依据[AimRT v1.2.0 ROS2插件源码](https://github.com/AimRT/AimRT/blob/v1.2.0/src/plugins/ros2_plugin/ros2_channel_backend.cc)
配置`use_serialized: true`后，安静状态后40秒4749帧约7–9ms中位延迟、最大约190ms，
但加入真实应用负载后又出现0.3–1.3秒旧帧，不能用该桥控制上肢。
`--feedback-backend native-relay`只允许只读联调，持续时序通过后才能考虑用于运动；
转发输出`/deeptouch/feedback/joint_state`也是本应用话题，不是厂家新接口。
系统ROS自带Iceoryx C库与机载RouDi命名空间不同，直接订阅未连通，未将其纳入运行程序。

当前默认latest-relay使用本应用独立的只读AimRT模块，仅保留最新状态，最多50Hz输出紧凑JSON，
不经ROS2原生发布路径。完整worker连续60次实际采集无错误，中位约29ms、最大约61ms；
0.03rad和0.1rad空载测试使用过此反馈链路，但关节命令未跟随，不能据此称上肢动作通过。
构建和源码见`native_feedback/README.md`，不包含在原厂MC内，也不接管底层腿部。

较大幅度空载测试前的六上肢温度约49–59°C；用户后来暂停、关机。
没有在关机后继续尝试远程控制；下一轮须重新读取真实模式和温度。

## 接触姿态采集入口

`chair-push-profile.template.json`中的三套关节姿态及接触距离为空，不能直接执行。
其余参数是待台架验证的实验候选值，不是厂家额定接触负载、温度或已验证安全值。
模板不包含猜测的真机肩肘角度。

将交付包中的文件放入运控板独立目录（例如`/robot/software/deeptouch_arm`），只读启动：

```bash
bash start_deeptouch_push_arm.sh
```

latest-relay动态库在该运控板已经编译。新安装时先运行`python3 native_feedback/build_latest_feedback.py`。
worker默认不启用运动；空载测试需单独的`--enable-probe`，推椅需真实profile与`--enable-motion`。

在大脑板已加载ROS2、厂家interface与原有DDS环境后，用已有上肢面板/示教方式分别到达
ready（收臂、接近原厂站姿）、contact（轻触椅子）、extended（短推结束），逐次保存当前真实反馈：

```bash
python3 deeptouch_chair_push.py capture-profile ready --profile chair-push-profile.json
python3 deeptouch_chair_push.py capture-profile contact --profile chair-push-profile.json --region LEFT TOP RIGHT BOTTOM
python3 deeptouch_chair_push.py capture-profile extended --profile chair-push-profile.json
```

LEFT/TOP/RIGHT/BOTTOM必须替换为当前同一椅子实心区域的归一化框；contact时读取同帧点云得到相机接触距离。
capture-profile只读反馈和保存文件，不会移动手臂。机器人当前需要通过既有上肢方式摆到对应姿态。
需要在真机确认左右触点、关节扫掠、持续反馈、回撤及模式交还，调整模板的实验参数。

## 标定后接入（未进行）

相同profile文件部署到两板，保留一致profile_id。停止只读worker及示教上肢发布进程后，
在运控板以实际profile路径启动执行worker：

```bash
bash start_deeptouch_push_arm.sh --profile /robot/software/deeptouch_arm/chair-push-profile.json --enable-motion
```

大脑板应用目录的`push-profile`文件写入该板实际profile绝对路径，再重启原有deeptouch应用。
也可设置`T1_CHAIR_PUSH_PROFILE`。未提供真实profile时任务返回具体缺项，不会先绕行后猜手臂姿态。

网页原有输入框可用：“绕到中央黑色椅子另一侧，再推近20厘米”。
`distance_m=0`表示推回本轮机器人出发位置；正数表示指定推送距离。
这不表示自动识别人所在位置，终点距离仍受profile已验证实验范围限制，不会静默截短请求。

取消时停止后续轨迹并保持当前上肢位置，不能将停止发布、销毁节点或断网当作物理急停。
异常保持在1014时，可在现场确认可回撤后明确请求：

```bash
python3 deeptouch_chair_push.py arm-release --profile chair-push-profile.json
```

此命令会产生真实上肢运动，收回标定ready姿态后再交回WBC。不要直接在受力未知时强制切换。

## 本机离线演示

```bash
python robot_apps/deeptouch_chair_push.py demo
python -m unittest discover -s robot_apps -p test_deepseek_chair_push.py
```

demo使用脚本关节反馈与脚本相机距离，模拟两次短推及一次底座跟进。
它不连接机器人、不调用DeepSeek，不是物理仿真，更不证明椅子摩擦、接触力或机器人平衡通过。

当前还缺真机接触姿态、双手接触/释放及带负载稳定性验收。
