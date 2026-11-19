# 任务 A：几何证据初审（2026-11-07）

状态：已完成离线初审和本轮真机只读证据采集；底盘变换未验收。以下初审为历史结论，最新结论见末尾“真机只读核查”。全程未发送运动、未修改原厂配置。
代码基础：ded32257779c94055100c433e16d275f2a04d81f。诊断结果：runs/20261107_a_geometry_audit_001/analysis.json。

## 现有证据

源批次 runs/20261106_p3_t1_live_005。capture.json 记录 RGB 与点云同为 head_stereo_right、同时间戳，状态 paired_without_tf。tf-frame-inventory.json 中四个左右原始/头部双目 frame 查询均失败；本次归档 TF 无法交付 optical→base。

static-calibration-probe.json 为远端命令输出快照，而非完整 YAML 文件。快照记录 YAML SHA256 为 c6eed31e37676c9fb8674e355a609c9646efe6cfbb16c8652b8828e991675e9c；本轮无法用完整文件重新验证这个远端哈希。

日志时间 2026-11-06 18:49:46 与 restart-observation.json 的感知启动对应。rectified_left_to_base_link 明确命名为校正左目到 base_link；但采集的是右目。不能把左目变换直接贴上右目 frame 名称。

## 数值检查与边界

- YAML 左/右旋转的 det(R) 分别约 1.00000000025、0.99999999968；max(abs(R.T R-I)) 小于 1e-9。日志校正左目旋转的最大正交误差约 8.53e-7。矩阵在数值上符合旋转性质，不等于 frame 语义正确。
- 若 YAML 平移均为米，且均代表同一父坐标系中的相机位置，左右平移差范数为 0.0617570765 m。
- left_to_right 日志平移 [-59.488782,0.306506,-0.834425] 的范数为 59.4954233；若单位为毫米，得到 0.0594954233 m，与 baseline_m=0.059495 一致。单位是数值一致性推断，需完整配置或实现确认。
- 两种基线相差约 2.262 mm；仅做坐标旋转不应改变同一物理基线长度。可能存在不同标定来源或字段语义，不据此认定某套错误，也不能混合使用。
- YAML 左目平移与日志 rectified_left_to_base_link 平移差约 3.84e-7（若单位为米）。旋转则不同，支持“原始与校正光学坐标轴不同”的候选解释，但不能独立证明 source/target 约定。
- YAML 写 source=base_link、target=stereo_left/right；不能仅凭标签断言矩阵是 base→camera 或 camera→base。若约定为 T_base_raw 且 p_rect=R_rect_raw p_raw，则 T_base_rect 的旋转应为 R_base_raw @ R_rect_raw.T。日志只能给出左目候选关系，尚缺右目校正契约。
- fusion 日志有 form=1 和 form=2 两套 T_base_stereo_left：平移分别为 [0.208610,0.030010,-0.041180] 与 [0.058820,0.030010,0.955050]。二者与校正日志平移 [-0.007663,0.018722,0.229036] 明显不同。form 的含义、实际采用项、base_link 的物理定义及姿态关联尚未证实。
- 图像显示旋转 180° 与三维坐标变换是不同操作；沿用现有“模型掩码转回原始网格再读深度”的做法，不能用显示旋转代替外参。

## 下一步最小证据需求

1. 获取完整 sensor_extrinsics_T.yaml、双目标定/校正配置及其当前哈希，确认 source/target 和长度单位。
2. 获取原厂读取外参、计算 R1/R2 或 rectified_right_to_base 的实现/明确说明；核对左右目平移与 stereo baseline 的来源关系。
3. 核实 form=1/2 的定义、采集时刻有效值、base_link 定义和身体姿态关系。需要动态变换时使用采集时刻的姿态，不能用最新值替代。
4. 完成上述契约后，用新只读观测和已知物理方向/人工测距验收：记录测距基准、目标位置、像素、深度、转换点、误差和姿态。不能只用点云自洽证明真实距离正确。
5. 若原厂证据不能建立可靠对应，将具体差异提交厂家确认；保留 camera-frame-only 结果，不生成伪完整冻结观测。

## 给 B 的交付状态

RGB/相机坐标系深度可继续离线处理；本轮没有可验收的 base_from_optical。B 可继续模型接口、分割、旋转映射与格式校验，不得将上述候选矩阵或光轴 Z 诊断值当作底盘距离。Observation 公共接口未改变。

## 输入文件 SHA256

- `static-calibration-probe.json`: `a2d9d3f173901352921ac1faa55aa25c8b45a6a4c2bbfca36fda31c932fd9822`
- `restart-observation.json`: `5299d4272575537aa8bb7fb279fb4c984474db63bae1dafcddc61e1526a7661c`
- `tf-frame-inventory.json`: `879a14085fbd0f5b8c34011d3c22c1bef8b228564d5520a4708f310c07bea9e9`
- `capture.json`: `3ab295948abf77acca63de86ead73a91fb50bfd0f4d3e62ad1603216f7b59aef`


## 真机只读核查（2026-11-07，批次 20261107_a_live_geometry_003）

用户确认开机同网并授权只读检查。运控板 192.168.5.57 与经其转发的大脑板 10.1.1.101 均通过既有 SHA256 主机指纹核验。读取文件、限定日志与订阅状态，没有写入板端采集文件、修改原厂配置、切换模式、重启服务或发布动作。

### 已解决的疑点

1. 完整 sensor_extrinsics_T.yaml 注释明确：`Tab = [rotation,translation^T] p_a = Tab * p_b`，平移单位 m。因此 source=base_link、target=stereo_right 对应 **右目→base_link**；source/target 标签不等于点变换方向。文件 SHA256 与历史一致。
2. 当前感知配置 PercepParams_T.json 的 ImageProcess 指向 `/robot/protected/camera/sensor_calib_params.yaml`，开启 Rectification；本次启动日志 2026-11-07 16:16:28 与其中内参一致。相邻 `camera_intrinsic_T.yaml` 数值不同，不应因为名字像标定文件就用它替代已配置来源。
3. 完整双目标定 stereo_ext 的 R/t 经 `R.T`、`-R.T @ t` 得到 [-59.488782112415,0.306505902798,-0.834425326446]，与启动日志 left_to_right 匹配到打印精度。这确认了日志与该文件的反向运算关系；配合 baseline_m 支持其数值按毫米换算。
4. McFormState.idl 明确 UNKNOWN=0、QUADRUPEDAL=1、BIPEDAL=2。t_extrinsics.yaml 同样将 quadrupedal 配为 1、human 配为 2。
5. `/aima/mc/common/state` 实际类型为 aimdk_msgs/msg/McCommonState，本轮收到 3 条消息，current_form 均为 1、is_moving 均为 false。只证明本轮短时采样的四足静止状态，不代表旧图像采集时状态，也不能替代与新 RGB 同步的姿态记录。

### 新发现的关键限制

- `t_extrinsics.yaml` 的四足 `stereo_right_rectified` 注释明确称其为 temporary value，沿用 stereo cloud transform，待专门的 right-rectified calibration 替换。当前四足和双足配置中右目与左目数值相同。**这是机载已部署配置的证据，不是可靠右目标定的验收证据。** 无版本来源证明其为未经修改的出厂配置，不把其中的 validated 文案当成本轮实测。
- 外参文件的 sensor_calib_params_md5 为 `01295dd99d25409e4ac2ccc6541baf04`，当前实际原始文件 MD5 为 `e0f05a320b53a88a6a41ab5ea7682def`。配套标定声明未匹配；差异可能来自版本或字节格式，不能仅由 MD5 推断物理标定错误。需追查生成来源和原配套文件。
- 原始右目与校正右目的旋转关系 R2 尚未获得；机身 base_link 与两套 form 外参的几何定义尚需核查。因此不能用已明确方向的原始右目外参直接填入校正观测。
- 第二个候选日志 `/robot/persist/log/perception/perception.log` 不存在；实际读取的是 `/robot/persist/log/percep/percep.log` 的最后 2 MiB，最多保留 100 行匹配记录。尾部哈希不代表完整日志，字段 hash_scope 已区分。

### 后续推进与给 B 的边界

优先寻找机载感知发布/校正实现或厂家接口说明，明确 R1/R2、点云究竟对应哪一目、base_link 定义及 form 外参来源；同时追查标定 MD5 不匹配原因。若无可用的专门右目标定，需要实际标定，而不是复制临时外参。

之后采同一时刻 RGB、点云、姿态/TF，并用已知三维位置的目标验证前后左右和距离；记录相机/身体形态及测量误差。当前只读状态样本与旧冻结图不同步，不能补写旧 transform_ns。

B 可使用原有相机系观测开发，但 base_from_optical 仍未验收。共享 Observation 和坐标转换实现没有改动。

### 可复用采集入口与验证

新增 tools/collect_geometry_evidence.py：仅将固定标定文件与有界日志片段输出到标准输出，不依赖 ROS，不修改机载文件。本地 5 项合成检查通过（完整内容/哈希、缺失文件、超限拒绝、日志筛选/哈希范围、输入保持），结果见 runs/20261107_a_geometry_prepare_002/collector_checks.json。这不替代真机几何验收。

本轮原始文件、消息定义、参数、输出与哈希见 runs/20261107_a_live_geometry_003/；manifest.json 覆盖本轮记录。原始设备数据不提交普通 Git，报告与采集代码提交 A 分支。


## 校正数值复核（批次 20261107_a_rectification_004）

本轮延续只读范围。限定检查 `/robot/software/algorithm/perception` 安装目录，发现程序、动态库、配置和包元数据，没有在此安装目录发现 C++ 实现源码；这不代表机器人其他位置或厂家不存在源码。

- 板上现有 OpenCV 为 4.5.4。仅运行纯矩阵计算，没有启动感知主程序或更改运行节点。
- 感知动态库导入 cv::stereoRectify 和 cv::fisheye::stereoRectify 两个符号；符号存在不能证明当前具体调用哪个分支。
- 使用已读取的当前双目标定，分别计算普通/鱼眼校正。两种模型所得 R1/R2 相同到浮点精度；其默认投影矩阵不同，且均未完整匹配运行 K，因此不宣称完整复现图像校正/裁剪/缩放。
- 按 `R_base_left_rect = R_base_left_raw @ R1.T` 计算，和原厂日志 rectified_left_to_base_link 的最大元素误差为 4.8676e-7，符合日志六位小数精度。这对左目校正旋转关系提供数值佐证。
- 可以计算诊断候选 `R_base_right_rect = R_base_right_raw @ R2.T`，但此候选未接入 Observation 或真实动作。
- 将两侧原始机身外参分别组合后，左右校正轴的相对旋转角约 1.069906 度。按理想同一配套双目标定，校正后的左右轴应对齐；这里的残差加上约 2.262 mm 基线差异、MD5 不符，提示需要核对标定配套/坐标定义。不能单由这些残差认定原厂某个文件错误。
- 同 frame 的图像/点云和投影自洽不能独立证明点云实际以右目光心为原点。仍需发布实现说明或有外部基准的检验。

程序 SHA256：percep=f6846595dc8bf84b33e64ee61cb0db08457c5435e82fd2c5c2a11b944d8a1cfd；libperception_pkg.so=d76e233f3d9c239252069c15eec1a8e320806931dc9a6ef47115411d39f49156。矩阵、符号和数值比较见本轮 source-inventory.json、rectification-diagnostic.json、candidate-comparison.json。

### 需要厂家或原部署维护者明确的问题

1. 当前 sensor_extrinsics_T.yaml 对应的 sensor_calib_params.yaml 原件/版本是什么？为什么记录 MD5 与当前文件不同？
2. /percep/cloud 在 coordinate=camera 时的 XYZ 是校正左目、校正右目还是其他坐标？点云 header 标右目的约定与重投影实现是否一致？
3. 当前 R1/R2、校正后 K、裁剪/缩放及显示旋转的具体生成规则是什么？
4. sensor_extrinsics_T.yaml 的 base_link 与 t_extrinsics.yaml 的 base_frame 是否是同一个物理原点和轴？后者的形态外参与临时右目值由谁、何时标定？

问题尚未对外发送。后续物理检验需先确定相机/机身测量基准，再采同步图像、点云和状态。可提前准备卷尺、不透明有纹理纸箱；暂不要求移动机器人、切换姿态或按未知 base_link 原点摆放目标。


## 点云生成与新同步观测（批次 20261107_a_cloud_origin_005）

### 实现证据与限定结论

只读获取固定哈希 libperception_pkg.so 的三个点云函数反汇编。GetPointCloudPrepared_T 在 0xf5e98–0xf5f44 的坐标生成段表现为像素减中心、乘深度与比例的透视形式；0xf5f8c–0xf5f9c 复制调用者传入的消息头。该函数本身未见机身刚体变换。内部成员的完整语义及上游左右目对应未独立确认，因此没有仅凭反汇编宣称点云来自某一光心。

公开参考 URDF 根 link 为大写 BASELINK，仅含四肢 link，未定义 stereo 相机或小写 base_link 的映射；不能默认将其与运行时 base_link 等同。

### 本轮现场观测

第一次要求三路完全相同时间戳，10 秒内三路均收到消息但未形成严格三元组，记录 status=no_exact_triple。第二次保留真实时间戳并选择最近三元组：右目和点云均为 1794040630212459452 ns，左目为 1794040630212464952 ns，三路最大相差 5500 ns（5.5 微秒），符合已有 20 ms 限制。没有修改时间戳或将失败记录覆盖。

左右图像均 640×480，点云 74098 点。本轮形态五条采样均四足、is_moving=false。记录状态接收时刻；这些样本尚未按图像时刻插值或验证时间偏差，不视为完成姿态同步。只观察到 base_link→camera_point_cloud→前后 ToF 及 map→odom，未取得相机光学 frame 的 TF；本次订阅窗口未取得 /odom 或 /odom_torso，不能据此断言话题永久无发布者。

按既有 BGR 约定解码，显示旋转 180° 后可见地毯、椅脚及线缆。原始图像不修改，预览另存 attempt2/left-upright.png 与 right-upright.png。

### 图像与深度交叉检查未通过

使用机载 OpenCV SIFT（最多1800特征），描述子比率0.65，筛选左右纵向差≤1.5像素、正水平视差2–100像素，再查询双方像素附近的点云深度。最后合格对照为0，不能比较哪侧更符合点云。

额外保留未施加视差/纵向筛选的匹配诊断：
- raw_ratio_matches: 78
- unique_position_pairs: 71
- median_dx_px: -12.489269256591797
- median_abs_dy_px: 3.7913589477539062
- negative_dx_count: 77
- abs_dy_below_1_5_count: 3
- interpretation: diagnostic only; repeated textures and duplicate SIFT keypoints; not an independent calibration validation

这不是独立标定结果：重复地毯纹理可能错配，SIFT同位置可有多个方向特征。负视差和纵向偏差提示应检查左右目/图像翻转/校正链，但不能单凭本次样本判定厂家程序错误。保留原来的正视差模型失败，不通过改符号或放松阈值来宣称通过。

### 下一步需要的现场配合

准备一本封面图案和文字清晰的书，或不反光、有清晰印刷图案的硬纸板；稳定竖直放在当前相机前方约0.8–1米、左右相机都能看到的位置。先用于确认左右对应与垂直偏差，不要求此时从未知 base_link 原点测距。机器人保持静止，不改变形态。

拍到目标后，先确认原图中的四角与坐标方向，再指定实物测距基准。若当前视场受椅脚遮挡，先由用户安排可见目标，不由程序驱动机器人调整。收到现场就绪后新开 run_id 采样，保留本次失败和初始配置。


## 印刷书本目标首轮（批次 20261107_a_printed_target_006）

用户确认目标放好，已在左右相机看到蓝白封面书本；采图期间只读。右目和点云时间戳相同，左右图像相差2500 ns，点云73950点。五条状态均四足、不移动，但保存的状态接收时间比所选图像晚约464–543 ms，消息测量时间 meas_stamp=0；**不将此批状态称为严格同步姿态观测**。图像/点云配对本身成立，未来动态外参验收需保留更长状态缓存并按采集时间关联。

书本内区域先手动限定ROI，再在3倍显示尺寸上计算SIFT，双向比率0.7、同位置去重，得到20个匹配，其中18个通过1.5像素阈值的平面单应性RANSAC。原始数据不旋转；分析图显示旋转180度，特征坐标换回原始网格查询点云。

- 旋转后图像的水平视差中位数16.5103像素；对应点垂直差中位数1.9374像素。
- 在“旋转后正水平视差”这一诊断假设下，使用运行 fx 和 baseline 推算光轴Z中位数0.69005 m；点云匹配邻域Z中位数约0.70144 m。
- 右侧邻域与视差估计的绝对Z差中位数约0.00991 m，左侧约0.01271 m。两者都接近，平面目标不足以识别点云光心，origin_identified=false。
- 这与上一批“原始图正视差”是不同假设；上一批0合格匹配保持失败记录。没有通过改符号把旧试验改判为成功，也未将诊断模型接入现有观测转换。
- 3倍插值不会增加真实光学分辨率；单应性筛选不能替代绝对标定。垂直残差尚需进一步检查。

用户正在测量封面宽、高及镜头前表面到封面中央距离，**尚未收到数值**。不把估计尺寸、约70厘米的光轴深度当作人工实测。待测量回复后追加记录，比较直线距离时需考虑测距起点与光心偏移、目标位置和方向。

输入、ROI、匹配点、拟合与点云对照见本轮 snapshot.json、book-matches.json、book-depth-comparison.json，预览为 left-upright.png/right-upright.png。没有生成可执行 base_from_optical。


### 人工测量回复及首个外部距离对照

用户提供原文：“书本长26.1cm，宽18.6cm，两颗镜头到书本中央约69cm”。将长解释为封面高度，记录高0.261 m、宽0.186 m、两镜头到中央各约0.69 m。起点沿用提问中的镜头前表面，不宣称测得光心距离，未给定人工不确定度。

从右目正向预览手工选取近似封面中心 (318,254)，换回原始像素 (321,225)，在半径2.5像素范围找到4个有效点。其光轴Z中位数0.697083 m、三维模长中位数0.699232 m，和约0.69 m人工距离的直接数值差为0.009232 m（约0.92 cm）。这只是单点近似一致性，不能作为“1.34%测距精度”声明；测距起点、手工中心、局部采样、封面倾斜和点云光心定义尚有不确定性。

按正对相机且Z=0.69m的理想假设，尺寸应投影为约51.62×72.43像素。此为理论参考尺寸，未做精确角点拟合，不能当作独立尺寸验收结果。

结论：本样本的米制距离量级得到一次外部交叉支持；没有验收机身坐标方向、外参、左右目原点或完整标定。下一步保持机器人与形态不变，将同一本书移到约1米处，记录两镜头前表面到封面中央各自实测值，再采一个独立距离样本；不得只靠一个位置拟合或直接接受当前外参。

测量与计算见 manual_measurements.json、manual_crosscheck.json；原先待测状态由 measurement_pending.json 标注已收到，原历史待回复描述保留为时间顺序记录。


## 约1米目标复核（批次 20261107_a_printed_target_007）

用户提供“两颗镜头前表面到封面中央的距离约1M”，之后确认“也挪动了机器人或相机”。记录为采样前存在机器人/相机移动，具体部件和姿态变化未明确。两组是两个独立位置的近似距离对照，不是固定相机、只移动目标的受控试验；不据此拟合尺度/偏置或证明外参稳定。

本轮右目与点云时间戳相同，左右差5500ns，点云73125点；采样窗口的5条状态为四足且is_moving=false。静止采样不否定两组之间有移动。
状态接收相对所选图像延迟范围为453.9–533.0ms，仍不宣称严格姿态同步。

书本中心手工选在正向右图(322,259)，对应原网格(317,220)。半径2.5像素邻域有6点，光轴Z中位数1.033155m、三维模长中位数1.039068m；相对人工约1.0m直接数值差约3.91cm。测量精度未知，起点为镜头前表面，不能把该差值当作已确定的传感器误差。

按上轮同一匹配规则（仅重新标注书本ROI）得到9个双向去重匹配，9个通过1.5像素单应性阈值；旋转显示后的水平视差中位数11.3091像素，垂直差中位数1.8811像素。水平视差诊断模型的光轴Z中位数1.007412m；这是不同位置特征的光轴深度，不直接等同于封面中央的直线距离。插值放大与少量匹配也有局限。

两次近似中心三维距离：人工约69cm对应点云69.923cm；人工约100cm对应点云103.907cm。只支持两个位置的米制距离量级核对；第二组偏差更大，不能以此判定比例误差或直接拟合校正。两组都出现约1.9像素垂直匹配残差，后续须核对图像校正/翻转约定，不自动移图“修正”。

后续优先处理：保留更长形态/姿态缓存并与图像时刻关联；查清base_link物理定义和左右光心约定，取得配套标定版本。需要进一步物理样本时明确要求只移动目标、保持机器人与相机安装不变，并记录每个镜头的实测距离及测量精度。当前不增加新的移动要求，也不让B使用尚未验收的base_from_optical。


## 状态时间关联实现与真机验证（批次 20261107_a_state_association_008）

改动 tools/collect_t1_rgbd.py：额外订阅已核实的 /aima/mc/common/state，保留最多500条状态（订阅队列100），按最终所选RGB时间检索20ms范围内状态。优先使用非零measurement_ns，否则显式使用header_ns；接收时间只作诊断，不能补造测量时间。不对离散形态插值，遇形态切换、未知状态、运动、超时分别标记。

capture.json 新增state_association与state_samples_retained，原有图像/点云与TF字段保持。结果恒保留clock_alignment_verified=false、usable_as_dynamic_transform=false，避免将时间接近升级为动态外参有效；这些字段须由未来独立验证另行建立，不由本工具自动宣称。

真机只读运行12秒（临时目录保存采样，回收后自动清理，无原厂配置写入）：保留500条状态。RGB时间1794042467812311518ns，前一状态header差-5693693ns，后一状态差+14324606ns，两者在20ms内，均form=1、is_moving=false。状态measurement_ns仍为0，因此状态为bracketed_stationary_unverified_clock。原先只保留最新5条、与旧选中图像相隔约半秒的问题已修复。

TF仍报head_stereo_right不存在，整体采集状态paired_without_tf。没有把状态姿态角当作光学外参；未核实姿态角参考系与base_link物理定义，也未验证发布端时钟同步。真实深度/几何验收仍未完成。

验证：新增6项时间关联测试通过，已有3项RGB-D转换测试通过；git diff --check通过。全量模型测试未重跑，不替代此前缺OpenCV等环境状态。采样源代码、原始RGB/点云、回执与哈希保存在本轮运行目录。

下一项独立工作：核实消息头时间生成来源与测量时间语义，追踪原厂base_link的发布者/配置和配套标定版本。B可使用新增状态关联作为诊断元数据，不能据此启用底盘动作或宣称base_from_optical已交付。


## 时间源与底盘坐标发布者核查（批次 20261107_a_time_base_audit_009）

本轮属于P3几何输入核查，并发现P1里程计输出依赖。全程只读，两板指纹验证通过，无运动、服务重启或配置修改。原始消息定义、部署配置哈希、进程参数、模型、有限日志尾部和订阅结果保存在本轮runs目录，manifest.json记录文件哈希。

### 已证实的事实

- 两板MessageHeader.idl一致：stamp注释为World time stamp；meas_stamp注释混合Time of receive data与Measurement time stamp。该定义不足以证明真实传感器采样时刻。McPosture.idl只有roll/pitch/yaw，未明确单位、参考系和旋转顺序；中文注释存在编码损坏，未猜测补全。
- 两板timedatectl均报告NTPSynchronized=yes；运控板NTP=yes，大脑板NTP=no。运控板chronyd当前选中外部源，tracking记录System time慢24.093微秒、RMS offset约15.97ms。这是该服务对参考源的报告，不能直接当作跨板/传感器同步误差。
- 两板均运行ptp4l，命令含-S；大脑板另含-s，配置domainNumber=0、接口unused0；运控板domainNumber=0、接口eth0。能确认部署了PTP机制，不能仅凭进程/配置确认当前锁定及端到端采样时间一致。只读pmc查询两板均因本地UDS绑定权限失败，未提权、未修改权限。
- 两板ROS发现结果一致：/tf、/odom、/odom_torso的发布者均为legged_odom_node；状态来自mc_ros2_node，右图/点云来自perception。发现发布者不代表已经收到有效数据。
- 运控板真实进程/robot/software/legged_odom/bin/aima-legged_odom-app加载cfg/legged_odom_qd1.yaml，随后引用params_legged_odometry_qd1.yaml；enable_tf与enable_tf_publishing均为true。目录里另一套q1配置的false开关不能当作T1当前缺TF的原因。
- 当前qd1配置的URDF为urdf/QD1-T1_5-URDF-140mm-0309.urdf，实际解析根节点为小写base_link，未发现相机/stereo连接。这与早先参考T1-V2.urdf根BASELINK属于不同模型事实，不能混用；仍缺相机到当前根节点的可验收链。
- 大脑板现有static_transform_publisher的实际参数：base_link到camera_point_cloud，平移全0、roll=-1.570796、pitch=0、yaw=-1.570796；另有全0的map到odom静态发布。它们是部署现状，不是动态定位或head_stereo_right标定有效的证据，来源是否原厂原版仍未确认。
- 运控板本机12秒订阅：/odom=0条、/odom_torso=0条、/tf=0条；/odom/status收到61条，保存的前三条均为UInt8值0（尚未核实枚举语义，不能直接命名为故障/未初始化）。本机也未收到里程计，故问题不能仅归因于大脑板跨板接收。
- 里程计日志最后24000字节显示IMU/关节输入及匹配队列持续处理，近期约97.4–100Hz，所示队列无丢弃；另有同步失败累计告警。输入处理活跃不等于估计器初始化或输出通过，尚未确定无输出根因。

### 结论与下一步

已把缺失链拆成两个独立问题：一是原厂里程计进程存在、输入活跃、开关已开，但本机窗口内无位姿/动态TF输出；二是图像head_stereo_right未连接到经验证的机身坐标。不能靠开启同一个开关或把camera_point_cloud重命名来修好。

下一步先读取/odom/status的枚举定义及启动/初始化日志，核对估计器状态门限与当前MC状态的对应关系；只读确认原因，不通过起身、切形态或修改参数试探。相机侧继续需要配套标定与光心定义证据。时间关联标记维持clock_alignment_verified=false、usable_as_dynamic_transform=false。B仍可开展相机系感知，不能据本轮结果执行底盘目标。

采集完成后本地控制台打印PTP配置时发生GBK编码错误；owners.json已在打印前完整保存，随后本地重新解析成功。该错误不是远程采集失败。本轮无产品代码改动，不重复运行上一轮已通过的9项测试。


## 里程计初始化门控原因确认（批次 20261107_a_odom_gate_010）

本轮P3/P1依赖排查保持只读。先读日志头部发现包含10月旧记录，未拿旧状态推断当前原因；随后限定读取日志最后4,000,000字节、筛选2026-11-07初始化/门控/状态行，并订阅当前MC与odom状态作交叉核查。运行二进制SHA256为241939f8aca8b23df2a2655de7e746d650030759393d30ae98cabf43701ceb70。限定安装目录未发现源码头文件，strings仅作符号辅助，不冒充源码语义。

今天16:16:01日志明确：[OdomStatus] STANDBY (0)。16:16:14的InitRobotStateGate记录state=fallen, action_value=1, valid=true, source=mc, allowed=false, count=0/10；随后EstimatorSwitchState稳定在fallen。当前8秒订阅收到40条/odom/status，全部为0；保存5条MC均current_action.value=1、action_desc=PASSIVE_DEFAULT、form=1、is_moving=false、is_fallen=false。

结合上一轮实际qd1配置的qd1_fallen_action_values=[1,2,3]和enable_init_robot_state_gate=true，已确认当前被动默认动作被里程计映射到不允许初始化的类别。这提供了无里程计输出的直接门控解释，不能据此保证切换状态后全部问题都会消失。配置use_mc_state=false旁注明确QD1动作分类不受该旧开关控制，不能据此说MC门控已关闭。

关键区别：里程计内部fallen分类不是MC实时is_fallen，也不是物理摔倒证据。当前is_fallen=false。form=1且is_moving=false只能支持四足形态/静止状态描述，不能推出已站立使能、估计器就绪、定位可用。

采集工具新增action_value、action_desc、is_fallen诊断字段；时间关联及坐标有效性规则保持不变。6项时间关联及3项RGB-D测试均通过；新增字段尚未重新跑完整RGB-D真机采集，其数据来源已由本轮MC原始样本核实。

没有关闭门控，没有修改原厂动作分类，没有重启或请求起身。当前被动模式仍可继续相机距离/静态外参研究。后续若在用户另行安排的安全站立场景验证里程计，应先保存新MC动作、odom状态、连续位姿/TF和初始化日志；不能预设状态改变必然恢复，也不能以现有静态map→odom证明真实定位。相机head_stereo_right外参问题独立存在，不必等待里程计恢复才研究。

下一项：整理现有相机标定证据，明确当前URDF根坐标与相机安装点之间还缺的定义；在需要新物理量测前给出固定机器人、只移动目标的测量步骤。里程计排查已从未知无输出收敛为已确认的初始化门控，暂不继续重复订阅同一被动状态。


## 标定来源复核、闭环诊断及完整采集回归（011/012）

用户要求自主推进，不反复询问；本轮已完成可独立执行的只读核查、诊断实现和回归，未扩大为运动或修改原厂配置。

011在两板/robot/protected、/robot/software/algorithm/perception、/robot/software/hal_rgbd及机载里程计模型目录，按限定文件类型/大小查找标定副本和配置引用。两板sensor_calib_params.yaml的MD5均为e0f05a320b53a88a6a41ab5ea7682def；限定范围未找到外参声明的01295dd99d25409e4ac2ccc6541baf04。不是整台文件系统或厂家资产均不存在的声明。当前T_cam_imu_200hz旋转、平移、timeshift为非有限值，不能用该备选链构造相机到机身变换。

新增tools/audit_stereo_chain.py，从明确命名、米制的三组刚体矩阵比较两条路径，不输出可执行标定。按照此前已与运行日志逆变换吻合的双目方向，将YAML双目变换解释为left_from_right，毫米转米；body侧依据文件显式p_source=T*p_target约定。计算base_from_left @ left_from_right与base_from_right：平移向量差[-0.0000126351,0.0022049140,0.0018778912]m，模长2.896253mm；旋转差1.06990555度。body两光心距离61.757076mm，双目标定59.495412mm。角度诊断对舍入矩阵作SVD正交投影，不修改原矩阵/原文件。此结果说明在已述方向与单位解释下存在数值矛盾，但不能确定哪一份更接近物理真实值，也不能证明全部误差来自配套版本。

3项新诊断测试通过，覆盖一致链仍不自动验收、方向/单位错误、旋转误差和非法矩阵；现有6项状态关联及3项RGB-D测试亦通过，共12项。全量模型测试不在本轮验证范围。

012用当前采集源代码在大脑板完整运行：paired_without_tf，RGB时间1794043923596148719ns，前后状态差-9.528324/+10.466941ms，均PASSIVE_DEFAULT(1)、is_fallen=false、is_moving=false；动作字段完整保存。修复后的状态关联和新增字段通过真机回归，时钟和动态外参验证标记仍为false。临时采样目录已自动清理，原始数据、源代码与哈希留在本地runs中。

当前剩余工作依赖独立证据：配套标定、真实机身基准与相机安装关系、光心/校正约定和外部量测。仅凭已有图像、两次约数测距和互相矛盾的矩阵，无法唯一恢复正确六自由度外参。未制造单位矩阵/别名TF使流程表面通过。具体恢复条件和测量/验收顺序已整理到docs/A_GEOMETRY_ACCEPTANCE.md。当前任务A几何验收仍未完成；自主只读诊断与采集修复完成，等待新的标定/物理证据才能继续验收，而不是继续重复读取当前被动状态。
