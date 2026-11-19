# 厂家RGB与深度链路接入

目标：模型看厂家真实RGB，在同一视图选目标框，查询对应点云距离。
本地官方SDK仅明确CaptureJpegImage；厂家板载perception日志和配置用于只读核查，
未知图像Topic、处理变换和控制接口不能从名称猜出。

## 本轮代码

`deepseek_factory_camera.py`支持从厂家感知启动日志提取最新rectified K_left/K_right、
图像尺寸和baseline。提取结果只适用于厂家对应的校正图像，不适用于LDC JPEG。

配置`factory-camera-config.json`后，`look`改为订阅实际厂家校正RGB，
匹配采集时间最接近的点云；保留这一对数据，`target_range`在相同投影坐标中测距。
未配置时继续使用既有JPEG，不伪称校正匹配成功。

配置字段：
- image_topic、cloud_topic：现场确认的实际来源。
- image_frame、camera_id：实际图像frame及本应用明确命名的视图。
- image_processing：factory_rectified。
- calibration：现有投影模块的标定字典，包含camera_id、cloud_topic、cloud_frame、
  image_width/image_height、fx/fy/cx/cy、model，以及真实cloud_to_camera_rotation与translation_m。

仅同尺寸、相近时间或相似frame名不能证明投影关系，cloud到校正图像的变换仍需厂家链路依据。
不将seg_mask当RGB，也不将厂家target_bbox矩阵套给原始JPEG。

## 当前外部阻塞

本轮192.168.5.57两次ping未响应，本机192.168.5.72及同网段路由正常。
没有继续SSH设备操作，尚未提取当次厂家日志或确认可订阅校正RGB来源。
上述代码未部署，RGB椅子测距仍未完成，不能声称已接通。

下一次设备可达后：优先读取厂家TargetMarkerProjector的输入与结果语义，
确认其是否已经输出带三维坐标目标；若无可复用结果，再确认校正RGB的发布方式、
同一立体点云的坐标约定，完成真实RGB投影叠加验收。

## 机器人尺寸（用户提供）

身高1.00米；站立时俯视“占地半米”。后者没有明确是宽度、直径、面积或最大外廓，
暂不转换成footprint_radius_m，也不作为自主执行的已测量参数。
