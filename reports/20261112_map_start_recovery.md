# 建图冷启动失败修复与会话恢复

2026-11-12。原会话 20261112_131530_teaching_da87f409 在 13:16:51 发送 START 时 SLAM 下游尚未就绪，原厂调用返回 2002；SLAM 13:16:56 才启动完成。失败日志保留于 runs/20261112_p0_latest_map_failure_001/failure-excerpt.txt。

## 修改

原厂应用启动后，等待已实机核对的 /slam/mapping/start（StartMapping）、/slam/localization/stop（StopLocalization）及 MapCommand 服务可用，再持久化启动意图并发送。未就绪时未发送请求，用户可重试。明确负回复保存 service/code/status/message，状态标为 start_rejected；重试沿用原 task_id/map_name，先核对有无活动任务，同任务已运行只回读，其他任务不接管。超时/未知回执仍保留 start_requested，不能自动重发。Windows 建图启动等待预算从 75 s 调为 135 s，容纳应用冷启动及服务就绪等待。

## 验证与部署

224 项测试通过，包括下游延迟就绪、未发送状态、明确拒绝重试、同任务已运行和其他任务归属、未知回执不重发。34 文件发布为 154ff760b607294e，SHA256 读回、板端语法/模块导入/原厂类型/CLI 通过。证据 runs/20261112_p0_map_start_fix_001/tests.log、deployment.json、local-source-manifest.json。

## 原会话恢复

旧版本没有保存负回复，未直接重发未知请求。一次性恢复脚本在 mapping 文件锁内核对：同一 boot、原录制仍 recording、未设置 teaching-start、原 task_id 和无 start_receipt；当前原厂新鲜 kDefault 且无活动 build；地图列表仍为基线；原厂最新 RosMapCommand 对应本任务且其下游 StartMapping 明确 2002。原 teaching-map.json 备份到板端 teaching-map-before-start-recovery.json，将历史失败及核对证据记入 request_failures，才通过新流程重试同任务。

实机收到同任务 stage=1/state=1，回执 task_id 一致；设置正式示教起点标记后独立回读 capture-status 为 recording，mapping=14。MapBuildState.mapping_type 返回 0（原厂默认），实际发送请求仍为 MANUAL=1，未把该默认字段当作自动探索或手动模式的独立证明。没有导航或速度指令，没有保存地图；同图定位和完整任务仍待用户示教后验证。

证据：probe.json、recovery.json、capture-status.json、teaching-map.json、mapping-trajectory.json、verification.json。用户可以继续原会话，在工作台再点开始示教刷新就绪状态，然后走路线，终点停稳后结束并学习。
