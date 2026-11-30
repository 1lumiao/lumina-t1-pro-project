# tools/ 目录索引

`tools/` 根目录保留 **启元 T1 Pro「元仔」核心主线入口**（示教工作台、地图导航、SSH 双板部署与只读采集、Codex 直控、板端代理及主动倾听）。其余独立支线脚本按主题归入子目录：

- `tools/` 根目录：
  - 示教与地图工作台：`teach_t1_board.py`、`t1_map_workbench.py`、`t1_map_connection.py`、`teach_t1.py`、`windows_tk.py`
  - 对话直控与板端运行：`chat_t1.py`、`t1_control.py`、`t1_agent.py`、`t1_agent_remote.py`、`t1_dialogue_remote.py`、`t1_dialogue_relay.py`、`t1_codex_trigger.py`、`t1_chat_task.py`、`t1_chat_monitor.py`、`t1_workbench_status.py`、`t1_handoff_observe.py`、`t1_upper_peer_gate.py`
  - SSH 采集、相机与标定：`ssh_readonly.py`、`build_readonly_bundle.py`、`collect_platform_readonly.py`、`collect_t1_rgbd.py`、`ssh_rgbd_capture.py`、`recover_t1_camera.py`、`t1_calibration_web.py`、`verify_project.py`
  - 主动倾听（MoMuSE + Whisper）：`active_listening*.py`、`momuse_replay.py`
- `tools/q1_dance/`：启元 Q1 / T1 舞蹈仿真（闪身步、狗熊哆嗦毛）与 PPO/模仿学习训练脚本（19 个）。
- `tools/sim_nav/`：Isaac Sim / MuJoCo / NavDP / InternVLA-N1 / Office PyRUA 离线仿真与场景导入脚本（10 个）。
- `tools/benchmarks/`：离线目标定位（ACE / GSAM / SoM）、电梯仿真基准与评分脚本（11 个）。
