# 机器人模型切换：GPT-6 Astra

本地默认已改为 `gpt-6-astra`，调用 `https://ifeasyai.online/v1/responses`，`store=false`。示教学习使用 high reasoning，实时检查/决策使用 low reasoning；保留 ACE-BRAIN-6 定位辅助及现有任务。Windows 通过 DPAPI 加载专用凭据，经 SSH stdin 注入板端，不误用原 DeepSeek 密钥。

102 项相关测试通过，覆盖 Responses 图文协议、图片顺序和类型、输出不完整/空文本/HTTP 错误拒绝、凭据隔离、定位失败来源、示教和阶段执行回归。模型目录和电脑端真实合成图片调用通过，后者约 20.7 s；仅验证接口，不代表场景识别质量或实际行走效果。

待部署版本 `e512cb40f9a37a17`，共 37 个文件，打包读回 SHA256 一致。证据位于 `runs/20261112_p5_gpt6_astra_switch_001/`。机器人已关机；本轮无连接、部署或运动。收到开机通知后部署并做板端非运动 API 核验，随后重开工作台。

协议依据：[OpenAI Docs：GPT-6 Astra](https://developers.openai.com/api/docs/models/gpt-6-astra)、[迁移指导](https://developers.openai.com/api/docs/guides/latest-model/gpt-6-astra.md#migration-quickstart)。中转接口实际可用性以本轮调用记录为准。
