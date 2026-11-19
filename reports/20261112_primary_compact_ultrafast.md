# 主模型直接决策、输入精简与极速请求

用户要求关闭大晓框选，询问3.2万字符输入是否过多，并要求尝试极速。看到32秒实测后，用户明确要求采用这次配置、部署后自行测试。

原新版运行 `20261112_212410_teaching_28667aad` 仅一次ACE和一次主模型调用：ACE18.321秒完成，gpt-6-astra在91.399秒读超时，未发出运动。旧决策task正文31983字符、instructions6160字符、5张图；这些是字符计数，不是token计数。

本次关闭ACE（也不向板端传ACE凭据），保留原已关闭的stage-check/goal-check；每轮只发一次主模型请求。关节摘要改为索引表格，共享相同列说明与采样解释，JSON去除排版空白，不舍弃原帧、关节、样本、精度或空值。真实归档4帧14关节反向还原与原数据逐值相等。主模型任务正文变为23846字符，instructions5592字符，仍用原5张图。关闭框选后，主模型明确报告的场景身份可保存在历史记忆中，框坐标保持null，不伪造定位框。

运行采用reasoning low、text.verbosity low、service_tier ultrafast；学习仍用原high及输出预算，不申请极速。新增连接/上传、等响应头、读响应体分段计时，分别记录请求和返回服务档位。修正运行超时误写为“重试学习”的文案。

同一归档帧、同一精简输入与当前正式decide_step调用链，电脑端真实HTTP对照：

| 请求 | 总耗时 | 连接上传 | 等响应头 | 结果 |
| --- | ---: | ---: | ---: | --- |
| ultrafast | 32.781秒 | 1.219秒 | 31.547秒 | HTTP200，completed，gpt-6-astra，决策正式解析通过 |
| 默认 | 28.859秒 | 0.953秒 | 27.906秒 | HTTP200，completed，gpt-6-astra，决策正式解析通过 |

两次均未回传service_tier及usage。各一次样本、回复长度可能不同，不能证明ultrafast实际上游生效，也不能将相对旧超时的改善单独归因于某个修改。按用户要求保留ultrafast请求配置；不保证32秒响应。只生成归档画面建议，没有执行建议或机器人运动。

官方依据：[GPT-6 Astra支持的推理档位](https://developers.openai.com/api/docs/models/gpt-6-astra)、[低输出冗长度](https://developers.openai.com/api/docs/guides/deployment-checklist)、[ultrafast HTTP参数](https://developers.openai.com/api/docs/guides/ultrafast-mode)。它们说明官方接口参数，不证明第三方转发商的实际服务等级。

107项离线检查通过。新增无ACE测试初次沿用不存在的G1引用而失败，修正测试按真实配置不填grounding_id后通过；生产目标引用校验未放宽。发布 `a1c20f03a1c5d2c9`，38文件SHA256读回、板端语法及模块导入/配置通过，原任务「进里屋查看情况」版本1召回一致。Windows工作台进程59792、窗口397584已重开，目视确认「gpt-6-astra 直接决策 · 请求极速」、已载入该任务版本1、运行测试按钮可用、语音等待未勾选，未代点运行。证据 `runs/20261112_p5_primary_compact_001/`：probe-ultrafast、probe-default、deployment.json、tests.txt、recall.json、workbench-ready.json。实机后续时延与整趟动作由用户点运行测试验证。
