"""Render the recorded episode as a local HTML report with linked evidence."""

import json
from html import escape


RUN_STATUS = {"replay_complete": "回放结束", "awaiting_decision": "等待决策回复",
              "awaiting_feedback": "等待技能反馈", "rejected": "回放中止"}
SKILLS = {"pick_up_object": "抓取物体", "move": "短距离移动", "goto_landmark": "导航到地标",
          "open_door": "开门", "call_elevator": "呼叫电梯", "use_elevator": "乘坐电梯",
          "push_object_on_ground": "推地面物体", "navigate_to_point_on_ground": "靠近目标"}
IMAGES = {"selection.png": "选技能 · SoM", "parameters.png": "选参数 · SoM",
          "push_direction.png": "选推物方向 · SoM"}


def step_card(step, expanded):
    number = step["number"]
    folder = f"step_{number:03}"
    skill = SKILLS.get(step.get("skill"), "技能未选定")
    subtask = escape(step.get("subtask", ""))
    feedback = step.get("feedback")
    if "error" in step:
        badge, tone, detail = "拒绝", "bad", step["error"]
    elif feedback is None:
        waiting = step.get("status") == "validated_replay"
        badge, tone, detail = ("等待技能反馈" if waiting else "等待模型回复"), "wait", ""
    else:
        success = feedback["outcome"] == "succeeded"
        badge, tone = ("反馈成功", "ok") if success else ("反馈失败", "bad")
        detail = f"{feedback['detail']} · 反馈楼层 {feedback['floor_after']}F"
    images = "".join(f'<figure><img src="{folder}/{filename}" alt="{label}">'
                     f'<figcaption>{label}</figcaption></figure>'
                     for filename, label in IMAGES.items() if filename in step.get("artifacts", ()))
    links = " · ".join(f'<a href="{folder}/{name}">{label}</a>' for name, label in
                       (("selection.json", "选择提示词与短期历史"), ("result.json", "决策记录"))
                       if name in step.get("artifacts", ()))
    params = escape(json.dumps(step.get("parameters", {}), ensure_ascii=False, indent=2))
    opened = " open" if expanded else ""
    card = f"""<details id="step-{number}"{opened}>
<summary><span class="num">{number:02}</span><strong>{skill}</strong><span class="tag {tone}">{badge}</span></summary>
<section><p class="meta">{step['floor']}F · {step['history_steps']} 条历史反馈</p><h3>{subtask or skill}</h3>
<div class="frames">{images}</div><p class="meta">预录反馈</p><p>{escape(detail) or badge}</p>
<p class="meta">已校验的模型参数</p><pre>{params}</pre><p>{links}</p></section></details>"""
    return card


def render_report(result):
    steps = result["steps"]
    with_feedback = sum("feedback" in row for row in steps)
    task = escape(result.get("task", "任务尚未载入"))
    error = f'<p class="bad">{escape(result["error"])}</p>' if "error" in result else ""
    cards = "\n".join(step_card(row, row is steps[-1]) for row in steps)
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Lumina · T1 Agent 回放</title><style>
:root {{color-scheme:dark;--base:#121923;--line:#334254;--ink:#edf3fa;--muted:#acbdd1;--accent:#8dd9e1;}}
* {{box-sizing:border-box}}
body {{margin:0;background:var(--base);color:var(--ink);font:16px/1.6 system-ui,"Microsoft YaHei",sans-serif}}
main {{max-width:1000px;margin:auto;padding:clamp(20px,5vw,60px)}}
header {{border-bottom:1px solid var(--line);padding-bottom:24px;margin-bottom:26px}}
h1 {{font-size:clamp(24px,5vw,42px);line-height:1.3;margin:10px 0}}
h2 {{font-size:20px}} h3 {{margin:0 0 12px;font-size:18px}} p {{margin:6px 0 12px}}
a,.eyebrow {{color:var(--accent)}} .eyebrow,.meta {{font-size:13px;letter-spacing:.04em}}
.meta {{color:var(--muted)}} .ok {{color:#91e2b2}} .bad {{color:#ffadb6}} .wait {{color:#f4d49c}}
details {{background:#1c2735;border:1px solid var(--line);border-radius:12px;margin-bottom:12px}}
summary {{cursor:pointer;padding:14px 18px;overflow-wrap:anywhere}}
section {{padding:12px 18px 18px;border-top:1px solid var(--line);overflow-wrap:anywhere}}
.num {{color:var(--muted);margin:0 12px;font-variant-numeric:tabular-nums}}
.tag {{margin-left:12px;font-size:13px}} .frames {{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(min(100%,180px),1fr))}}
figure {{margin:0}} figcaption {{color:var(--muted);font-size:13px}} img {{width:100%;border-radius:8px;background:#101820}}
pre {{white-space:pre-wrap;background:#101820;padding:10px;border-radius:8px;font-size:13px}}
</style></head><body><main><header>
<p class="eyebrow">LUMINA / T1 AGENT · 离线回放</p><h1>{task}</h1>
<p>{RUN_STATUS[result['status']]} · {with_feedback} / {result.get('total_steps', 0)} 步已有反馈</p>
<p class="meta">合成观测 · 预录模型回复及技能反馈</p><a href="result.json">查看完整任务记录</a>{error}
</header><h2>技能时间线</h2>{cards}</main></body></html>
"""
