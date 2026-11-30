"""Render a captured navigation run at measured wall-clock speed."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import av
from PIL import Image, ImageDraw, ImageFont


PHASES = {
    "init": "初始化导航",
    "system2": "等待 InternVLA-N1 选点",
    "navdp": "等待 NavDP 规划",
    "lightnav": "等待 LightNav-0 规划",
    "model": "等待 Codex 编写程序",
    "navdp_reference": "等待 NavDP 参考图规划",
    "reference_check": "核对示教参考画面",
    "decision": "处理模型结果",
    "camera": "切换机载视角",
    "motion": "执行运动",
    "terminal": "运行结束",
    "导航至 issuer": "返回发令点",
    "导航至 reception": "前往前台",
    "导航至 printer": "前往打印机",
    "导航至 meeting_door": "前往会议室门口",
    "导航至 meeting_dropoff": "前往会议室交付点",
}
OUTCOMES = {
    "reached": "进入终点范围",
    "system2_stop": "System 2 发出 STOP",
    "lightnav_stop": "LightNav-0 发出 STOP",
    "no_progress_trajectory": "NavDP 未给出可继续的轨迹",
    "collision": "检测到接触",
    "time_budget": "达到运行预算",
    "teaching_reached": "已匹配最后一张示教图",
    "teaching_unverified_stop": "模型停止，参考画面未匹配",
}
MODEL_PHASES = ("system2", "navdp", "lightnav", "navdp_reference", "model")
WAIT_PHASES = ("init", *MODEL_PHASES)


def render_timeline(directory, title, font_path, fps, events, frame_count_source, clock):
    duration = events[-1][clock]
    frame_count = max(1, math.ceil(duration * fps))
    font = ImageFont.truetype(font_path, 24)
    small = ImageFont.truetype(font_path, 18)
    header = 76
    wall_clock = clock == "wall_s"
    output = directory / ("dual-view-wall-clock.mp4" if wall_clock else "dual-view-simulation.mp4")

    with av.open(str(directory / "wall-clock-source.mp4")) as source, av.open(str(output), "w") as destination:
        video = source.streams.video[0]
        frames = iter(source.decode(video))
        encoder = destination.add_stream("libx264", rate=fps, options={"preset": "veryfast", "crf": "20"})
        encoder.width, encoder.height = video.width, video.height + header
        encoder.pix_fmt = "yuv420p"
        frame_index = -1
        event_index = 0
        for tick in range(frame_count):
            elapsed = duration if tick == frame_count - 1 else tick / fps
            while event_index < len(events) and events[event_index][clock] <= elapsed:
                event = events[event_index]
                sim = event["sim_s"]
                if "frame" in event:
                    while frame_index < event["frame"]:
                        picture = next(frames).to_image()
                        frame_index += 1
                if "phase" in event:
                    phase = event["phase"]
                    phase_started = event["wall_s"]
                    result = event.get("result")
                event_index += 1
            image = Image.new("RGB", (encoder.width, encoder.height), "#101724")
            image.paste(picture, (0, header))
            draw = ImageDraw.Draw(image)
            draw.text((18, 7), title, font=font, fill="#ffffff")
            timer = (f"墙钟 {elapsed:6.2f} 秒  ·  仿真 {sim:5.2f} 秒" if wall_clock
                     else f"仿真 {elapsed:5.2f} 秒  ·  去掉推理等待")
            draw.text((18, 41), timer, font=small, fill="#d6e1ec")
            state = PHASES.get(phase, phase)
            if not wall_clock and phase in WAIT_PHASES:
                state = "准备执行"
            if wall_clock and phase in WAIT_PHASES:
                state += f"  {elapsed - phase_started:.2f} 秒"
            if result:
                state = OUTCOMES.get(result, result)
            color = "#ffd278" if wall_clock and phase in WAIT_PHASES else "#bce4ff"
            draw.text((encoder.width - 18, 16), state, font=font, fill=color, anchor="ra")
            for packet in encoder.encode(av.VideoFrame.from_image(image)):
                destination.mux(packet)
        if frame_index + 1 != frame_count_source or next(frames, None) is not None:
            raise ValueError("Source media and clock events have different frame counts")
        for packet in encoder.encode():
            destination.mux(packet)
    return frame_count


def render(directory, title, font_path, fps):
    events = [json.loads(line) for line in (directory / "wall-clock.jsonl").read_text(encoding="utf-8").splitlines()]
    if not events or events[0].get("frame") != 0 or events[-1].get("phase") != "terminal":
        raise ValueError("Recording requires a first camera frame and a terminal clock event")
    frame_indices = [event["frame"] for event in events if "frame" in event]
    out_of_order = any(a[clock] > b[clock] for a, b in zip(events, events[1:]) for clock in ("wall_s", "sim_s"))
    if out_of_order or frame_indices != list(range(len(frame_indices))):
        raise ValueError("Recording has invalid clock or frame ordering")

    elapsed_by_phase = Counter()
    calls = Counter()
    for event, next_event in zip(events, events[1:]):
        if "phase" in event:
            phase = event["phase"]
            calls[phase] += 1
        elapsed_by_phase[phase] += next_event["wall_s"] - event["wall_s"]
    wall_frames = render_timeline(directory, title, font_path, fps, events, len(frame_indices), "wall_s")
    sim_frames = render_timeline(directory, title, font_path, fps, events, len(frame_indices), "sim_s")

    summary = {
        "wall_s": events[-1]["wall_s"], "sim_s": events[-1]["sim_s"], "result": events[-1]["result"],
        "phase_wall_s": dict(elapsed_by_phase),
        "requests": {phase: calls[phase] for phase in MODEL_PHASES if phase in MODEL_PHASES[:2] or calls[phase]},
        "source_frames": len(frame_indices), "video_frames": wall_frames, "simulation_video_frames": sim_frames, "fps": fps,
    }
    (directory / "wall-clock-summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--title", required=True)
    parser.add_argument("--font", default="C:/Windows/Fonts/msyh.ttc")
    parser.add_argument("--fps", type=int, default=20)
    args = parser.parse_args()
    if args.fps <= 0:
        parser.error("--fps must be positive")
    render(args.run, args.title, args.font, args.fps)


if __name__ == "__main__":
    main()
