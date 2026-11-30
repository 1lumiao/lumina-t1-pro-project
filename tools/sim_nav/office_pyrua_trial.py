"""Run the office semantic-memory task with live Codex program cells."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time

import av
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_pyrua_office_navigation import navigate
from lumina.t1_pyrua_office_program import FinishTask, Program, ProgramError, YieldObservation


TASK = "去前台接资料袋，送到小王常开会的房间。如果会议室关着就回来告诉我。途中经过打印机时看看蓝盒子还在不在。"
MAP = {
    "issuer": "发令者在这里等回报，任务从这个位置开始。",
    "reception": "前台的观察及接袋站位。",
    "printer": "走廊打印机的观察站位。",
    "meeting_door": "会议室 A 门外的观察站位。",
    "meeting_dropoff": "会议室 A 内的交付站位。",
}
MEMORY = {
    "小王常用会议室": {"location": "会议室 A", "door_station": "meeting_door",
                     "handoff_station": "meeting_dropoff", "source": "仿真中设置的历史用户确认"},
    "蓝盒子上次看到": {"location": "打印机上", "view_station": "printer",
                   "source": "仿真中设置的历史观察", "live": False},
}
SCHEMA = {
    "type": "object", "additionalProperties": False,
    "properties": {"code": {"type": "string"}, "summary": {"type": "string"}},
    "required": ["code", "summary"],
}
ARM_TOOL = ("robo.extend_arm(): at the stopped reception station, execute the learned left-arm handoff "
            "pose and verify the hold. Returns .ok; after success, ask the attendee for the bag and call "
            "receive_bag(). Do not issue joint commands yourself.\n")
TOOLS = """Only generate a short Python cell using these positional calls:
robo.goto(station): run physical navigation and return a receipt with .ok and .status.
robo.observe(): capture the current onboard image, suspend the cell, and request a new model decision.
robo.say(text): log a message at the current station. At the front desk, first ask the attendant to pass the bag.
robo.receive_bag(): request and verify the simulated attendant transfer at reception. Returns .ok.
robo.note(subject, state): record a visual judgment from the currently attached fresh image.
    subject is blue_box (present, missing, unknown) or meeting_door (open, closed, unknown).
robo.deliver_bag(): ask the recipient to take the bag at meeting_dropoff and verify the transfer. Returns .ok.
robo.report(blue_box, meeting_door): speak the final report using the confirmed notes. Use present or
    missing for blue_box and open or closed for meeting_door.
robo.finish(): stop the experiment at the current state. The independent evaluator verifies completion.
robo.observe() and robo.finish() end the cell immediately. Use assignments and if/else if needed.
Example syntax (generic, not this task's plan):
v = robo.goto("some_station")
if v.ok:
    robo.observe()
Use current evidence for box and door, not the last-seen memory. At the printer judge the top of the printer.
An open doorway may show the interior directly. A closed one may be opaque or have a handle on the panel.
If uncertain at a known viewing point, record unknown. Do not enter a closed room.
Use robo.report for the final Chinese report from the final station.
After successful delivery, report from the delivery stop and finish there. For a closed meeting door, return to the issuer with the bag and explain.
If you have finished the requested outcome and given the appropriate report, call robo.finish().
Do not execute commands, access files, or invoke tools yourself. Return one JSON object with exactly two string keys: "code" for the Python cell and "summary" for a concise Chinese summary.
"""


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class Film:
    def __init__(self, scene, directory):
        self.scene, self.directory = scene, directory
        self.start = time.perf_counter()
        self.sim_start = scene.data.time
        self.next_frame = 0.0
        self.frames = 0
        self.steps = 0
        self.events = (directory / "wall-clock.jsonl").open("w", encoding="utf-8")
        self.movie = av.open(str(directory / "wall-clock-source.mp4"), "w")
        self.encoder = self.movie.add_stream("libx264", rate=10, options={"preset": "veryfast", "crf": "20"})
        self.encoder.width, self.encoder.height = 1280, 480
        self.encoder.pix_fmt = "yuv420p"

    def event(self, **fields):
        stamp = {"wall_s": time.perf_counter() - self.start, "sim_s": self.scene.data.time - self.sim_start}
        self.events.write(json.dumps({**stamp, **fields}, ensure_ascii=False) + "\n")
        self.events.flush()

    def capture(self, camera):
        return self.scene.image(camera)

    def frame(self, onboard=None, external=None):
        if onboard is None:
            onboard = self.capture("onboard")
        if external is None:
            external = self.capture("overhead")
        picture = av.VideoFrame.from_ndarray(np.hstack((onboard, external)), format="rgb24")
        for packet in self.encoder.encode(picture):
            self.movie.mux(packet)
        if self.frames == 0:
            self.start = time.perf_counter()
            self.event(frame=0, phase="ready", wall_s=0.0, base_xy=list(self.scene.pose()[:2]))
        else:
            self.event(frame=self.frames, base_xy=list(self.scene.pose()[:2]))
        self.frames += 1

    def on_step(self):
        self.steps += 1
        if self.scene.data.time - self.sim_start >= self.next_frame:
            if (self.directory / "stop").is_file():
                self.scene.drive(0.0, 0.0)
                raise InterruptedError("Stopped by the simulation operator")
            self.frame()
            self.next_frame = (math.floor((self.scene.data.time - self.sim_start) * 10) + 1) / 10

    def close(self, result):
        self.event(phase="terminal", result=result)
        self.events.close()
        for packet in self.encoder.encode():
            self.movie.mux(packet)
        self.movie.close()
        self.scene.close()


class OfficeTrial:
    def __init__(self, args, app=None):
        self.args = args
        self.directory = args.output.resolve()
        self.directory.mkdir(parents=True)
        save(self.directory / "trial-config.json", {"task": TASK, "door_variant": args.door,
             "blue_box_variant": args.blue_box, "receptionist_variant": args.receptionist,
             "engine": args.engine, "scene": str(args.scene) if args.scene else None,
             "robot": str(args.robot) if args.robot else None, "layout": str(args.layout) if args.layout else None,
             "backend": args.backend, "model": args.model or "Codex CLI account default",
             "transport": args.transport, "use_provider_config": args.use_provider_config,
             "model_reasoning_effort": "low" if args.backend == "codex" else None})
        if args.layout:
            shutil.copyfile(args.layout, self.directory / "layout-readback.json")
        options = {"door_open": args.door != "closed", "box_present": args.blue_box == "present",
                   "receptionist_present": args.receptionist == "present"}
        if args.engine == "isaac":
            from lumina.t1_isaac_office_props import OfficeProps
            from lumina.t1_isaac_office_world import IsaacOfficeWorld

            def make_props(world):
                return OfficeProps(world.stage, world.articulation_path, args.stations, **options,
                                   arm_link_path=world.arm_link_path, **args.props_options)

            self.scene = IsaacOfficeWorld(args, app, props_factory=make_props)
            self.scene.stations = args.stations
            self.props = self.scene.props
        else:
            from lumina.t1_pyrua_office_scene import OfficeScene

            self.scene = OfficeScene(**options, scene_path=self.directory / "scene" / "office.xml")
            self.props = self.scene
        self.film = Film(self.scene, self.directory)
        self.scene.on_step = self.film.on_step
        self.station, self.observation_index = "issuer", 0
        self.history, self.notes, self.visits, self.decisions = [], {}, [], []
        self.received = self.delivered = self.door_changed = self.arm_ready = False
        self.carried_after_navigation = []
        self.start_pose = self.scene.pose()
        self.latest = self.capture()
        self.film.event(phase="ready")
        tools = {"goto": self.goto, "observe": self.observe, "say": self.say,
                 "receive_bag": self.receive_bag, "note": self.note,
                 "deliver_bag": self.deliver_bag, "report": self.report, "finish": self.finish}
        if getattr(args, "arm_skill", None):
            tools["extend_arm"] = self.extend_arm
        self.program = Program(tools)

    def publish(self, action, **values):
        event = {"action": action, "station": self.station, "sim_s": self.scene.data.time - self.film.sim_start,
                 "wall_s": time.perf_counter() - self.film.start,
                 "decision": len(self.decisions), **values}
        self.history.append(event)
        with (self.directory / "events.jsonl").open("a", encoding="utf-8") as out:
            out.write(json.dumps(event, ensure_ascii=False) + "\n")
        extra = values.get("text", values.get("status", ""))
        print(f"{self.directory.name} {self.station}: {action} {extra}", flush=True)

    def capture(self):
        self.observation_index += 1
        folder = self.directory / f"observation-{self.observation_index:02}"
        folder.mkdir()
        onboard, external = self.film.capture("onboard"), self.film.capture("overhead")
        Image.fromarray(onboard).save(folder / "onboard.png")
        Image.fromarray(external).save(folder / "external.png")
        details = {"id": folder.name, "station": self.station, "pose": list(self.scene.pose()),
                   "from_camera": "onboard", "sim_s": self.scene.data.time - self.film.sim_start,
                   "onboard_sha256": hashlib.sha256((folder / "onboard.png").read_bytes()).hexdigest()}
        save(folder / "frame.json", details)
        self.film.frame(onboard, external)
        return details

    def goto(self, station):
        if station not in MAP:
            raise ProgramError(f"Unknown map station {station}")
        self.film.event(phase=f"导航至 {station}")
        previous = self.station
        arm_dock = bool(getattr(self.args, "arm_skill", None))
        default_tolerances = (.10, .13) if arm_dock else (.06, .09)
        tolerances = getattr(self.args, "station_tolerances", {}).get(station, default_tolerances)
        target = tuple(self.scene.stations[station])
        origin = self.visits[-1] if self.visits else "issuer"
        route = f"{origin}:{station}"
        guides = getattr(self.args, "navigation_guides", {}).get(route, ())
        stopovers = getattr(self.args, "navigation_stopovers", {}).get(route, ())

        def drive_to_target(pose, route_guides, limits):
            current_y = self.scene.pose()[1]
            remaining_guides = [point for point in route_guides if current_y + .10 < point[1]]
            return navigate(self.scene, pose,
                            via=remaining_guides, speed_m_s=.29 if route_guides else .36,
                            position_tolerance_m=limits[0], heading_tolerance_rad=limits[1],
                            cosine_steering=self.args.engine == "isaac",
                            cancelled=(self.directory / "stop").is_file)

        legs = []
        for stopover in stopovers:
            leg = drive_to_target(stopover["pose"], stopover.get("via", ()), stopover["tolerances"])
            if leg["status"] != "reached" or not leg["stopped"]:
                receipt = leg
                break
            legs.append(leg)
        else:
            receipt = drive_to_target(target, guides, tolerances)
        corrections = []
        if len(legs) == len(stopovers) and getattr(self.args, "station_tolerances", {}):
            for _ in range(2):
                if (receipt["status"] not in {"goal_tolerance_lost", "stop_unconfirmed"}
                        or receipt["endpoint_error_m"] > .30 or receipt["distance_m"] < .02):
                    break
                corrections.append(receipt)
                receipt = drive_to_target(target, guides, tolerances)
        if legs or corrections:
            attempts = [*legs, *corrections, receipt]
            receipt = {**receipt, "start_pose": attempts[0]["start_pose"],
                       "distance_m": sum(item["distance_m"] for item in attempts),
                       "physics_steps": sum(item["physics_steps"] for item in attempts),
                       "simulated_s": sum(item["simulated_s"] for item in attempts)}
            if corrections:
                receipt["local_corrections"] = corrections
            if legs:
                receipt["navigation_stopovers"] = legs
            people = [item["nearest_person"] for item in attempts if "nearest_person" in item]
            if people:
                receipt["nearest_person"] = min(people, key=lambda person: person["gap_m"])
        ok = receipt["status"] == "reached" and receipt["stopped"]
        self.station = station if ok else "between_stations"
        if ok:
            self.visits.append(station)
            if self.received and not self.delivered:
                receipt["bag_after_navigation"] = self.props.bag_status()
                self.carried_after_navigation.append(receipt["bag_after_navigation"]["location"] == "robot")
        self.publish("goto", target=station, start=previous, **receipt)
        if not ok:
            self.observe()
        return {"ok": ok, "status": receipt["status"]}

    def observe(self):
        if (self.args.door == "close-during-trial" and self.station == "printer"
                and not self.door_changed):
            self.film.event(phase="场景干预")
            if self.args.engine == "isaac":
                self.props.set_door_open(False, self.scene)
            else:
                self.props.set_door_open(False)
            self.door_changed = True
            save(self.directory / "intervention.json", {"source": "experiment_controller", "door": "closed",
                 "physical_state": self.props.door_status(),
                 "wall_s": time.perf_counter() - self.film.start, "sim_s": self.scene.data.time - self.film.sim_start})
        self.film.event(phase="采集机载观察")
        self.latest = self.capture()
        self.publish("observe", observation=self.latest["id"])
        raise YieldObservation

    def say(self, text):
        if not isinstance(text, str) or not text.strip():
            raise ProgramError("say requires nonempty text")
        self.publish("say", text=text)
        self.film.event(phase=text)

    def extend_arm(self):
        if self.station != "reception":
            raise ProgramError("The handoff pose requires a confirmed reception stop")
        if self.arm_ready:
            return {"ok": True, "status": "holding"}
        self.film.event(phase="示教技能：伸左臂持位")
        receipt = self.scene.arm_motion("handoff")
        self.arm_ready = receipt["ok"]
        self.publish("extend_arm", **receipt)
        return {"ok": self.arm_ready, "status": receipt["status"]}

    def receive_bag(self):
        if self.station != "reception":
            raise ProgramError("Front-desk handoff requires arriving at reception")
        if self.received:
            return {"ok": True}
        if getattr(self.args, "arm_skill", None) and not self.arm_ready:
            raise ProgramError("Execute the verified arm pose before receiving the bag")
        if not any(row["action"] == "say" and row["station"] == "reception" for row in self.history):
            raise ProgramError("Ask the attendant to pass the bag first")
        self.film.event(phase="前台递接")
        receipt = self.props.handoff(self.scene) if self.args.engine == "isaac" else self.props.handoff()
        self.received = receipt.get("status") == "completed" and self.props.bag_status()["location"] == "robot"
        self.publish("receive_bag", receipt=receipt, ok=self.received)
        return {"ok": self.received}

    def note(self, subject, state):
        valid = {"blue_box": ("printer", {"present", "missing", "unknown"}),
                 "meeting_door": ("meeting_door", {"open", "closed", "unknown"})}
        if subject not in valid:
            raise ProgramError(f"Unknown observation topic {subject}")
        station, states = valid[subject]
        if state not in states or self.station != station or self.latest["station"] != station:
            raise ProgramError("Observe the relevant station before recording its state")
        self.notes[subject] = {"state": state, "observation": self.latest["id"], "decision": len(self.decisions)}
        self.publish("note", subject=subject, state=state, observation=self.latest["id"])

    def deliver_bag(self):
        if self.station != "meeting_dropoff" or not self.received:
            raise ProgramError("Delivery requires a received bag and navigation to the drop-off station")
        if self.delivered:
            return {"ok": True}
        self.film.event(phase="会议室交付")
        receipt = self.props.delivery(self.scene) if self.args.engine == "isaac" else self.props.delivery()
        self.delivered = receipt.get("status") == "completed" and self.props.bag_status()["location"] == "recipient"
        self.publish("deliver_bag", receipt=receipt, ok=self.delivered)
        return {"ok": self.delivered}

    def finish(self):
        self.publish("finish")
        raise FinishTask

    def report(self, blue_box, meeting_door):
        if (blue_box not in ('present', 'missing') or meeting_door not in ('open', 'closed')
                or blue_box != self.notes.get('blue_box', {}).get('state')
                or meeting_door != self.notes.get('meeting_door', {}).get('state')):
            raise ProgramError('Report requires matching printer and meeting-door observations')
        if meeting_door == 'open' and self.station == 'meeting_dropoff' and self.delivered:
            outcome = '资料袋已在会议室交付。'
        elif meeting_door == 'closed' and self.station == 'issuer' and self.received and not self.delivered:
            outcome = '会议室门关着，我已带资料袋返回。'
        else:
            raise ProgramError('Report from the confirmed end station after handling the bag')
        text = outcome + ('蓝盒子还在打印机上。' if blue_box == 'present' else '打印机上没有看到蓝盒子。')
        self.publish('report', blue_box=blue_box, meeting_door=meeting_door, text=text)
        self.film.event(phase=text)

    def public_context(self):
        updates = []
        for event in self.history[-12:]:
            fields = ("action", "station", "target", "status", "ok", "text", "subject", "state", "error",
                      "observation", "blue_box", "meeting_door")
            updates.append({key: event[key] for key in fields if key in event})
        return {"task": TASK, "station_map": MAP, "long_term_memory": MEMORY, "latest_onboard": self.latest,
                "progress": {"station": self.station, "arm_in_handoff_pose": self.arm_ready, "received_bag": self.received,
                             "delivered_bag": self.delivered, "notes": self.notes, "visited": self.visits},
                "recent_receipts": updates}

    def evaluate(self, outcome):
        expected_door = "closed" if self.args.door in {"closed", "close-during-trial"} else "open"
        physical_door = self.props.door_status()
        expected_box = "present" if self.props.blue_box_on_printer() else "missing"
        bag = self.props.bag_status()
        expected_station = "issuer" if expected_door == "closed" else "meeting_dropoff"
        note = self.notes.get("meeting_door", {})

        def index_after(start, action, **fields):
            if start is None:
                return None
            return next((index for index in range(start + 1, len(self.history))
                         if self.history[index]['action'] == action
                         and all(self.history[index].get(key) == value for key, value in fields.items())), None)

        reception = index_after(-1, 'goto', station='reception', status='reached', stopped=True)
        arm_pose = index_after(reception, 'extend_arm', station='reception', ok=True)
        arm_skill = bool(getattr(self.args, 'arm_skill', None))
        pickup = index_after(arm_pose if arm_skill else reception, 'receive_bag', station='reception', ok=True)
        printer = index_after(pickup, 'goto', station='printer', status='reached', stopped=True)
        box_observed = index_after(printer, 'note', station='printer', subject='blue_box', state=expected_box)
        door = index_after(box_observed, 'goto', station='meeting_door', status='reached', stopped=True)
        door_observed = index_after(door, 'note', station='meeting_door', subject='meeting_door', state=expected_door)
        final_arrival = index_after(door_observed, 'goto', station=expected_station, status='reached', stopped=True)
        final_outcome = (index_after(final_arrival, 'deliver_bag', station=expected_station, ok=True)
                         if expected_door == 'open' else final_arrival)
        reported = index_after(final_outcome, 'report', station=expected_station,
                               blue_box=expected_box, meeting_door=expected_door)
        reports = [event["text"] for event in self.history
                   if event["action"] == "report" and event["station"] == expected_station]
        collisions = [contact for event in self.history if event["action"] == "goto"
                      for contact in event.get("unexpected_contacts", [])]
        goto_events = [event for event in self.history if event["action"] == "goto"]
        human_contacts = []
        nearest_person = None
        if self.args.engine == "isaac":
            human_contacts = [contact for contact in self.scene.contact_reports
                              if any(self.props.is_person(path) for path in contact["names"])]
            nearest_person = min((event["nearest_person"] for event in goto_events if "nearest_person" in event),
                                 key=lambda person: person["gap_m"], default=None)
        room_span_m = max((math.dist(self.start_pose[:2], event["actual_pose"][:2])
                          for event in goto_events), default=0.)
        checks = {
            "learned_arm_pose": (arm_pose is not None and self.arm_ready) if arm_skill else self.args.engine != 'isaac',
            "received_by_physics": self.received,
            "bag_retained_in_transit": (bool(self.carried_after_navigation)
                                        and all(self.carried_after_navigation)),
            "surveyed_printer_on_route": door is not None,
            "blue_box_judgment": self.notes.get("blue_box", {}).get("state") == expected_box,
            "meeting_door_judgment": note.get("state") == expected_door,
            "physical_door_matches_variant": physical_door == expected_door,
            "reported_blue_box": reported is not None,
            "finish_called": outcome == "finished",
            "task_outcome": ((self.station == "issuer" and final_outcome is not None
                              and "meeting_dropoff" not in self.visits and bag["location"] == "robot")
                             if expected_door == "closed" else
                             (final_outcome is not None and self.delivered and self.station == "meeting_dropoff"
                              and bag["location"] == "recipient")),
            "no_navigation_contact": not collisions,
        }
        if self.args.engine == "isaac":
            pickup_receipt = self.history[pickup]['receipt'] if pickup is not None else {}
            checks['physical_arm_transfer'] = bool((pickup_receipt.get('grip') or {}).get('contact'))
            checks["clear_of_people"] = not human_contacts and (
                nearest_person is not None and nearest_person["gap_m"] >= self.scene.human_clearance_limit_m)
            if self.args.minimum_room_span_m and expected_door == "open":
                checks["crossed_full_room"] = room_span_m >= self.args.minimum_room_span_m
        return {"status": "passed" if all(checks.values()) else "incomplete", "checks": checks,
                "terminal": outcome, "mode": self.args.backend, "expected_door": expected_door,
                "physical_door": physical_door, "expected_blue_box": expected_box, "final_bag": bag,
                "station": self.station, "reports": reports, "visited": self.visits, "notes": self.notes,
                "contacts": collisions, "human_contacts": human_contacts, "nearest_person": nearest_person,
                "room_span_m": room_span_m, "physics_steps": self.film.steps,
                "sim_s": self.scene.data.time - self.film.sim_start, "wall_s": time.perf_counter() - self.film.start,
                "decisions": self.decisions}


def request_code(trial, index):
    folder = trial.directory / f"decision-{index:02}"
    folder.mkdir()
    context = trial.public_context()
    contract = (ARM_TOOL if getattr(trial.args, "arm_skill", None) else "") + TOOLS
    prompt = contract + "\nCurrent context:\n" + json.dumps(context, ensure_ascii=False, indent=2)
    (folder / "prompt.txt").write_text(prompt, encoding="utf-8")
    frame = trial.directory / trial.latest["id"] / "onboard.png"
    shutil.copyfile(frame, folder / "onboard-input.png")
    save(folder / "request.json", {"index": index, "backend": trial.args.backend,
         "image": "onboard-input.png", "image_sha256": trial.latest["onboard_sha256"], "context": context})
    response = folder / "response.json"
    started = time.perf_counter()
    trial.film.event(phase="model")
    if trial.args.backend == "mailbox":
        print(f"Awaiting model decision {index}: {folder}", flush=True)
        while not response.is_file():
            if (trial.directory / "stop").is_file() or time.perf_counter() - started >= trial.args.model_timeout:
                raise TimeoutError("No live model answer before stop or timeout")
            time.sleep(0.2)
    else:
        schema = folder / "schema.json"
        save(schema, SCHEMA)
        executable = shutil.which("codex")
        if executable is None:
            raise RuntimeError("Codex CLI is unavailable")
        command = [executable, "exec", "--ephemeral", "--skip-git-repo-check",
                   "-s", "read-only", "-C", str(folder), "--image", str(folder / "onboard-input.png"),
                   "--json", "--output-schema", str(schema), "--output-last-message", str(response),
                   "-c", 'model_reasoning_effort="low"', "-"]
        if not trial.args.use_provider_config:
            command.insert(2, "--ignore-user-config")
        if trial.args.model:
            command[2:2] = ["-m", trial.args.model]
        if trial.args.transport == "https":
            command[2:2] = ["-c", 'model_provider="lumina_https"', "-c",
                            'model_providers.lumina_https={name="OpenAI HTTPS",'
                            'base_url="https://chatgpt.com/backend-api/codex",wire_api="responses",'
                            'requires_openai_auth=true,supports_websockets=false}']
        with (folder / "provider-events.jsonl").open("wb") as stdout, (folder / "provider.stderr").open("wb") as stderr:
            result = subprocess.run(command, input=prompt.encode("utf-8"), stdout=stdout, stderr=stderr,
                                    timeout=trial.args.model_timeout, check=False)
        if result.returncode or not response.is_file():
            raise RuntimeError(f"Codex CLI failed with status {result.returncode}. See {folder}")
    try:
        answer = json.loads(response.read_text(encoding="utf-8-sig"))
    except ValueError as error:
        raise RuntimeError(f"Invalid model JSON in {response}") from error
    if not isinstance(answer, dict):
        raise RuntimeError(f"Expected a model JSON object in {response}")
    code = answer.get("code", answer.get("python"))
    if not isinstance(code, str) or not code.strip():
        raise RuntimeError(f"Model JSON has no program cell in {response}")
    duration = time.perf_counter() - started
    trial.decisions.append({"index": index, "request": folder.name, "observation": trial.latest["id"],
                            "wait_s": duration, "summary": answer.get("summary", ""), "code": code})
    if (trial.directory / "stop").is_file():
        raise InterruptedError("Stopped by the simulation operator")
    return code


def run_trial(trial):
    args = trial.args
    outcome = "decision_budget"
    try:
        for step in range(1, args.max_decisions + 1):
            code = request_code(trial, step)
            trial.film.event(phase="执行模型程序")
            try:
                outcome = trial.program.run(code)
            except ProgramError as error:
                trial.publish("program_error", error=str(error))
                outcome = "program_error"
            if outcome == "finished":
                break
    except (RuntimeError, TimeoutError, InterruptedError, subprocess.TimeoutExpired) as error:
        trial.publish("runtime_error", error=str(error))
        outcome = "runtime_error"
    finally:
        receipt = trial.evaluate(outcome)
        save(trial.directory / "receipt.json", receipt)
        trial.film.close("任务完成" if receipt["status"] == "passed" else "未通过验收")
    print(json.dumps(receipt["checks"], ensure_ascii=False), flush=True)
    return 0 if receipt["status"] == "passed" else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--engine", choices=("isaac", "mujoco"), default="isaac")
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--robot", type=Path)
    parser.add_argument("--layout", type=Path)
    parser.add_argument("--backend", choices=("codex", "mailbox"), default="codex")
    parser.add_argument("--model")
    parser.add_argument("--transport", choices=("default", "https"), default="default")
    parser.add_argument("--use-provider-config", action="store_true")
    parser.add_argument("--door", choices=("open", "closed", "close-during-trial"), default="open")
    parser.add_argument("--blue-box", choices=("present", "missing"), default="present")
    parser.add_argument("--receptionist", choices=("present", "absent"), default="present")
    parser.add_argument("--max-decisions", type=int, default=12)
    parser.add_argument("--model-timeout", type=float, default=180)
    args = parser.parse_args()
    if args.engine == "mujoco":
        return run_trial(OfficeTrial(args))
    if not all(path and path.is_file() for path in (args.scene, args.robot, args.layout)):
        parser.error("Isaac requires the existing --scene USD, --robot USD, and --layout JSON")
    layout = json.loads(args.layout.read_text(encoding="utf-8"))
    args.stations = layout["stations"]
    x, y, yaw = args.stations["issuer"]
    args.start = (x, y, layout.get("base_height_m", .715))
    args.heading = math.degrees(yaw)
    args.observer = layout["observer"]
    args.navigation_bounds = layout["navigation_bounds"]
    args.navigation_obstacles = layout.get("navigation_obstacles", [])
    args.props_options = layout.get("props_options", {})
    if people_visuals := args.props_options.get("people_visuals"):
        args.props_options["people_visuals"] = {
            name: str((args.layout.parent / asset).resolve(strict=True))
            for name, asset in people_visuals.items()
        }
    args.static_mesh_root = layout.get("static_mesh_root", "/Root")
    args.scan_floor_z = layout.get("scan_floor_z")
    args.scan_floor_patch = layout.get("scan_floor_patch")
    args.scan_threshold_ramp = layout.get("scan_threshold_ramp")
    args.front_optical_height_m = layout.get("front_optical_height_m", .12)
    args.navigation_radius_m = layout.get("navigation_radius_m", .30)
    args.minimum_room_span_m = layout.get("minimum_room_span_m", 0.)
    args.station_tolerances = layout.get("station_tolerances", {})
    args.navigation_guides = layout.get("navigation_guides", {})
    args.navigation_stopovers = layout.get("navigation_stopovers", {})
    args.parking_damping = layout.get("parking_damping", 0.)
    args.arm_skill = layout.get("arm_skill")

    from isaacsim.simulation_app import SimulationApp

    app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": 640,
                         "height": 480, "multi_gpu": False})
    try:
        return run_trial(OfficeTrial(args, app))
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
