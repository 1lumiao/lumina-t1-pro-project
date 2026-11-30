"""Exercise NavDP with the archived Lumina T1-V2 wheel simulation."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import requests

from isaac_navdp_trial import pointgoal, relative_goal


def run(args):
    root = ET.parse(args.scene).getroot()
    root.find("compiler").set("meshdir", str(args.meshes.resolve()))
    root.find("asset/texture[@name='sign11f']").set("file", str(args.scene.with_name("11f.png").resolve()))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    joint_addresses = [int(model.jnt_qposadr[model.joint(name).id])
                       for name in ("base_x", "base_y", "base_z", "base_yaw")]
    x, y, z, yaw = joint_addresses
    data.qpos[x], data.qpos[y] = args.start
    mujoco.mj_forward(model, data)
    left, right = (data.xpos[model.body(name).id].copy() for name in ("RL_FOOT_Link", "RR_FOOT_Link"))
    wheel_track = abs(left[1] - right[1])
    # Same support initialization and two wheel actuators as the archived elevator simulation.
    data.qpos[z] = .071 - (left[2] + right[2]) / 2
    for _ in range(400):
        mujoco.mj_step(model, data)

    camera = model.camera("onboard").id
    focal = 240 / math.tan(math.radians(model.cam_fovy[camera]) * .5)
    observer = mujoco.MjvCamera()
    observer.type = mujoco.mjtCamera.mjCAMERA_FREE
    observer.distance, observer.azimuth, observer.elevation = 5.5, 80, -55
    onboard_options, observer_options = mujoco.MjvOption(), mujoco.MjvOption()
    onboard_options.geomgroup[3], observer_options.geomgroup[3] = 1, 0
    scene_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
                   for i in range(model.ngeom)]
    args.output.mkdir(parents=True, exist_ok=False)
    movie = subprocess.Popen([
        "ffmpeg", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x480",
        "-r", "10", "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", str(args.output / "dual-view.mp4"),
    ], stdin=subprocess.PIPE)
    plan_log, contacts = [], []
    stepped = 0
    result = "time_budget"
    try:
        with mujoco.Renderer(model, height=480, width=640) as renderer, requests.Session() as session:
            response = session.post(f"{args.server}/navigator_reset", json={
                "intrinsic": [[focal, 0, 320], [0, focal, 240], [0, 0, 1]],
                "stop_threshold": -3.0, "batch_size": 1,
            }, timeout=60)
            response.raise_for_status()
            for index in range(args.max_plans):
                position = data.qpos[[x, y]]
                if np.linalg.norm(np.asarray(args.goal) - position) < args.goal_radius:
                    result = "reached"
                    break
                renderer.update_scene(data, camera="onboard", scene_option=onboard_options)
                rgb = renderer.render().copy()
                renderer.enable_depth_rendering()
                depth = renderer.render().copy()
                renderer.disable_depth_rendering()
                if index == 0:
                    np.savez_compressed(args.output / "first-rgbd.npz", rgb=rgb, depth_m=depth)
                goal = relative_goal(data.cam_xpos[camera], data.qpos[yaw], args.goal)
                trajectory = pointgoal(session, args.server, rgb, depth, goal) if goal[0] >= 0 else None
                if trajectory is None:
                    linear, bearing = 0.0, math.atan2(goal[1], goal[0])
                else:
                    lookahead = next((p[:2] for p in trajectory if np.linalg.norm(p[:2]) >= .25), trajectory[-1, :2])
                    if np.linalg.norm(lookahead) < .025:
                        result = "no_progress_trajectory"
                        break
                    bearing = math.atan2(lookahead[1], lookahead[0])
                    linear = args.speed * max(math.cos(bearing), 0)
                turning = float(np.clip(2.7 * bearing, -.65, .65))
                plan_log.append({"pose": data.qpos[[x, y, yaw]].tolist(), "goal_local_xy": list(goal),
                                 "trajectory": None if trajectory is None else trajectory.tolist()})
                data.ctrl[:] = [(linear - turning * wheel_track / 2) / .07,
                                (linear + turning * wheel_track / 2) / .07]
                for _ in range(200):
                    mujoco.mj_step(model, data)
                    stepped += 1
                    for contact in data.contact[:data.ncon]:
                        names = [scene_names[contact.geom1], scene_names[contact.geom2]]
                        count = sum(name.startswith("robot_geom_") for name in names)
                        if count == 1 and "floor" not in names and contact.dist < -.0001:
                            contacts.append({"names": names, "depth_m": float(-contact.dist),
                                             "pose": data.qpos[[x, y, yaw]].tolist()})
                            break
                    if stepped % 50 == 0 or contacts:
                        renderer.update_scene(data, camera="onboard", scene_option=onboard_options)
                        front = renderer.render().copy()
                        observer.lookat[:] = [data.qpos[x], data.qpos[y], .4]
                        renderer.update_scene(data, camera=observer, scene_option=observer_options)
                        movie.stdin.write(np.hstack((front, renderer.render())).tobytes())
                    if contacts:
                        break
                if contacts:
                    result = "collision"
                    break
    finally:
        movie.stdin.close()
        movie.wait()
        receipt = {"result": result, "goal_xy": args.goal, "actual_xy": data.qpos[[x, y]].tolist(),
                   "endpoint_error_m": float(np.linalg.norm(np.asarray(args.goal) - data.qpos[[x, y]])),
                   "physics_steps": stepped, "collision": contacts, "plans": plan_log, "wheel_track_m": wheel_track}
        (args.output / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
        print(f"{result}, {stepped} physics steps, {receipt['endpoint_error_m']:.3f} m from target", flush=True)
    if movie.returncode:
        raise RuntimeError("Dual-view recording failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", required=True, type=Path)
    parser.add_argument("--meshes", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--start", nargs=2, type=float, required=True)
    parser.add_argument("--goal", nargs=2, type=float, required=True)
    parser.add_argument("--goal-radius", type=float, default=.25)
    parser.add_argument("--speed", type=float, default=.35)
    parser.add_argument("--max-plans", type=int, default=36)
    parser.add_argument("--server", default="http://127.0.0.1:8891")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
