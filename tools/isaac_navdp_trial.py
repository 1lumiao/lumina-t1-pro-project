"""Run a physics-driven navigation trial with a point goal or a language instruction."""

import argparse
from base64 import b64encode
from io import BytesIO
from importlib.metadata import version
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np
from PIL import Image
import requests


def png(array):
    buffer = BytesIO()
    Image.fromarray(array).save(buffer, format="PNG")
    return buffer.getvalue()


def pose_yaw(orientation):
    w, x, y, z = orientation
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def relative_goal(camera_position, yaw, goal):
    dx, dy = np.asarray(goal) - camera_position[:2]
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy


def pointgoal(client, server, rgb, depth, goal, *, pixel=False, reference=None):
    # The official server decodes uint16 PNG depth at 10,000 units per metre.
    depth_units = np.where(np.isfinite(depth), np.clip(depth, 0, 6.5), 0)
    endpoint = "pixelgoal_step" if pixel else "pointgoal_step"
    files = {"image": ("rgb.png", png(rgb), "image/png"),
             "depth": ("depth.png", png(np.round(depth_units * 10000).astype(np.uint16)), "image/png")}
    if reference is not None:
        endpoint = "imagegoal_step"
        files["goal"] = ("reference.jpg", reference, "image/jpeg")
        data = None
    else:
        data = {"goal_data": json.dumps({"goal_x": [goal[0]], "goal_y": [goal[1]]})}
    response = client.post(
        f"{server}/{endpoint}",
        files=files, data=data, timeout=35,
    )
    response.raise_for_status()
    plan = np.asarray(response.json()["trajectory"], dtype=float)[0]
    if plan.shape != (24, 3) or not np.isfinite(plan).all():
        raise ValueError("Invalid NavDP trajectory")
    return plan


def reset_system2(client, server, instruction):
    reply = client.post(f"{server}/reset", json={"instruction": instruction}, timeout=30)
    reply.raise_for_status()


def language_goal(client, server, output, number, rgb, look_down):
    observation = f"system2-{number:03d}.png"
    image_bytes = png(rgb)
    (output / observation).write_bytes(image_bytes)
    response = client.post(f"{server}/select", json={
        "observation_id": observation, "look_down": look_down, "rgb_png": b64encode(image_bytes).decode("ascii"),
    }, timeout=180)
    response.raise_for_status()
    selection = response.json()
    if selection["action"] == "pixel":
        u, v = selection["pixel_uv"]
        width, height = selection["image_size_wh"]
        selection["camera_pixel_uv"] = [int(u * rgb.shape[1] / width), int(v * rgb.shape[0] / height)]
    return selection


class LightNavError(RuntimeError):
    pass


def lightnav_request(socket, action, **data):
    from websockets.exceptions import WebSocketException

    try:
        socket.send(json.dumps({"action": action, "data": data}))
        message = json.loads(socket.recv(timeout=90))
        reply = message["data"]
        if message["action"] != action or reply["rc"] != 0 or reply.get("seq") != data.get("seq"):
            raise LightNavError(f"LightNav {action}: {reply}")
        return reply
    except (OSError, WebSocketException, ValueError, TypeError, KeyError) as error:
        raise LightNavError(f"LightNav {action}: {error}") from error


def lightnav_wheel_command(waypoint, period, max_speed):
    # Follow the upstream unicycle mapping, capped at the trial's T1 speeds.
    forward, _, yaw = waypoint
    return float(np.clip(forward / period, 0., max_speed)), float(np.clip(yaw / period, -1.4, 1.4))


def scan_wheel_seam_support(points, floor_z):
    # A scan triangle edge can report an oblique, separated point beside a coplanar support point.
    support_heights = [point.position[2] for point in points if abs(point.normal[2]) >= .95]
    if not support_heights:
        return False
    return all(abs(point.position[2] - floor_z) <= .025 and
               (abs(point.normal[2]) >= .7 or
                (.60 <= abs(point.normal[2]) and 0. <= point.separation <= .00025 and
                 min(abs(point.position[2] - height) for height in support_heights) <= .003))
               for point in points)


def run(args, app):
    import omni.physx
    import omni.usd
    from pxr import Gf
    from pxr import PhysxSchema, PhysicsSchemaTools, Sdf, UsdGeom, UsdPhysics

    if version("isaacsim").startswith("4."):
        from omni.isaac.core import World
        from omni.isaac.core.utils.numpy.rotations import euler_angles_to_quats
        from omni.isaac.core.utils.stage import is_stage_loading, open_stage
        from omni.isaac.sensor import Camera
        from omni.isaac.wheeled_robots.controllers.differential_controller import DifferentialController
        from omni.isaac.wheeled_robots.robots import WheeledRobot
    else:
        from isaacsim.core.api import World
        from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
        from isaacsim.core.utils.stage import is_stage_loading, open_stage
        from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
        from isaacsim.robot.wheeled_robots.robots import WheeledRobot
        from isaacsim.sensors.camera import Camera

    if not open_stage(args.scene):
        raise RuntimeError(f"Failed to open {args.scene}")
    while is_stage_loading():
        app.update()

    stage = omni.usd.get_context().get_stage()
    static_colliders = 0
    if args.static_mesh_root:
        # Some stock visual scenes omit collision schemas. Use their static triangle meshes.
        root_path = Sdf.Path(args.static_mesh_root)
        while True:
            instances = [prim for prim in stage.Traverse() if prim.GetPath().HasPrefix(root_path) and prim.IsInstance()]
            if not instances:
                break
            for prim in instances:
                prim.SetInstanceable(False)
        for prim in stage.Traverse():
            if prim.GetPath().HasPrefix(root_path) and prim.IsA(UsdGeom.Mesh):
                UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("none")
                if args.scan_floor_z is not None:
                    # Large scan meshes otherwise generate speculative contacts several centimetres away.
                    PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(.01)
                static_colliders += 1
        if static_colliders == 0:
            raise RuntimeError(f"No geometry under {root_path} for static collision")

    steps_per_frame = 12 if args.t1_wheels else 6
    frame_rate = 10
    physics_hz = frame_rate * steps_per_frame
    world = World(physics_dt=1 / physics_hz, rendering_dt=1 / frame_rate)
    start_orientation = euler_angles_to_quats(np.array([0, 0, args.heading]), degrees=True)
    robot_path = "/LuminaDingo"
    articulation_path = robot_path
    wheel_joints = ["left_wheel_joint", "right_wheel_joint"]
    wheel_links = ("wheel_link",)
    wheel_radius, wheel_track = .0591, .22616
    camera_offset = (0., .3)
    frame_size = (640, 360)
    aperture = 1.88
    if args.t1_wheels:
        # Select the imported PhysX variant and move its containing frame.
        robot_path = "/LuminaT1"
        robot_prim = UsdGeom.Xform.Define(stage, robot_path)
        robot_prim.GetPrim().GetReferences().AddReference(str(args.robot.resolve()))
        if not robot_prim.GetPrim().GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx"):
            raise RuntimeError("T1 asset has no selectable PhysX variant")
        articulation_path = robot_path + "/Geometry/planar_support"
        support = stage.GetPrimAtPath(articulation_path)
        if not support.HasAPI(UsdPhysics.ArticulationRootAPI):
            raise RuntimeError("T1 wheel articulation did not compose")
        # The importer leaves undeclared D6 axes free. The MJCF support has no roll or pitch.
        base_joint = support.GetChild("base_x")
        if not base_joint.IsA(UsdPhysics.Joint):
            raise RuntimeError("T1 planar support joint did not compose")
        for axis in ("rotX", "rotY"):
            limit = UsdPhysics.LimitAPI.Apply(base_joint, axis)
            limit.CreateLowAttr(1.)
            limit.CreateHighAttr(-1.)
        nominal_z = UsdGeom.Xformable(support).ComputeLocalToWorldTransform(0).ExtractTranslation()[2]
        robot_prim.AddTranslateOp().Set(Gf.Vec3d(args.start[0], args.start[1], args.start[2] - nominal_z))
        robot_prim.AddRotateZOp().Set(args.heading)
        wheel_joints = ["RL_FOOT_Joint", "RR_FOOT_Joint"]
        wheel_links = ("RL_FOOT_Link", "RR_FOOT_Link")
        wheel_radius, wheel_track = .07, .31843
        camera_offset = (.09, .12)
        frame_size = (640, 480)
        aperture = 2 * 1.4 * math.tan(math.radians(103 / 2)) * frame_size[0] / frame_size[1]
    robot = world.scene.add(WheeledRobot(
        prim_path=articulation_path, name="wheeled_robot", create_robot=not args.t1_wheels,
        usd_path=str(args.robot.resolve()), wheel_dof_names=wheel_joints,
        position=None if args.t1_wheels else np.asarray(args.start),
        orientation=None if args.t1_wheels else start_orientation,
    ))
    front = Camera(prim_path="/LuminaRGBD", resolution=frame_size)
    front.set_focal_length(1.4)
    front.set_horizontal_aperture(aperture)
    front.set_clipping_range(0.01, 100.0)
    observer_position = np.asarray(args.observer[:3])
    observer_orientation = euler_angles_to_quats(np.array([0, args.observer[4], args.observer[3]]), degrees=True)
    observer = Camera(
        prim_path="/LuminaObserver", position=observer_position,
        orientation=observer_orientation, resolution=frame_size,
    )
    observer.set_focal_length(1.4)
    observer.set_horizontal_aperture(2.75)
    contact_pairs = set()
    first_contact_reports = []
    scan_floor_wheels = set()
    seam_support_events = 0
    scan_root = Sdf.Path(args.static_mesh_root) if args.scan_floor_z is not None else None

    def collect_contacts(headers, data):
        nonlocal seam_support_events
        for header in headers:
            if not header.num_contact_data:
                continue
            pair = [str(PhysicsSchemaTools.intToSdfPath(int(path))) for path in (header.actor0, header.actor1)]
            inside = [path.startswith(robot_path + "/") or path == robot_path for path in pair]
            if inside[0] == inside[1]:
                continue
            robot_link, obstacle = pair if inside[0] else pair[::-1]
            is_wheel = robot_link.endswith(wheel_links)
            start = header.contact_data_offset
            indices = range(start, start + header.num_contact_data)
            if scan_root and Sdf.Path(obstacle).HasPrefix(scan_root):
                # PhysX reports speculative points even at centimetres of separation.
                indices = [i for i in indices if data[i].separation <= .0005]
                if not indices:
                    continue
                # Floors, walls and furniture share the scan collider. Check the supporting face and height.
                if is_wheel and all(
                    abs(data[i].position[2] - args.scan_floor_z) <= .12
                    and (abs(data[i].normal[2]) >= .7 or data[i].separation > .00025)
                    for i in indices
                ):
                    scan_floor_wheels.add(robot_link.rsplit("/", 1)[-1])
                    continue
                if is_wheel and args.scan_floor_seam_support and scan_wheel_seam_support(
                    [data[i] for i in indices], args.scan_floor_z,
                ):
                    scan_floor_wheels.add(robot_link.rsplit("/", 1)[-1])
                    seam_support_events += 1
                    continue
            elif is_wheel and any(name in obstacle.lower() for name in ("floor", "ground", "carpet")):
                continue
            ordered_pair = tuple(sorted(pair))
            if ordered_pair not in contact_pairs:
                points = [{
                    "position": [data[i].position[k] for k in range(3)],
                    "normal": [data[i].normal[k] for k in range(3)],
                    "separation": data[i].separation,
                } for i in indices[:8]]
                first_contact_reports.append({"pair": ordered_pair, "points": points})
                contact_pairs.add(ordered_pair)

    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(robot_path) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
    contacts = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(collect_contacts)
    world.reset()
    front.initialize()
    front.add_distance_to_image_plane_to_frame()
    observer.initialize()
    drive = DifferentialController(name="differential", wheel_radius=wheel_radius, wheel_base=wheel_track)
    camera_pitch = 0.

    def render():
        position, orientation = robot.get_world_pose()
        yaw = pose_yaw(orientation)
        forward_offset, vertical_offset = camera_offset
        camera_position = position + np.array([
            forward_offset * math.cos(yaw), forward_offset * math.sin(yaw), vertical_offset,
        ])
        view = (euler_angles_to_quats(np.array([0., camera_pitch, yaw]))
                if camera_pitch else orientation)
        front.set_world_pose(position=camera_position, orientation=view, camera_axes="world")
        if args.follow_observer:
            shift = np.array([*(position[:2] - args.start[:2]), 0.])
            observer.set_world_pose(position=observer_position + shift, orientation=observer_orientation,
                                    camera_axes="world")
        world.render()
        return position, camera_position, yaw, orientation

    args.output.mkdir(parents=True, exist_ok=False)
    trajectory_log = []
    route = np.asarray([*args.via, args.goal], dtype=float) if args.goal is not None else np.empty((0, 2))
    language_log = []
    lightnav_log = []
    reference_log = []
    active_instruction = args.instruction
    memory = None
    if args.reference_navdp or args.teaching_memory:
        from nav_teaching_memory import TeachingMemory

        memory = TeachingMemory(args.reference_navdp or args.teaching_memory, image_replay=bool(args.reference_navdp))
        if args.teaching_memory:
            active_instruction = memory.current["instruction"]
    no_progress = 0
    waypoint = 0
    arrivals = []
    base_samples = []
    stop_reason = "time_budget"
    for _ in range(2 * steps_per_frame):
        world.step(render=False)
        render()
    position, camera_position, yaw, orientation = render()
    initial_base_pose = [*position.tolist(), *orientation.tolist()]
    print(f"Starting pose {position.tolist()}, yaw {math.degrees(yaw):.1f}°, wheels {robot.wheel_dof_indices}",
          flush=True)
    rgb = np.ascontiguousarray(front.get_rgba()[:, :, :3])
    depth = front.get_depth()
    if depth is None or depth.shape != rgb.shape[:2] or not np.any(np.isfinite(depth)):
        raise RuntimeError("Invalid frame from the RGB-D camera")
    np.savez_compressed(args.output / "first-rgbd.npz", rgb=rgb, depth_m=depth,
                        intrinsic=front.get_intrinsics_matrix())

    client = None if args.lightnav else requests.Session()
    lightnav_socket = None
    lightnav_period = .25  # The public checkpoint consumes four RGB observations per simulated second.
    recording_name = "wall-clock-source.mp4" if args.record_wall_clock else "dual-view.mp4"
    recording_options = ["-preset", "veryfast", "-g", str(frame_rate),
                         "-movflags", "+frag_keyframe+empty_moov"] if args.record_wall_clock else []
    movie = subprocess.Popen([
        "ffmpeg", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{2 * frame_size[0]}x{frame_size[1]}", "-r", str(frame_rate), "-i", "-",
        "-pix_fmt", "yuv420p", "-c:v", "libx264", *recording_options, str(args.output / recording_name),
    ], stdin=subprocess.PIPE)
    stepped = 0
    failure = "navigator_init_error"
    recorded_frames = 0
    clock_origin = None
    last_wall_time = None
    clock_log = (args.output / "wall-clock.jsonl").open("w", encoding="utf-8", buffering=1) if args.record_wall_clock else None

    def clock_event(**fields):
        nonlocal clock_origin, last_wall_time
        if clock_log is None:
            return
        now = time.perf_counter_ns()
        if clock_origin is None:
            clock_origin = now
        last_wall_time = (now - clock_origin) / 1e9
        event = {"wall_s": last_wall_time, "sim_s": stepped / physics_hz, **fields}
        clock_log.write(json.dumps(event) + "\n")

    def capture(**fields):
        nonlocal recorded_frames
        frame = np.hstack((front.get_rgba()[:, :, :3], observer.get_rgba()[:, :, :3]))
        clock_event(frame=recorded_frames, **fields)
        movie.stdin.write(frame.tobytes())
        recorded_frames += 1

    try:
        if clock_log is not None:
            capture(phase="init")
        if args.lightnav:
            from websockets.exceptions import WebSocketException
            from websockets.sync.client import connect

            failure = "lightnav_connection_error"
            try:
                lightnav_socket = connect(args.lightnav, open_timeout=10, close_timeout=2)
            except (OSError, WebSocketException) as error:
                raise LightNavError(str(error)) from error
            lightnav_request(lightnav_socket, "login", clientId=args.output.name)
            lightnav_request(lightnav_socket, "reset")
        else:
            response = client.post(f"{args.server}/navigator_reset", json={
                "intrinsic": front.get_intrinsics_matrix().tolist(), "stop_threshold": -3.0, "batch_size": 1,
            }, timeout=60)
            response.raise_for_status()
            if args.instruction:
                reset_system2(client, args.system2, active_instruction)
        clock_event(phase="decision")
        for _ in range(args.max_plans):
            if contact_pairs:
                stop_reason = "collision"
                break
            while waypoint < len(route):
                error = float(np.linalg.norm(route[waypoint] - position[:2]))
                radius = args.goal_radius if waypoint == len(route) - 1 else args.via_radius
                if error > radius:
                    break
                arrivals.append({"waypoint": waypoint, "time_s": stepped / physics_hz, "error_m": error})
                waypoint += 1
            if args.goal is not None and waypoint == len(route):
                stop_reason = "reached"
                break
            rgb = np.ascontiguousarray(front.get_rgba()[:, :, :3])
            if memory is not None and not camera_pitch:
                clock_event(phase="reference_check")
                check = memory.check(rgb)
                reference_log.append({"time_s": stepped / physics_hz, "base_xy": position[:2].tolist(), **check})
                clock_event(phase="decision")
                if check["matched"]:
                    print(f"Reference at {stepped / physics_hz:.2f}s: matched {check['image']} ({check['inliers']} inliers)", flush=True)
                    if memory.complete:
                        stop_reason = "teaching_reached"
                        break
                    if args.teaching_memory:
                        active_instruction = memory.current["instruction"]
                        if not args.lightnav:
                            failure = "system2_error"
                            reset_system2(client, args.system2, active_instruction)
            if not args.lightnav:
                depth = front.get_depth()
            started = time.perf_counter()
            plan_frames = 4
            selection = None
            turn_target = None
            prediction = None
            goal = None
            use_navdp = False
            if args.lightnav:
                failure = "lightnav_error"
                number = len(lightnav_log)
                observation = f"lightnav-{number:03d}.jpg"
                buffer = BytesIO()
                Image.fromarray(rgb).save(buffer, format="JPEG", quality=95)
                image_bytes = buffer.getvalue()
                (args.output / observation).write_bytes(image_bytes)
                clock_event(phase="lightnav")
                reply = lightnav_request(lightnav_socket, "next", seq=number,
                                         image=b64encode(image_bytes).decode("ascii"), instruction=active_instruction)
                clock_event(phase="decision")
                lightnav_log.append({"observation": observation, "time_s": stepped / physics_hz,
                                     "base_xy": position[:2].tolist(), "yaw_rad": yaw,
                                     "camera_pitch_rad": camera_pitch, "instruction": active_instruction, "response": reply})
                print(f"LightNav at {stepped / physics_hz:.2f}s: {reply.get('raw_text')!r} "
                      f"({reply.get('latency_ms')} ms)", flush=True)
                if reply.get("stop") is True:
                    stop_reason = "teaching_unverified_stop" if memory is not None else "lightnav_stop"
                    break
                try:
                    prediction = np.asarray(reply["actions"]["actions"], dtype=float)
                except (KeyError, TypeError, ValueError) as error:
                    raise LightNavError("LightNav returned no usable trajectory") from error
                if prediction.shape != (10, 3) or not np.isfinite(prediction).all():
                    raise LightNavError("Invalid LightNav trajectory")
                # Sample an average of four observations per second on the existing 10 Hz render grid.
                plan_frames = 2 + number % 2
            elif args.instruction:
                failure = "system2_error"
                clock_event(phase="system2")
                selection = language_goal(client, args.system2, args.output, len(language_log), rgb, bool(camera_pitch))
                clock_event(phase="decision")
                selection.update({"time_s": stepped / physics_hz, "base_xy": position[:2].tolist(),
                                  "yaw_rad": yaw, "camera_pitch_rad": camera_pitch, "instruction": active_instruction})
                language_log.append(selection)
                print(f"System 2 at {stepped / physics_hz:.1f}s: {selection['raw_output']!r}", flush=True)
                command = selection["action"]
                if command in ("stop", "invalid"):
                    stop_reason = "invalid_system2_output"
                    if command == "stop":
                        stop_reason = "teaching_unverified_stop" if memory is not None else "system2_stop"
                    break
                if command == "look_down":
                    if camera_pitch:
                        stop_reason = "repeated_look_down"
                        break
                    clock_event(phase="camera")
                    level_depth = np.array(depth[::16, ::16], copy=True)
                    camera_pitch = math.radians(30)
                    position, camera_position, yaw, orientation = render()
                    # Only advance rendering here. Check for the new depth view before giving its RGB to System 2.
                    fresh_view = False
                    for update in range(8):
                        pitched = front.get_depth()[::16, ::16]
                        common = np.isfinite(level_depth) & np.isfinite(pitched)
                        changes = np.abs(pitched[common] - level_depth[common])
                        if changes.size and np.mean(changes > .1) >= .25:
                            selection["look_down_render_updates"] = update + 1
                            fresh_view = True
                            break
                        world.render()
                    if not fresh_view:
                        stop_reason = "camera_view_not_refreshed"
                        break
                    if clock_log is not None:
                        capture(phase="decision")
                    continue
                camera_pitch = 0.
                goal = selection.get("camera_pixel_uv")
                failure = "navdp_error"
                use_navdp = goal is not None
            elif args.reference_navdp:
                failure = "navdp_reference_error"
                use_navdp = True
            else:
                goal = list(relative_goal(camera_position, yaw, route[waypoint]))
                failure = "navdp_error"
                use_navdp = goal[0] >= 0

            if use_navdp:
                reference = memory.goal_image if args.reference_navdp else None
                clock_event(phase="navdp_reference" if reference is not None else "navdp")
                prediction = pointgoal(client, args.server, rgb, depth, goal, pixel=selection is not None, reference=reference)
                clock_event(phase="decision")
            if args.lightnav:
                linear, angular = lightnav_wheel_command(prediction[0], lightnav_period, args.speed)
            elif prediction is not None:
                lookahead = next((point[:2] for point in prediction if np.linalg.norm(point[:2]) >= .25),
                                 prediction[-1, :2])
                if np.linalg.norm(lookahead) < .025:
                    if selection is not None:
                        selection["execution"] = "navdp_no_progress"
                        no_progress += 1
                        if no_progress < 3:
                            position, camera_position, yaw, orientation = render()
                            if clock_log is not None:
                                capture(phase="decision")
                            continue
                    stop_reason = "no_progress_trajectory"
                    break
                bearing = math.atan2(lookahead[1], lookahead[0])
                linear = args.speed * max(math.cos(bearing), 0.)
                angular = float(np.clip(2.7 * bearing, -1.4, 1.4))
            elif selection is not None:
                linear, angular = 0., 0.
                repeats = selection["action_count"]
                if command == "forward":
                    linear = args.speed
                    plan_frames = repeats * max(1, round(.25 * frame_rate / linear))
                else:
                    turn = math.radians(15) if command == "left" else -math.radians(15)
                    turn_target = turn * repeats
                    angular = float(np.clip(4. * turn_target, -1.4, 1.4))
                    plan_frames = math.ceil(abs(turn_target) * frame_rate / .2) + frame_rate
            else:
                # NavDP clips the forward goal to zero. Turn before requesting a point behind the base.
                linear, angular = 0., float(np.clip(2.7 * math.atan2(goal[1], goal[0]), -1.4, 1.4))
            no_progress = 0
            trajectory_log.append({
                "time_s": stepped / physics_hz, "waypoint": waypoint if args.goal is not None else None,
                "base_xy": position[:2].tolist(), "goal_local_xy": goal if selection is None else None,
                "system2_index": len(language_log) - 1 if selection else None,
                "dt_inference": time.perf_counter() - started,
                "v_m_s": linear, "w_rad_s": angular, "trajectory": None if prediction is None else prediction.tolist(),
            })
            if memory is not None:
                trajectory_log[-1]["reference_image"] = memory.current["image"]
            action = drive.forward(np.array([linear, angular]))
            clock_event(phase="motion")
            turned = 0.
            for _ in range(plan_frames):
                for _ in range(steps_per_frame):
                    robot.apply_wheel_actions(action)
                    world.step(render=False)
                    stepped += 1
                    if contact_pairs:
                        break
                previous_yaw = yaw
                position, camera_position, yaw, orientation = render()
                base_samples.append([stepped / physics_hz, *position.tolist(), yaw])
                capture()
                if contact_pairs:
                    break
                if turn_target is not None:
                    turned += math.remainder(yaw - previous_yaw, 2 * math.pi)
                    remaining = turn_target - turned
                    if abs(remaining) <= math.radians(2):
                        break
                    action = drive.forward(np.array([0., float(np.clip(4. * remaining, -1.4, 1.4))]))
            if turn_target is not None:
                selection["requested_turn_deg"] = math.degrees(turn_target)
                selection["executed_turn_deg"] = math.degrees(turned)
    except (requests.RequestException, LightNavError) as error:
        print(f"{failure}: {error}", flush=True)
        stop_reason = failure
    finally:
        if not recorded_frames:
            capture()
        clock_event(phase="terminal", result=stop_reason)
        if clock_log is not None:
            clock_log.close()
        movie.stdin.close()
        movie.wait()
        if client is not None:
            client.close()
        if lightnav_socket is not None:
            lightnav_socket.close()
        del contacts
        endpoint_error = float(np.linalg.norm(np.asarray(args.goal) - position[:2])) if args.goal else None
        record = {"result": stop_reason, "scene": args.scene, "robot_usd": str(args.robot),
                  "goal_xy": args.goal, "position_xy": position[:2].tolist(), "physics_steps": stepped,
                  "instruction": args.instruction, "system2_decisions": language_log,
                  "robot_profile": "t1_v2_wheels" if args.t1_wheels else "dingo",
                  "wheel_joints": wheel_joints, "route_xy": route.tolist(), "arrivals": arrivals,
                  "via_radius_m": args.via_radius, "goal_radius_m": args.goal_radius,
                  "physics_hz": physics_hz, "simulated_s": stepped / physics_hz,
                  "initial_base_pose_xyz_wxyz": initial_base_pose,
                  "final_base_pose_xyz_wxyz": [*position.tolist(), *orientation.tolist()],
                  "base_samples_t_xyz_yaw": base_samples,
                  "endpoint_error_m": endpoint_error,
                  "static_colliders": static_colliders,
                  "scan_floor_z_m": args.scan_floor_z, "scan_floor_wheels": sorted(scan_floor_wheels),
                  "first_unexpected_contacts": first_contact_reports,
                  "observed_contact_pairs": sorted(contact_pairs), "plans": trajectory_log}
        if args.lightnav:
            record.update(policy="LightNav-0", lightnav_decisions=lightnav_log,
                          model_period_sim_s=lightnav_period, speed_cap_m_s=args.speed)
        if memory is not None:
            record.update(teaching_memory=str(args.reference_navdp or args.teaching_memory),
                          reference_observations=reference_log, reference_matched=memory.index,
                          reference_total=len(memory.entries), reference_mode="image_goal" if args.reference_navdp else "vln_stage")
        if args.scan_floor_seam_support:
            record["scan_floor_seam_support_events"] = seam_support_events
        if last_wall_time is not None:
            record["wall_clock_s"] = last_wall_time
            record["wall_clock_source_frames"] = recorded_frames
        (args.output / "receipt.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    if movie.returncode:
        raise RuntimeError("Dual-view recording failed")
    distance = f", {endpoint_error:.3f} m from target" if endpoint_error is not None else ""
    print(f"{stop_reason}, {stepped} physics steps{distance}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--robot", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--start", required=True, nargs=3, type=float, metavar=("X", "Y", "Z"))
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"))
    target.add_argument("--instruction", help="Text for the selected vision-language navigator")
    target.add_argument("--reference-navdp", type=Path, help="Teaching memory to replay using NavDP image goals")
    parser.add_argument("--teaching-memory", type=Path, help="Use taught stage instructions and RGB place checks in VLN")
    parser.add_argument("--via", action="append", nargs=2, type=float, default=[], metavar=("X", "Y"))
    parser.add_argument("--via-radius", type=float, default=.6)
    parser.add_argument("--heading", type=float, default=0.0)
    parser.add_argument("--observer", required=True, nargs=5, type=float)
    parser.add_argument("--follow-observer", action="store_true")
    parser.add_argument("--t1-wheels", action="store_true", help="Use the imported T1-V2 wheel articulation")
    parser.add_argument("--static-mesh-root", help="USD subtree of static authored meshes to use for collision")
    parser.add_argument("--scan-floor-z", type=float, help="Floor elevation within a single combined scan collider")
    parser.add_argument("--scan-floor-seam-support", action="store_true",
                        help="Use same-height supporting contacts to classify scan floor triangle seams")
    parser.add_argument("--server", default="http://127.0.0.1:8891")
    parser.add_argument("--system2", default="http://127.0.0.1:8892")
    parser.add_argument("--lightnav", help="WebSocket URL for the official LightNav-0 VLN server")
    parser.add_argument("--speed", type=float, default=.3)
    parser.add_argument("--goal-radius", type=float, default=.35)
    parser.add_argument("--max-plans", type=int, default=35)
    parser.add_argument("--record-wall-clock", action="store_true", help="Record monotonic timestamps and media frames")
    args = parser.parse_args()
    if args.instruction is not None and (not args.instruction.strip() or args.via or args.speed <= 0):
        parser.error("language mode requires nonblank text, positive speed and no --via coordinates")
    if args.lightnav and not args.instruction:
        parser.error("--lightnav requires --instruction")
    if args.teaching_memory and not args.instruction:
        parser.error("--teaching-memory requires --instruction")
    if args.reference_navdp and (args.via or args.speed <= 0):
        parser.error("--reference-navdp requires positive speed and no --via coordinates")
    if args.scan_floor_z is not None and not args.static_mesh_root:
        parser.error("--scan-floor-z requires --static-mesh-root")
    if args.scan_floor_seam_support and args.scan_floor_z is None:
        parser.error("--scan-floor-seam-support requires --scan-floor-z")
    if version("isaacsim").startswith("4."):
        from isaacsim import SimulationApp
        renderer = "RayTracedLighting"
    else:
        from isaacsim.simulation_app import SimulationApp
        renderer = "RealTimePathTracing"

    app = SimulationApp({"headless": True, "renderer": renderer, "width": 640, "height": 360, "multi_gpu": False})
    previous_settings = {}
    try:
        if args.scan_floor_z is not None:
            import carb.settings

            # The default dispatcher can hang inside simulate() on this dense scan.
            settings = carb.settings.get_settings()
            for path, value in (("/persistent/physics/numThreads", 0), ("/physics/physxDispatcher", True)):
                previous_settings[path] = settings.get(path)
                settings.set(path, value)
        run(args, app)
    finally:
        for path, value in previous_settings.items():
            if value is None:
                settings.destroy_item(path)
            else:
                settings.set(path, value)
        app.close()


if __name__ == "__main__":
    main()
