"""Isaac Sim 6.2 adapter for indoor USD scenes and imported T1 wheels."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np


class IsaacOfficeWorld:
    """Expose measured T1 navigation, contact reports, and synchronized cameras.

    The caller owns SimulationApp and the map survey. An optional props factory
    adds task geometry before the physics reset and can supply dynamic obstacles.
    """

    robot_path = "/LuminaT1"
    articulation_path = robot_path + "/Geometry/planar_support"
    dt = 1 / 120
    frame_size = (640, 480)
    wheel_radius_m = .07
    wheel_track_m = .31843
    drive_axle_offset_m = (.07240245, -.00015)
    wheel_links = ("RL_FOOT_Link", "RR_FOOT_Link")

    def __init__(self, args, app, *, props_factory=None):
        self._scan_floor_z = getattr(args, "scan_floor_z", None)
        self._scan_floor_seam_support = bool(getattr(args, "scan_floor_seam_support", False))
        self.scan_floor_seam_support_events = 0
        self._previous_scan_settings = {}
        try:
            if self._scan_floor_z is not None:
                import carb.settings

                # The dense triangle scan hangs with the default dispatcher.
                self._settings = carb.settings.get_settings()
                for path, value in (("/persistent/physics/numThreads", 0), ("/physics/physxDispatcher", True)):
                    self._previous_scan_settings[path] = self._settings.get(path)
                    self._settings.set(path, value)
            self._initialize(args, app, props_factory)
        except BaseException:
            self._restore_scan_settings()
            raise

    def _restore_scan_settings(self):
        for path, value in self._previous_scan_settings.items():
            if value is None:
                self._settings.destroy_item(path)
            else:
                self._settings.set(path, value)
        self._previous_scan_settings.clear()

    def _initialize(self, args, app, props_factory):
        import omni.physx
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.api.robots import Robot
        from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
        from isaacsim.core.utils.stage import is_stage_loading, open_stage
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
        from isaacsim.robot.wheeled_robots.robots import WheeledRobot
        from isaacsim.sensors.camera import Camera
        from pxr import Gf, PhysxSchema, PhysicsSchemaTools, Sdf, UsdGeom, UsdPhysics

        self.app = app
        self.on_step = None
        self._steps = 0
        self._pose_cache = None
        self._image_step = -1
        self._frames = {}
        self._step_contacts = []
        self._first_contacts = {}
        self.wheel_support_links = set()
        self._actor_path = PhysicsSchemaTools.intToSdfPath
        self.navigation_bounds = tuple(args.navigation_bounds)
        self.navigation_radius_m = float(getattr(args, "navigation_radius_m", .30))
        self.human_clearance_limit_m = .10
        self._human_robot_radius_m = .46
        self._obstacles = tuple(map(tuple, getattr(args, "navigation_obstacles", ())))
        floor_patch = getattr(args, "scan_floor_patch", None)
        self.model = SimpleNamespace(opt=SimpleNamespace(timestep=self.dt))
        self._start_position = np.asarray(args.start, dtype=float)
        self._observer_spec = getattr(args, "observer", (-2.35, 2.35, 2.65, 30, 41))
        self._follow_observer = getattr(args, "follow_observer", True)
        self._front_optical_height_m = float(getattr(args, "front_optical_height_m", .12))
        self._depth_enabled = bool(getattr(args, "depth", False))
        self._arm_skill = getattr(args, "arm_skill", None)
        self.arm_link_path = None
        self._arm_action = None
        self._parked = None
        self._parking_damping = float(getattr(args, "parking_damping", 0.))
        self._articulation_action = ArticulationAction
        self._heading_offset = math.pi if self._arm_skill else 0.0
        if self._arm_skill:
            self.drive_axle_offset_m = tuple(-v for v in self.drive_axle_offset_m)

        if not open_stage(str(args.scene)):
            raise RuntimeError(f"Failed to open indoor scene USD {args.scene}")
        while is_stage_loading():
            app.update()
        self.stage = omni.usd.get_context().get_stage()

        root_path = Sdf.Path(getattr(args, "static_mesh_root", "/Root"))
        self._scan_root = str(root_path) if self._scan_floor_z is not None else None
        self.static_colliders = 0
        while True:
            instances = [prim for prim in self.stage.Traverse()
                         if prim.GetPath().HasPrefix(root_path) and prim.IsInstance()]
            if not instances:
                break
            for prim in instances:
                prim.SetInstanceable(False)
        scan_meshes = [prim for prim in self.stage.Traverse()
                       if prim.GetPath().HasPrefix(root_path) and prim.IsA(UsdGeom.Mesh)]
        for prim in scan_meshes:
            if floor_patch:
                prim = self._replace_scan_floor_faces(UsdGeom, UsdPhysics, prim, floor_patch)
            if prim:
                UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("none")
                if self._scan_root is not None:
                    PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(.01)
                self.static_colliders += 1
        if floor_patch:
            x0, y0, x1, y1 = floor_patch
            floor = UsdGeom.Cube.Define(self.stage, "/OfficeDriveFloor")
            floor.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, self._scan_floor_z - .025))
            floor.AddScaleOp().Set(Gf.Vec3f((x1 - x0) / 2, (y1 - y0) / 2, .025))
            floor.MakeInvisible()
            UsdPhysics.CollisionAPI.Apply(floor.GetPrim()).CreateCollisionEnabledAttr(True)
        if ramp := getattr(args, "scan_threshold_ramp", None):
            self._add_threshold_ramp(UsdGeom, UsdPhysics, ramp)
        if not self.static_colliders:
            raise RuntimeError(f"No static collision meshes under {root_path}")

        self.world = World(physics_dt=self.dt, rendering_dt=.1)
        robot_usd = Path(args.robot).resolve()
        robot_prim = UsdGeom.Xform.Define(self.stage, self.robot_path)
        robot_prim.GetPrim().GetReferences().AddReference(str(robot_usd))
        physics_variant = robot_prim.GetPrim().GetVariantSets().GetVariantSet("Physics")
        if not physics_variant.SetVariantSelection("physx"):
            raise RuntimeError("T1 asset has no selectable PhysX variant")
        support = self.stage.GetPrimAtPath(self.articulation_path)
        if not support.HasAPI(UsdPhysics.ArticulationRootAPI):
            raise RuntimeError("T1 wheel articulation did not compose")
        if self._parking_damping:
            physics_body = PhysxSchema.PhysxRigidBodyAPI.Apply(support)
            self._damping_attributes = (physics_body.CreateLinearDampingAttr(), physics_body.CreateAngularDampingAttr())
            self._running_damping = tuple(attribute.Get() for attribute in self._damping_attributes)
        base_joint = support.GetChild("base_x")
        if not base_joint.IsA(UsdPhysics.Joint):
            raise RuntimeError("T1 planar support joint did not compose")
        for axis in ("rotX", "rotY"):
            limit = UsdPhysics.LimitAPI.Apply(base_joint, axis)
            limit.CreateLowAttr(1.)
            limit.CreateHighAttr(-1.)
        nominal_z = UsdGeom.Xformable(support).ComputeLocalToWorldTransform(0).ExtractTranslation()[2]
        x, y, z = self._start_position
        robot_prim.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), float(z - nominal_z)))
        robot_prim.AddRotateZOp().Set(float(args.heading) - math.degrees(self._heading_offset))
        wheel_joints = ["RL_FOOT_Joint", "RR_FOOT_Joint"]
        if self._arm_skill:
            # WheeledRobot.post_reset switches all joints to velocity mode. Keep
            # the imported position drives on the shoulders and elbow.
            self.robot = self.world.scene.add(Robot(prim_path=self.articulation_path, name="t1_wheels_arm"))
        else:
            self.robot = self.world.scene.add(WheeledRobot(
                prim_path=self.articulation_path, name="wheeled_robot", create_robot=False,
                usd_path=str(robot_usd), wheel_dof_names=wheel_joints,
            ))
        self._drive_controller = DifferentialController(
            name="differential", wheel_radius=self.wheel_radius_m, wheel_base=self.wheel_track_m,
        )
        self.drive(0., 0.)
        if self._arm_skill:
            self.arm_link_path = next((str(prim.GetPath()) for prim in self.stage.Traverse()
                                       if prim.GetName() == self._arm_skill["forearm_link"]
                                       and prim.GetPath().HasPrefix(self.robot_path)), None)
            if self.arm_link_path is None:
                raise RuntimeError(f"T1 USD has no {self._arm_skill['forearm_link']}")

        self.props = props_factory(self) if props_factory is not None else None
        self._prop_obstacles = getattr(self.props, "navigation_obstacles", None)
        self._expected_contact = getattr(self.props, "expected_contact", None)
        for prim in self.stage.Traverse():
            if str(prim.GetPath()).startswith(self.robot_path) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
        self._contact_subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(
            self._collect_contacts,
        )

        self.front = Camera(prim_path="/LuminaRGBD", resolution=self.frame_size)
        self.front.set_focal_length(1.4)
        width, height = self.frame_size
        aperture = 2 * 1.4 * math.tan(math.radians(103 / 2)) * width / height
        self.front.set_horizontal_aperture(aperture)
        self.front.set_clipping_range(.01, 100.)
        self._observer_position = np.asarray(self._observer_spec[:3])
        azimuth, pitch = self._observer_spec[3:]
        self._observer_orientation = euler_angles_to_quats(np.array([0., pitch, azimuth]), degrees=True)
        self.observer = Camera(
            prim_path="/LuminaObserver", position=self._observer_position,
            orientation=self._observer_orientation, resolution=self.frame_size,
        )
        self.observer.set_focal_length(1.4)
        self.observer.set_horizontal_aperture(2.75)

        self.world.reset()
        if self._arm_skill:
            self._wheel_indices = np.asarray([self.robot.get_dof_index(name) for name in wheel_joints],
                                             dtype=np.int32)
            joints = self._arm_skill["joint_targets_rad"]
            self._arm_indices = np.asarray([self.robot.get_dof_index(name) for name in joints], dtype=np.int32)
            self._arm_neutral = self.robot.get_joint_positions(joint_indices=self._arm_indices).copy()
            offsets = self._arm_skill["asset_joint_zero_rad"]
            self._arm_handoff = np.asarray([angle - offsets.get(name, 0.) for name, angle in joints.items()])
            carry = self._arm_skill.get("carry_joint_targets_rad", joints)
            self._arm_carry = np.asarray([carry[name] - offsets.get(name, 0.) for name in joints])
            self._set_arm_target(self._arm_neutral)
        initialize_props = getattr(self.props, "initialize", None)
        if initialize_props is not None:
            initialize_props()
        self.front.initialize()
        if self._depth_enabled:
            self.front.add_distance_to_image_plane_to_frame()
        self.observer.initialize()
        for _ in range(24):
            self.step()

    def _replace_scan_floor_faces(self, geom, physics, prim, patch):
        # Preserve the textured scan and its wall/furniture collisions. Isolate
        # near-floor triangles in the task lane so scan seams do not jam a wheel.
        mesh = geom.Mesh(prim)
        if not all(count == 3 for count in mesh.GetFaceVertexCountsAttr().Get()):
            raise RuntimeError("A scan floor patch requires triangulated collision geometry")
        points = mesh.GetPointsAttr().Get()
        transform = np.asarray(geom.Xformable(prim).ComputeLocalToWorldTransform(0))
        world_points = np.asarray(points) @ transform[:3, :3] + transform[3, :3]
        faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int32).reshape(-1, 3)
        triangles = world_points[faces]
        centers = triangles.mean(axis=1)
        x0, y0, x1, y1 = patch
        in_patch = (centers[:, 0] >= x0) & (centers[:, 0] <= x1) & (centers[:, 1] >= y0) & (centers[:, 1] <= y1)
        near_floor = np.max(triangles[:, :, 2], axis=1) <= self._scan_floor_z + .115
        retained = faces[~(in_patch & near_floor)]
        collision_mesh = geom.Mesh.Define(self.stage, prim.GetPath().AppendChild("OfficeCollisionProxy"))
        collision_mesh.CreatePointsAttr(points)
        collision_mesh.CreateFaceVertexCountsAttr([3] * len(retained))
        collision_mesh.CreateFaceVertexIndicesAttr(retained.ravel().tolist())
        collision_mesh.CreateSubdivisionSchemeAttr("none")
        collision_mesh.MakeInvisible()
        physics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(False)
        return collision_mesh.GetPrim()

    def _add_threshold_ramp(self, geom, physics, ramp):
        left, right = ramp["x_limits"]
        profile = ramp["y_z"]
        base_z = self._scan_floor_z - .02
        points = [
            point
            for y, z in profile
            for point in ((left, y, z), (right, y, z), (left, y, base_z), (right, y, base_z))
        ]
        faces = [(0, 2, 3, 1)]
        for index in range(len(profile) - 1):
            a = 4 * index
            faces.extend((
                (a, a + 1, a + 5, a + 4),
                (a + 2, a + 6, a + 7, a + 3),
                (a, a + 4, a + 6, a + 2),
                (a + 1, a + 3, a + 7, a + 5),
            ))
        n = len(points)
        faces.append((n - 4, n - 3, n - 1, n - 2))
        mesh = geom.Mesh.Define(self.stage, "/MeetingThresholdRampFloor")
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([4] * len(faces))
        mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
        mesh.CreateSubdivisionSchemeAttr(geom.Tokens.none)
        mesh.CreateDisplayColorAttr([(.31, .24, .18)])
        physics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
        physics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")

    @property
    def time(self):
        return self._steps * self.dt

    @property
    def data(self):
        """Expose the step clock to the shared recorder."""
        return self

    def _base(self):
        if self._pose_cache is None:
            position, orientation = self.robot.get_world_pose()
            w, x, y, z = orientation.tolist()
            yaw = math.remainder(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                                 + self._heading_offset, math.tau)
            self._pose_cache = (position, orientation, yaw)
        return self._pose_cache

    def pose(self):
        position, _, yaw = self._base()
        return float(position[0]), float(position[1]), yaw

    def velocity(self):
        x, y, _ = self.robot.get_linear_velocity()
        yaw_rate = self.robot.get_angular_velocity()[2]
        return math.hypot(x, y), float(yaw_rate)

    def drive(self, linear, angular):
        self._request_wheel_hold = linear == 0. and angular == 0.
        if self._arm_skill:
            linear = -linear
        self._wheel_action = self._drive_controller.forward(np.asarray([linear, angular], dtype=float))

    def _apply_wheel_drive(self):
        if self._parking_damping and self._parked != self._request_wheel_hold:
            # Model a stationary brake by dissipating residual motion on the
            # planar support. The scan and all physical contacts remain active.
            self._parked = self._request_wheel_hold
            for attribute, baseline in zip(self._damping_attributes, self._running_damping):
                attribute.Set(self._parking_damping if self._parked else baseline)
        self.robot.apply_action(self._articulation_action(
            joint_velocities=self._wheel_action.joint_velocities, joint_indices=self._wheel_indices))

    def _set_arm_target(self, positions):
        self._arm_action = self._articulation_action(joint_positions=positions, joint_indices=self._arm_indices)

    def arm_motion(self, pose):
        """Track and hold the saved upper-pose action through the native FR joints."""
        if not self._arm_skill or pose not in ("handoff", "carry", "neutral"):
            raise RuntimeError(f"Unsupported T1 arm pose {pose}")
        target = {"neutral": self._arm_neutral, "handoff": self._arm_handoff, "carry": self._arm_carry}[pose]
        start = self.robot.get_joint_positions(joint_indices=self._arm_indices)
        speed = self._arm_skill["max_velocity_rad_s"]
        steps = math.ceil(float(np.max(np.abs(target - start))) / (speed * self.dt))
        self.drive(0., 0.)
        for index in range(1, steps + 1):
            self._set_arm_target(start + (target - start) * (index / steps))
            self.step()
        self._set_arm_target(target)
        samples = []
        window = round(.10 / self.dt) + 1
        limit = self._arm_skill.get("hold_span_limit_rad", .016)
        for _ in range(round(.8 / self.dt) + 1):
            actual = self.robot.get_joint_positions(joint_indices=self._arm_indices)
            if float(np.max(np.abs(actual - target))) <= .07:
                samples.append(actual.copy())
                if len(samples) == window:
                    hold_span = float(np.max(np.ptp(samples, axis=0)))
                    if hold_span <= limit:
                        break
                    samples.pop(0)
            else:
                samples.clear()
            self.step()
        else:
            return {"ok": False, "status": "arm_hold_unconfirmed", "actual_rad": actual.tolist(),
                    "target_rad": target.tolist()}
        return {"ok": True, "status": "holding", "pose": pose, "skill": self._arm_skill["source"],
                "joint_names": list(self._arm_skill["joint_targets_rad"]), "actual_rad": actual.tolist(),
                "target_rad": target.tolist(), "hold_window_s": (window - 1) * self.dt,
                "hold_span_rad": hold_span}

    def step(self):
        self._step_contacts.clear()
        self._pose_cache = None
        if self._arm_skill:
            self._apply_wheel_drive()
            self.robot.apply_action(self._arm_action)
        else:
            self.robot.apply_wheel_actions(self._wheel_action)
        self.world.step(render=False)
        self._steps += 1
        if self.on_step is not None:
            self.on_step()

    def navigation_obstacles(self):
        if self._prop_obstacles is None:
            return self._obstacles
        return (*self._obstacles, *self._prop_obstacles())

    def human_clearance(self, pose):
        return self.props.human_clearance(pose[:2], self._human_robot_radius_m) if self.props else None

    def _scan_wheel_support(self, points):
        floor_z = self._scan_floor_z
        if all(abs(point.position[2] - floor_z) <= .12
               and (abs(point.normal[2]) >= .7 or point.separation > .00025) for point in points):
            return True
        if not self._scan_floor_seam_support:
            return False
        # A scan triangle edge can report an oblique point beside coplanar support.
        support_heights = [point.position[2] for point in points if abs(point.normal[2]) >= .95]
        if support_heights and all(
            abs(point.position[2] - floor_z) <= .025
            and (abs(point.normal[2]) >= .7
                 or (.60 <= abs(point.normal[2]) and 0. <= point.separation <= .00025
                     and min(abs(point.position[2] - height) for height in support_heights) <= .003))
            for point in points
        ):
            self.scan_floor_seam_support_events += 1
            return True
        return False

    def _collect_contacts(self, headers, data):
        robot_prefix = self.robot_path + "/"
        for header in headers:
            if not header.num_contact_data:
                continue
            pair = [str(self._actor_path(int(path))) for path in (header.actor0, header.actor1)]
            inside = [path == self.robot_path or path.startswith(robot_prefix) for path in pair]
            if self.props and self.props.bag_path in pair and not any(inside) and (
                self.props.arm_grip_active or any(self.props.is_person(path) for path in pair)
            ):
                inside = [path == self.props.bag_path for path in pair]
            if inside[0] == inside[1]:
                continue
            robot_link, obstacle = pair if inside[0] else pair[::-1]
            start = header.contact_data_offset
            indices = [i for i in range(start, start + header.num_contact_data) if data[i].separation <= .0005]
            if not indices:
                continue
            if robot_link.endswith(self.wheel_links):
                is_scan = self._scan_root is not None and (
                    obstacle == self._scan_root or obstacle.startswith(self._scan_root + "/")
                )
                if is_scan:
                    is_floor = self._scan_wheel_support([data[i] for i in indices])
                else:
                    is_floor = any(name in obstacle.lower() for name in ("floor", "ground", "carpet"))
                if is_floor:
                    self.wheel_support_links.add(robot_link.rsplit("/", 1)[-1])
                    continue
            if self._expected_contact is not None and self._expected_contact(robot_link, obstacle):
                continue
            names = tuple(sorted(pair))
            points = [
                {"position": [float(data[i].position[k]) for k in range(3)],
                 "normal": [float(data[i].normal[k]) for k in range(3)],
                 "separation": float(data[i].separation)}
                for i in indices[:8]
            ]
            event = {
                "names": names, "sim_time_s": self.time + self.dt, "points": points,
                "penetration_m": max(0., -min(float(data[i].separation) for i in indices)),
            }
            self._first_contacts.setdefault(names, event)
            self._step_contacts.append(event)

    def unexpected_contacts(self):
        return tuple(self._step_contacts)

    @property
    def contact_reports(self):
        return tuple(self._first_contacts.values())

    def invalidate_images(self):
        self._image_step = -1

    def _capture(self):
        if self._image_step == self._steps:
            return
        position, orientation, yaw = self._base()
        if self._arm_skill:
            orientation = np.array([math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)])
        camera_position = position + np.array([
            .09 * math.cos(yaw), .09 * math.sin(yaw), self._front_optical_height_m,
        ])
        self.front.set_world_pose(position=camera_position, orientation=orientation, camera_axes="world")
        if self._follow_observer:
            shift = np.array([*(position[:2] - self._start_position[:2]), 0.])
            self.observer.set_world_pose(position=self._observer_position + shift,
                                         orientation=self._observer_orientation, camera_axes="world")
        width, height = self.frame_size
        for _ in range(24 if not self._frames else 1):
            self.world.render()
            front, overhead = self.front.get_rgba(), self.observer.get_rgba()
            if all(isinstance(image, np.ndarray) and image.shape == (height, width, 4)
                   for image in (front, overhead)):
                self._frames = {"onboard": np.ascontiguousarray(front[:, :, :3]),
                                "overhead": np.ascontiguousarray(overhead[:, :, :3])}
                self._image_step = self._steps
                return
        raise RuntimeError("Isaac camera did not return both Office frames")

    def image(self, camera="onboard"):
        self._capture()
        return self._frames[camera]

    def rgbd(self):
        """Capture the front RGB image, optical depth in meters, and intrinsics."""
        if not self._depth_enabled:
            self.front.add_distance_to_image_plane_to_frame()
            self._depth_enabled = True
            self.invalidate_images()
        rgb = self.image("onboard")
        depth = self.front.get_depth()
        if depth is None or depth.shape != rgb.shape[:2] or not np.isfinite(depth).any():
            raise RuntimeError("Isaac front camera did not return valid optical depth")
        return rgb, depth.copy(), self.front.get_intrinsics_matrix()

    def close(self):
        self.on_step = None
        self._contact_subscription = None
        try:
            self.world.stop()
        finally:
            self._restore_scan_settings()
