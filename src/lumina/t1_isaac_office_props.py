"""Physical task props added to the existing Isaac Sim Office stage."""

from __future__ import annotations

import math
from collections import deque


def _point(pose, forward, left, z):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * forward - s * left, y + s * forward + c * left, z


class OfficeProps:
    """Conditional door, printer and free-body bag for the Isaac office trial.

    Define after SimulationApp starts and before World.reset(). Station triples
    use metres and radians. The arm variant mounts a small hook to an actual T1
    forearm link. External kinematic cradles represent the two people. A reported
    joint can represent a closed grip after measured handle-hook contact.
    """

    ROOT = "/OfficeTaskProps"
    TRAY_Z = .15
    TRAY_FRONT = .52
    HANDLE_BRIDGE_Z = .179
    HOOK_HALF_EXTENTS = (.022, .022, .021)
    ARM_BAG_HALF_HEIGHT = .114
    CRADLE_HALF_HEIGHT = .012
    PERSON_RADIUS_M = .23
    PERSON_KEEP_OUT_M = .50

    def __init__(self, stage, robot_support_path, stations, *, door_open=True,
                 box_present=True, receptionist_present=True, ground_z=0.0,
                 base_support_height=.715, printer_object_xy=None, door_geometry=None,
                 units_m_per_unit=None, arm_link_path=None,
                 arm_hook_local=(-.052, 0., -.230), arm_grip_mode="closed_grip",
                 arm_reception_offset=(.62, .20), people=None, people_visuals=None, reception_desk=None,
                 handoff_envelope=(.105, .16)):
        import omni.physx
        from pxr import Gf, PhysxSchema, PhysicsSchemaTools, Sdf, UsdGeom, UsdPhysics, UsdShade

        self.stage, self.robot_path = stage, str(robot_support_path)
        self.arm_link_path = str(arm_link_path) if arm_link_path else None
        if arm_grip_mode not in ("closed_grip", "contact"):
            raise ValueError("arm_grip_mode must be closed_grip or contact")
        self.arm_grip_mode = arm_grip_mode
        self._handoff_envelope = handoff_envelope
        self._grip_anchor = None
        self._grip_receipt = {}
        self.Gf, self.Sdf = Gf, Sdf
        self.geom, self.physics, self.physx, self.shade = UsdGeom, UsdPhysics, PhysxSchema, UsdShade
        self._decode_path = PhysicsSchemaTools.intToSdfPath
        self._scale = float(units_m_per_unit or UsdGeom.GetStageMetersPerUnit(stage))
        self.ground_z = float(ground_z)
        self.deck_z = self.ground_z + base_support_height + self.TRAY_Z
        self.stations = stations
        self.reception = tuple(stations["reception"])
        self.printer = tuple(stations["printer"])
        self.meeting_door = tuple(stations["meeting_door"])
        self.dropoff = tuple(stations["meeting_dropoff"])
        self.box_present = bool(box_present)
        self.receptionist_present = bool(receptionist_present)
        self._texture_free_materials = {}
        self._obstacles = []
        self._people = {}
        self._people_layout = people or {}
        self._people_visuals = people_visuals or {}
        self._supports = {}
        self._contact_pairs = {}
        self._members = {}
        self._panel_home = {}
        self._panel_open = {}
        UsdGeom.Xform.Define(stage, self.ROOT)
        if self.arm_link_path:
            self._build_arm_pickup(arm_hook_local, arm_reception_offset)
        else:
            self._build_robot_tray()
            self._build_reception()
        self._build_printer(printer_object_xy)
        self._build_door(door_geometry or {}, door_open)
        if reception_desk:
            self._build_reception_desk(reception_desk)
        if not self.arm_link_path:
            self._build_recipient()
        self._subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(
            self._collect_contacts,
        )

    def initialize(self):
        """Keep reset-generated contacts and the initial stage placement."""

    def _vector(self, position):
        return self.Gf.Vec3d(*(float(v) / self._scale for v in position))

    def _xf(self, path, position, yaw, *, kinematic=False):
        obj = self.geom.Xform.Define(self.stage, path)
        translate, rotate = obj.AddTranslateOp(), obj.AddRotateZOp()
        translate.Set(self._vector(position))
        rotate.Set(math.degrees(yaw))
        if kinematic:
            self.physics.RigidBodyAPI.Apply(obj.GetPrim()).CreateKinematicEnabledAttr(True)
        return obj.GetPrim(), translate, rotate

    def _move(self, actor, position, yaw=None):
        _, translate, rotate = self._members[actor]
        translate.Set(self._vector(position))
        if yaw is not None:
            rotate.Set(math.degrees(yaw))

    def _material(self, color):
        material = self._texture_free_materials.get(color)
        if material is None:
            path = self.ROOT + "/Looks/Mat" + str(len(self._texture_free_materials))
            material = self.shade.Material.Define(self.stage, path)
            shader = self.shade.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", self.Sdf.ValueTypeNames.Color3f).Set(self.Gf.Vec3f(*color))
            shader.CreateInput("roughness", self.Sdf.ValueTypeNames.Float).Set(.72)
            shader.CreateOutput("surface", self.Sdf.ValueTypeNames.Token)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            self._texture_free_materials[color] = material
        return material

    def _cube(self, path, position, half_size, color, *, physical=False, friction=None):
        cube = self.geom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(2.0)
        cube.AddTranslateOp().Set(self._vector(position))
        cube.AddScaleOp().Set(self.Gf.Vec3f(*(float(v) / self._scale for v in half_size)))
        cube.CreateDisplayColorAttr([self.Gf.Vec3f(*color)])
        prim = cube.GetPrim()
        binding = self.shade.MaterialBindingAPI.Apply(prim)
        binding.Bind(self._material(color))
        if physical:
            self.physics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
            collision = self.physx.PhysxCollisionAPI.Apply(prim)
            collision.CreateContactOffsetAttr(.005 / self._scale)
            collision.CreateRestOffsetAttr(0.)
        if friction is not None:
            material = self.shade.Material.Define(self.stage, self.ROOT + f"/Looks/Friction{int(friction * 100)}")
            physics = self.physics.MaterialAPI.Apply(material.GetPrim())
            physics.CreateStaticFrictionAttr(friction)
            physics.CreateDynamicFrictionAttr(friction)
            physics.CreateRestitutionAttr(0.)
            physx = self.physx.PhysxMaterialAPI.Apply(material.GetPrim())
            physx.CreateFrictionCombineModeAttr("min" if friction < .16 else "average")
            binding.Bind(material, materialPurpose="physics")
        return prim

    def _actor(self, name, position, yaw, *, kinematic=True):
        path = self.ROOT + "/" + name
        self._members[name] = self._xf(path, position, yaw, kinematic=kinematic)
        return path

    def _obstacle(self, pos, half, yaw):
        dx = abs(math.cos(yaw)) * half[0] + abs(math.sin(yaw)) * half[1]
        dy = abs(math.sin(yaw)) * half[0] + abs(math.cos(yaw)) * half[1]
        return pos[0] - dx, pos[1] - dy, pos[0] + dx, pos[1] + dy

    def _build_robot_tray(self):
        self.tray_path = self.robot_path + "/OfficeDocumentTray"
        self._xf(self.tray_path, (0., 0., self.TRAY_Z), 0.)
        base = (.16, .26, .29)
        rim = (.37, .48, .50)
        self._cube(self.tray_path + "/Deck", (.309, 0, -.012), (.211, .232, .012),
                   base, physical=True, friction=.75)
        self._cube(self.tray_path + "/RearRim", (.098, 0, .027), (.010, .231, .027),
                   rim, physical=True)
        for name, side in (("LeftRim", 1.), ("RightRim", -1.)):
            self._cube(self.tray_path + "/" + name, (.306, side * .227, .022),
                       (.207, .012, .023), rim, physical=True)
        self._supports[self.tray_path + "/Deck"] = "robot"

    def _build_arm_pickup(self, arm_hook_local, reception_offset):
        """Mount the hook and stage a free, upright handled bag on a cradle."""
        if not self.stage.GetPrimAtPath(self.arm_link_path).HasAPI(self.physics.RigidBodyAPI):
            raise ValueError(f"Arm hook parent is not a PhysX rigid link: {self.arm_link_path}")
        self.hook_path = self.arm_link_path + "/OfficeHandoffHook"
        self._xf(self.hook_path, arm_hook_local, 0.)
        self._cube(self.hook_path + "/Seat", (0., 0., 0.), self.HOOK_HALF_EXTENTS,
                   (.43, .46, .49), physical=True, friction=.66)
        self._supports[self.hook_path + "/Seat"] = "robot"

        z = self.deck_z - .125
        self._pickup_rest = _point(self.reception, *reception_offset, z)
        self._receive_rest = _point(self.dropoff, .72, .17, z)
        crimson = (.32, .25, .23)
        self._build_cradle("ReceptionCradle", self._pickup_rest, self.reception[2], crimson, "reception",
                           physical=not self.receptionist_present)
        self._build_cradle("RecipientCradle", self._receive_rest, self.dropoff[2], crimson, "recipient")

        foot = self._pickup_rest[:2]
        center = (*foot, z + self.CRADLE_HALF_HEIGHT + self.ARM_BAG_HALF_HEIGHT + .002)
        self.bag_path = self._actor("DocumentBag", center, self.reception[2], kinematic=False)
        bag = self._members["DocumentBag"][0]
        self.physics.RigidBodyAPI.Apply(bag).CreateRigidBodyEnabledAttr(True)
        self._bag_robot_filter = self.physics.FilteredPairsAPI.Apply(bag).CreateFilteredPairsRel()
        hold_link = self.Sdf.Path(self.arm_link_path)
        self._grasp_body_paths = [
            prim.GetPath() for prim in self.stage.Traverse()
            if prim.GetPath().HasPrefix(hold_link) and prim.HasAPI(self.physics.RigidBodyAPI)
        ]
        if self.receptionist_present:
            # During the scripted human approach, avoid a kinematic holder
            # pushing the robot. The hook/handle overlap is queried separately.
            root = self.Sdf.Path(self.robot_path)
            self._bag_robot_filter.SetTargets([
                prim.GetPath() for prim in self.stage.Traverse()
                if prim.GetPath().HasPrefix(root) and prim.HasAPI(self.physics.RigidBodyAPI)
            ])
        self.physics.MassAPI.Apply(bag).CreateMassAttr(.24)
        self.physx.PhysxContactReportAPI.Apply(bag).CreateThresholdAttr(0.)
        self._cube(self.bag_path + "/Shell", (0, 0, 0), (.024, .144, self.ARM_BAG_HALF_HEIGHT),
                   (.81, .54, .27), physical=True, friction=.58)
        self._cube(self.bag_path + "/Flap", (-.025, 0, .044), (.005, .138, .055), (.93, .68, .38))
        self._cube(self.bag_path + "/Clasp", (-.030, 0, .027), (.004, .019, .010), (.28, .23, .19))
        handle = (.24, .18, .13)
        self._cube(self.bag_path + "/HandleBridge", (0, 0, self.HANDLE_BRIDGE_Z),
                   (.012, .063, .010), handle, physical=True, friction=.65)
        for name, side in (("Left", 1), ("Right", -1)):
            self._cube(self.bag_path + "/Handle" + name, (0., side * .055, .144),
                       (.012, .009, .035), handle, physical=True, friction=.65)
        if self.receptionist_present:
            self._person("Receptionist", _point(self.reception, 1.12, .33, self.ground_z),
                         self.reception[2], (.20, .40, .38))
        self._person("Recipient", _point(self.dropoff, 1.13, .33, self.ground_z),
                     self.dropoff[2], (.38, .25, .27))
        self._grip = self.physics.FixedJoint.Define(self.stage, self.ROOT + "/ClosedGrip")
        self._grip.CreateBody0Rel().SetTargets([self.Sdf.Path(self.arm_link_path)])
        self._grip.CreateBody1Rel().SetTargets([self.Sdf.Path(self.bag_path)])
        self._grip.CreateJointEnabledAttr(False)
        self._grip.CreateCollisionEnabledAttr(True)
        self._grip.CreateExcludeFromArticulationAttr(True)
        self._attendant_grip = self.physics.FixedJoint.Define(self.stage, self.ROOT + "/AttendantGrip")
        cradle = self.ROOT + "/ReceptionCradle"
        self._attendant_grip.CreateBody0Rel().SetTargets([self.Sdf.Path(cradle)])
        self._attendant_grip.CreateBody1Rel().SetTargets([self.Sdf.Path(self.bag_path)])
        self._attendant_grip.CreateCollisionEnabledAttr(False)
        self._attendant_grip.CreateLocalPos0Attr(self.Gf.Vec3f(
            0., 0., (center[2] - z) / self._scale))
        self._attendant_grip.CreateJointEnabledAttr(self.receptionist_present)
        self._attendant_holding = self.receptionist_present
        self._recipient_path = self.ROOT + "/RecipientCradle"
        self._recipient_grip = self.physics.FixedJoint.Define(self.stage, self.ROOT + "/RecipientGrip")
        self._recipient_grip.CreateBody0Rel().SetTargets([self.Sdf.Path(self._recipient_path)])
        self._recipient_grip.CreateBody1Rel().SetTargets([self.Sdf.Path(self.bag_path)])
        self._recipient_grip.CreateCollisionEnabledAttr(True)
        self._recipient_grip.CreateJointEnabledAttr(False)
        self._recipient_anchor = None

    def _build_cradle(self, name, position, yaw, color, label, *, physical=True):
        path = self._actor(name, position, yaw)
        self._cube(path + "/Support", (0, 0, 0), (.085, .166, self.CRADLE_HALF_HEIGHT),
                   color, physical=physical, friction=.71 if physical else None)
        self._cube(path + "/Hand", (.063, .183, .028), (.026, .047, .022), (.62, .44, .31))
        self._supports[path] = label
        for name, side in (("Front", 1), ("Back", -1)):
            self._cube(path + "/" + name, (side * .071, 0, .045),
                       (.012, .164, .034), color, physical=physical)

    def _matrix(self, path):
        prim = self.stage.GetPrimAtPath(path)
        return self.geom.Xformable(prim).ComputeLocalToWorldTransform(0)

    def _link_space_bag_origin(self, path):
        return self._matrix(path).GetInverse().Transform(
            self._matrix(self.bag_path).ExtractTranslation(),
        )

    def _secure_grip(self, joint, parent):
        # The two local frames coincide at the measured current pose. Authoring
        # them preserves the free bag pose while the constraint adds custody.
        anchor = self._matrix(self.bag_path) * self._matrix(parent).GetInverse()
        position, rotation = anchor.ExtractTranslation(), anchor.ExtractRotationQuat()
        joint.CreateLocalPos0Attr().Set(self.Gf.Vec3f(*(float(v) for v in position)))
        imaginary = self.Gf.Vec3f(*(float(v) for v in rotation.GetImaginary()))
        joint.CreateLocalRot0Attr().Set(self.Gf.Quatf(float(rotation.GetReal()), imaginary))
        joint.CreateLocalPos1Attr().Set(self.Gf.Vec3f(0., 0., 0.))
        joint.CreateLocalRot1Attr().Set(self.Gf.Quatf(1.))
        joint.GetCollisionEnabledAttr().Set(False)
        joint.GetJointEnabledAttr().Set(True)
        return tuple(float(v) for v in position)

    def hook_pose(self):
        if not self.arm_link_path:
            return None
        return self._position(self.hook_path)

    def _build_reception(self):
        yaw = self.reception[2]
        z = self.deck_z + .13
        palette = (.21, .30, .29)
        for name, side in (("ReceptionPaddleLeft", 1.), ("ReceptionPaddleRight", -1.)):
            here = _point(self.reception, .306, side * .105, z)
            path = self._actor(name, here, yaw)
            self._panel_home[name] = here
            self._panel_open[name] = _point(self.reception, .306, side * .345, z)
            self._cube(path + "/Support", (0, 0, 0), (.17, .104, .012),
                       palette, physical=True, friction=.05)
            self._cube(path + "/Handle", (.16, side * .074, .028),
                       (.023, .023, .019), (.58, .48, .35))
            self._supports[path] = "reception"
        here = _point(self.reception, .306, 0, z + .012 + .021 + .004)
        self.bag_path = self._actor("DocumentBag", here, yaw, kinematic=False)
        bag = self._members["DocumentBag"][0]
        self.physics.RigidBodyAPI.Apply(bag).CreateRigidBodyEnabledAttr(True)
        self.physics.MassAPI.Apply(bag).CreateMassAttr(.24)
        self.physx.PhysxContactReportAPI.Apply(bag).CreateThresholdAttr(0.)
        self._cube(self.bag_path + "/Shell", (0, 0, 0), (.114, .152, .021),
                   (.82, .55, .30), physical=True, friction=.61)
        self._cube(self.bag_path + "/Flap", (-.018, 0, .020), (.089, .145, .004), (.95, .72, .40))
        self._cube(self.bag_path + "/Clasp", (.068, 0, .025), (.015, .022, .004), (.27, .22, .15))
        self._cube(self.bag_path + "/Handle", (-.124, 0, .002), (.008, .061, .009), (.20, .16, .12))
        if self.receptionist_present:
            self._person("Receptionist", _point(self.reception, 1.18, .27, self.ground_z),
                         yaw, (.20, .40, .38))

    def _person(self, name, position, yaw, color):
        if name in self._people_layout:
            x, y, yaw = self._people_layout[name]
            position = (x, y, self.ground_z)
        path = self._actor(name, position, yaw, kinematic=False)
        self._people[path] = tuple(position[:2])
        skin = (.61, .41, .31)
        colliders = [self._cube(path + "/Torso", (0, 0, 1.08), (.11, .19, .26), color, physical=True)]
        for side_name, side in (("Left", 1), ("Right", -1)):
            colliders.append(self._cube(path + "/" + side_name + "Leg",
                                        (0, side * .085, .40), (.075, .067, .39),
                                        (.17, .18, .19), physical=True))
            colliders.append(self._cube(path + "/" + side_name + "UpperArm",
                                        (0, side * .192, .985), (.071, .037, .20),
                                        color, physical=True))
        colliders.append(self._cube(path + "/Shoes", (.035, 0, .045), (.11, .15, .043),
                                    (.10, .10, .11), physical=True))
        head = self.geom.Sphere.Define(self.stage, path + "/Head")
        head.CreateRadiusAttr(.117 / self._scale)
        head.AddTranslateOp().Set(self._vector((-.007, 0, 1.47)))
        self.shade.MaterialBindingAPI.Apply(head.GetPrim()).Bind(self._material(skin))
        self.physics.CollisionAPI.Apply(head.GetPrim()).CreateCollisionEnabledAttr(True)
        if asset := self._people_visuals.get(name):
            visual = self.geom.Xform.Define(self.stage, path + "/Visual")
            visual.AddScaleOp().Set(self.Gf.Vec3f(1. / self._scale))
            visual.GetPrim().GetReferences().AddReference(asset)
            for collider in (*colliders, head.GetPrim()):
                self.geom.Imageable(collider).MakeInvisible()
        radius = self.PERSON_KEEP_OUT_M
        self._obstacles.append(self._obstacle(position, (radius, radius), 0.))

    def _build_reception_desk(self, options):
        x, y, yaw = options
        position = (x, y, self.ground_z)
        path = self._actor("ReceptionDesk", position, yaw, kinematic=False)
        oak = (.57, .42, .26)
        self._cube(path + "/Worktop", (0, 0, .745), (.29, .49, .032), oak, physical=True)
        self._cube(path + "/Front", (.245, 0, .355), (.022, .46, .355), (.30, .26, .21), physical=True)
        for name, side in (("Left", 1), ("Right", -1)):
            self._cube(path + "/" + name, (0, side * .449, .35), (.27, .027, .35), oak, physical=True)
        self._obstacles.append(self._obstacle(position, (.29, .49), yaw))

    def is_person(self, path):
        return any(path == prefix or path.startswith(prefix + "/") for prefix in self._people)

    def human_clearance(self, xy, robot_radius_m):
        if not self._people:
            return None
        name, advanced = min(self._people.items(), key=lambda person: math.dist(xy, person[1]))
        return {"person": name.rsplit("/", 1)[1],
                "gap_m": math.dist(xy, advanced) - robot_radius_m - self.PERSON_RADIUS_M}

    def _build_printer(self, printer_object_xy):
        yaw = self.printer[2]
        here = _point(self.printer, .91, 0, self.ground_z)
        if printer_object_xy is not None:
            here = (*map(float, printer_object_xy), self.ground_z)
        path = self._actor("Printer", here, yaw, kinematic=False)
        self._cube(path + "/Cabinet", (0, 0, .35), (.255, .302, .35), (.50, .43, .35), physical=True)
        self._obstacles.append(self._obstacle(here, (.255, .302), yaw))
        self._cube(path + "/LowerShell", (0, 0, .745), (.238, .290, .053), (.23, .25, .25), physical=True)
        self._cube(path + "/PrinterShell", (0, 0, .870), (.242, .294, .076), (.88, .89, .87), physical=True)
        self._cube(path + "/Lid", (.007, 0, .959), (.236, .275, .015), (.68, .71, .70), physical=True)
        self._cube(path + "/PaperSlot", (-.245, 0, .843), (.007, .165, .025), (.14, .16, .17))
        self._cube(path + "/Page", (-.278, 0, .817), (.078, .104, .004), (.92, .91, .84))
        self._cube(path + "/Light", (-.220, .237, .945), (.021, .022, .012), (.22, .76, .38))
        self._printer_lid = path + "/Lid"
        if self.box_present:
            self.blue_path = self._actor("BlueBox", _point((*here[:2], yaw), .019, 0, here[2] + 1.04),
                                         yaw, kinematic=False)
            box = self._members["BlueBox"][0]
            self.physics.RigidBodyAPI.Apply(box).CreateRigidBodyEnabledAttr(True)
            self.physics.MassAPI.Apply(box).CreateMassAttr(.22)
            self.physx.PhysxContactReportAPI.Apply(box).CreateThresholdAttr(0.)
            self._cube(self.blue_path + "/Carton", (0, 0, 0), (.077, .111, .061), (.04, .21, .77), physical=True)
            self._cube(self.blue_path + "/Lid", (0, 0, .058), (.080, .114, .006), (.06, .37, .98))

    def _build_door(self, options, is_open):
        yaw = float(options.get("yaw", self.meeting_door[2]))
        center = options.get("center_xy", _point(self.meeting_door, .86, 0, self.ground_z)[:2])
        floor = float(options.get("floor_z", self.ground_z))
        self._door_width = float(options.get("width_m", 1.35))
        height = float(options.get("height_m", 2.02))
        self._door_side = 1. if float(options.get("hinge_side", 1.)) > 0 else -1.
        self._door_yaw = yaw
        self._door_pivot = _point((*center, yaw), 0, self._door_side * self._door_width / 2, floor)
        self._door_angle = math.pi / 2 if is_open else 0.
        path = self._actor("MeetingDoor", self._door_pivot, yaw + self._door_side * self._door_angle)
        wood = (.28, .24, .19)
        width = self._door_width
        center_left = -self._door_side * width / 2
        self._cube(path + "/Leaf", (0, center_left, height / 2), (.032, width / 2 - .013, height / 2 - .017),
                   wood, physical=True)
        for name, side in (("Front", -1.), ("Back", 1.)):
            self._cube(path + "/" + name + "Inset", (side * .034, center_left, 1.27),
                       (.005, width * .38, .47), (.39, .35, .28))
            self._cube(path + "/" + name + "Handle", (side * .056, -self._door_side * (width - .13), .97),
                       (.035, .067, .013), (.72, .68, .58))
        frame = self._actor("MeetingDoorFrame", (*center, floor), yaw, kinematic=False)
        for name, side in (("Left", 1.), ("Right", -1.)):
            lateral = side * (width / 2 + .045)
            self._cube(frame + "/" + name, (0, lateral, height / 2),
                       (.063, .035, height / 2), (.23, .22, .19), physical=True)
            jamb = _point((*center, yaw), 0., lateral, self.ground_z)
            self._obstacles.append(self._obstacle(jamb, (.063, .035), yaw))
        self._cube(frame + "/Lintel", (0, 0, height + .031), (.062, width / 2 + .08, .041),
                   (.23, .22, .19), physical=True)

    def _build_recipient(self):
        yaw = self.dropoff[2]
        self._receiver_z = self.deck_z - .061
        center = _point(self.dropoff, .848, 0., self._receiver_z - .014)
        palette = (.28, .35, .33)
        path = self._actor("RecipientTray", center, yaw, kinematic=False)
        self._cube(path + "/Support", (0, 0, 0), (.330, .247, .014), palette, physical=True, friction=.61)
        self._cube(path + "/FarRim", (.319, 0., .029), (.012, .245, .029), palette, physical=True)
        for name, side in (("Left", 1.), ("Right", -1.)):
            self._cube(path + "/" + name, (0., side * .240, .027), (.329, .012, .030), palette, physical=True)
        self._supports[path + "/Support"] = "recipient"
        self._obstacles.append(self._obstacle(center, (.330, .247), yaw))
        self._pusher_idle = _point(self.dropoff, .940, 0., self.deck_z + .265)
        paddle = self._actor("RecipientPaddle", self._pusher_idle, yaw)
        self._cube(paddle + "/Blade", (0, 0, 0), (.012, .173, .019),
                   (.60, .49, .34), physical=True, friction=.13)
        self._cube(paddle + "/Hand", (0, 0, .056), (.026, .053, .042), (.62, .44, .31))
        self._person("Recipient", _point(self.dropoff, 1.19, .36, self.ground_z),
                     yaw, (.38, .25, .27))

    def _path_string(self, body_id):
        return str(self._decode_path(int(body_id)))

    def _collect_contacts(self, headers, data):
        for header in headers:
            actors = (self._path_string(header.actor0), self._path_string(header.actor1))
            target = self.bag_path if self.bag_path in actors else None
            if target is None and self.box_present and self.blue_path in actors:
                target = self.blue_path
            if target is None:
                continue
            colliders = (
                self._path_string(getattr(header, "collider0", header.actor0)),
                self._path_string(getattr(header, "collider1", header.actor1)),
            )
            other = 1 if actors[0] == target else 0
            key = (target, colliders[1 - other], actors[other], colliders[other])
            start = int(header.contact_data_offset)
            contacts = [data[i] for i in range(start, start + int(header.num_contact_data))
                        if data[i].separation <= .002 / self._scale]
            if contacts:
                self._contact_pairs[key] = any(abs(point.normal[2]) > .7 for point in contacts)
            else:
                self._contact_pairs.pop(key, None)

    def _position(self, path):
        raw = self._matrix(path).ExtractTranslation()
        return [float(v) * self._scale for v in raw]

    @property
    def arm_grip_active(self):
        return self._grip_anchor is not None

    def bag_status(self):
        supports = set()
        names = []
        position = self._position(self.bag_path)
        for (target, _, actor, collider), bears_load in self._contact_pairs.items():
            if target != self.bag_path or not bears_load:
                continue
            label = self._supports.get(collider) or self._supports.get(actor)
            if (not self.arm_link_path and label is None and actor == self.robot_path
                    and abs(position[2] - self.deck_z - .021) < .052):
                label = "robot"
            if label:
                supports.add(label)
                names.append(collider)
        grip_error = None
        if self._grip_anchor is not None:
            grip_error = math.dist(self._link_space_bag_origin(self.arm_link_path), self._grip_anchor) * self._scale
        carries_via_grip = grip_error is not None and grip_error <= .045
        location = next((name for name in ("recipient", "robot", "reception") if name in supports),
                        "floor" if position[2] < self.ground_z + .05 else "unsupported")
        if carries_via_grip and not {"recipient", "reception"}.intersection(supports):
            location = "robot"
        if self.arm_link_path and self._attendant_holding:
            location = "reception"
        recipient_error = None
        if self.arm_link_path and self._recipient_anchor is not None:
            recipient_error = math.dist(self._link_space_bag_origin(self._recipient_path),
                                        self._recipient_anchor) * self._scale
            if recipient_error <= .045:
                location = "recipient"
        return {"location": location, "position_m": position, "support_contacts": sorted(set(names)),
                "closed_grip_active": self.arm_grip_active,
                "grip_tracking_error_m": grip_error, "recipient_grip_tracking_error_m": recipient_error}

    def blue_box_on_printer(self):
        return self.box_present and any(
            bears_load and target == self.blue_path and self._printer_lid in (actor, collider)
            for (target, _, actor, collider), bears_load in self._contact_pairs.items()
        )

    def door_status(self):
        if self._door_angle <= .06:
            return "closed"
        if self._door_angle >= 1.54:
            return "open"
        return "moving"

    def set_door_open(self, is_open, scene=None):
        target = math.pi / 2 if is_open else 0.
        previous = self._door_angle

        def update(fraction):
            self._door_angle = previous + (target - previous) * fraction
            self._move("MeetingDoor", self._door_pivot, self._door_yaw + self._door_side * self._door_angle)

        if scene is None:
            update(1.)
        elif target != previous:
            self._move_through(scene, abs(target - previous) / 1.25, update)

    def navigation_obstacles(self):
        yaw = self._door_yaw + self._door_side * self._door_angle
        center = _point((*self._door_pivot[:2], yaw), 0., -self._door_side * self._door_width / 2, 0.)
        return (*self._obstacles, self._obstacle(center, (.036, self._door_width / 2), yaw))

    def expected_contact(self, actor_a, actor_b):
        support = (self.arm_link_path, self.hook_path + "/Seat") if self.arm_link_path else (
            self.robot_path, self.tray_path + "/Deck",
        )
        for actor, other in ((str(actor_a), str(actor_b)), (str(actor_b), str(actor_a))):
            on_arm = self.arm_link_path and actor.startswith(self.arm_link_path + "/")
            if (actor in support or on_arm) and (other == self.bag_path or other.startswith(self.bag_path + "/")):
                return True
        return False

    def _move_through(self, scene, seconds, update, until=None):
        count = max(1, math.ceil(seconds / scene.dt))
        for tick in range(1, count + 1):
            fraction = (1. - math.cos(math.pi * tick / count)) / 2.
            update(fraction)
            scene.step()
            if until:
                result = until()
                if result:
                    return result
        return None

    def _settle_support(self, scene, location):
        window = math.ceil(.10 / scene.dt) + 1
        positions = deque(maxlen=window)
        for _ in range(math.ceil(2.0 / scene.dt)):
            scene.step()
            bag = self.bag_status()
            if bag["location"] != location:
                positions.clear()
                continue
            position = bag["position_m"]
            if location == "robot" and self._grip_anchor is not None:
                position = [float(v) * self._scale for v in self._link_space_bag_origin(self.arm_link_path)]
            positions.append(position)
            if len(positions) == window and max(math.dist(positions[0], point) for point in positions) <= .0055:
                return True
        return False

    def _docked(self, scene, station):
        actual = scene.pose()
        position_limit, heading_limit = self._handoff_envelope
        return (math.dist(actual[:2], station[:2]) < position_limit
                and abs(math.remainder(actual[2] - station[2], math.tau)) < heading_limit)

    def _handle_hook_contact(self):
        handle_position = self._position(self.bag_path + "/HandleBridge")
        hook_position = self.hook_pose()
        distance = math.dist(handle_position, hook_position)
        for (target, own, actor, collider), bears_load in self._contact_pairs.items():
            if (target == self.bag_path
                    and (own.startswith(self.bag_path + "/Handle") or own == self.bag_path)
                    and (actor == self.arm_link_path or actor.startswith(self.arm_link_path + "/"))):
                return {"bag_collider": own, "arm_collider": collider,
                        "handle_to_hook_m": distance, "vertical_contact": bears_load,
                        "evidence": "contact_report"}
        if distance > .052:
            return None

        # A pivoting handle can make and lose contact between report samples.
        # Check its actual PhysX collider against the current hook geometry.
        import carb
        from omni.physx import get_physx_scene_query_interface

        hit_collider = None

        def record(hit):
            nonlocal hit_collider
            if str(hit.collision).startswith(self.bag_path + "/Handle"):
                hit_collider = str(hit.collision)
                return False
            return True

        matrix = self._matrix(self.hook_path)
        rotation = matrix.ExtractRotationQuat()
        get_physx_scene_query_interface().overlap_box(
            carb.Float3(*(v / self._scale for v in self.HOOK_HALF_EXTENTS)),
            carb.Float3(*matrix.ExtractTranslation()),
            carb.Float4(*rotation.GetImaginary(), rotation.GetReal()),
            record, False,
        )
        if hit_collider:
            return {"bag_collider": hit_collider, "arm_collider": self.hook_path + "/Seat",
                    "handle_to_hook_m": distance, "vertical_contact": None, "evidence": "physx_overlap"}
        return None

    def _move_cradle(self, scene, name, destination, seconds, until=None):
        home = self._position(self.ROOT + "/" + name)

        def move(fraction):
            self._move(name, tuple(a + (b - a) * fraction for a, b in zip(home, destination)))

        return self._move_through(scene, seconds, move, until)

    def _arm_receipt_ok(self, receipt):
        return isinstance(receipt, dict) and receipt.get("ok") is True

    def _arm_handoff(self, scene):
        actor = "simulated_receptionist"
        if not self._docked(scene, self.reception):
            return {"status": "not_docked", "actor": actor}
        if not self.receptionist_present:
            return {"status": "receptionist_absent", "actor": actor}
        before = self.bag_status()
        if before["location"] == "robot":
            carry = scene.arm_motion("carry")
            verified = self._arm_receipt_ok(carry) and self._settle_support(scene, "robot")
            return {"status": "completed" if verified else "transfer_failed", "actor": actor,
                    "grip": self._grip_receipt, "carry_motion": carry, "bag": self.bag_status()}
        if before["location"] != "reception":
            return {"status": "bag_unavailable", "actor": actor, "bag": before}
        scene.drive(0., 0.)
        arm = scene.arm_motion("handoff")
        if not self._arm_receipt_ok(arm):
            return {"status": "arm_handoff_pose_failed", "actor": actor, "arm_motion": arm}
        name = "ReceptionCradle"
        position = self._position(self.ROOT + "/" + name)
        handle = self._position(self.bag_path + "/HandleBridge")
        # Move the simulated attendant's hand while it grips the free rigid bag.
        hook = self.hook_pose()
        rise_first = hook[2] + .15 - (handle[2] - position[2])
        raised = (*position[:2], rise_first)
        self._move_cradle(scene, name, raised, .55)
        cradle_path = self.ROOT + "/" + name
        for _ in range(3):
            handle = self._position(self.bag_path + "/HandleBridge")
            hook = self.hook_pose()
            dx, dy = hook[0] - handle[0], hook[1] - handle[1]
            if math.hypot(dx, dy) < .006:
                break
            cradle = self._position(cradle_path)
            aligned = (cradle[0] + dx, cradle[1] + dy, cradle[2])
            self._move_cradle(scene, name, aligned, max(.25, math.hypot(dx, dy) / .20))
        cradle = self._position(cradle_path)
        handle = self._position(self.bag_path + "/HandleBridge")
        hook = self.hook_pose()
        landing = (*cradle[:2], cradle[2] + hook[2] - handle[2] - .015)
        contact = self._move_cradle(scene, name, landing, 1.0,
                                    until=self._handle_hook_contact)
        if contact is None:
            return {
                "status": "handle_hook_contact_missing", "actor": actor, "arm_motion": arm,
                "hook_m": self.hook_pose(), "handle_m": self._position(self.bag_path + "/HandleBridge"),
                "bag": self.bag_status(), "contact_pairs": [
                    list(pair[1:]) for pair in self._contact_pairs if pair[0] == self.bag_path],
            }
        if self.arm_grip_mode == "closed_grip":
            self._grip_anchor = self._secure_grip(self._grip, self.arm_link_path)
        if self.arm_grip_mode == "closed_grip":
            self._bag_robot_filter.SetTargets(self._grasp_body_paths)
        else:
            self._bag_robot_filter.ClearTargets(True)
        self._attendant_grip.GetJointEnabledAttr().Set(False)
        self._attendant_holding = False
        scene.step()
        self._grip_receipt = {"mode": self.arm_grip_mode, "contact": contact}
        cradle = self._position(cradle_path)
        release_z = cradle[2] - .12
        self._move_cradle(scene, name, (*cradle[:2], release_z), .48)
        stable = self._settle_support(scene, "robot")
        if stable:
            self._move_cradle(scene, name, (*self._pickup_rest[:2], release_z), .42)
        carry = scene.arm_motion("carry") if stable else None
        verified = stable and self._arm_receipt_ok(carry) and self._settle_support(scene, "robot")
        return {"status": "completed" if verified else "transfer_failed", "actor": actor,
                "grip": self._grip_receipt, "arm_motion": arm, "carry_motion": carry,
                "bag": self.bag_status()}

    def _arm_delivery(self, scene):
        actor = "simulated_recipient"
        if not self._docked(scene, self.dropoff):
            return {"status": "not_docked", "actor": actor}
        if self.bag_status()["location"] != "robot":
            return {"status": "bag_unavailable", "actor": actor, "bag": self.bag_status()}
        scene.drive(0., 0.)
        arm = scene.arm_motion("handoff")
        if not self._arm_receipt_ok(arm):
            return {"status": "arm_handoff_pose_failed", "actor": actor, "arm_motion": arm}
        name = "RecipientCradle"
        carried = self._position(self.bag_path)
        forward = self._matrix(self.bag_path).TransformDir(self.Gf.Vec3d(1., 0., 0.))
        bag_yaw = math.atan2(forward[1], forward[0])
        yaw = self.dropoff[2] + math.remainder(bag_yaw - self.dropoff[2], math.pi)
        cradle_path = self.ROOT + "/" + name
        self._move(name, self._position(cradle_path), yaw)
        goal_z = carried[2] - self.ARM_BAG_HALF_HEIGHT - self.CRADLE_HALF_HEIGHT
        low = (*carried[:2], goal_z - .14)
        self._move_cradle(scene, name, low, .65)
        contact = False
        for index in range(5):
            high = (*carried[:2], goal_z + .003 * index)
            self._move_cradle(scene, name, high, .36 if index == 0 else .10)
            measured = self.bag_status()
            contact = any(f"/{name}/" in support or support.endswith(f"/{name}")
                          for support in measured["support_contacts"])
            if contact:
                break
        if not contact:
            return {"status": "recipient_support_contact_missing", "actor": actor,
                    "arm_motion": arm, "bag": self.bag_status(),
                    "cradle_position_m": self._position(cradle_path),
                    "robot_pose": list(scene.pose()),
                    "cradle_contacts": [row for row in scene.contact_reports if cradle_path in row["names"]]}
        self._recipient_anchor = self._secure_grip(self._recipient_grip, self._recipient_path)
        if self._grip_anchor is not None:
            self._grip.GetJointEnabledAttr().Set(False)
            self._grip.GetCollisionEnabledAttr().Set(True)
            self._grip_anchor = None
            scene.step()
        self._move_cradle(scene, name, (*carried[:2], high[2] + .030), .29)
        retreat = _point((*carried[:2], self.dropoff[2]), .22, 0., high[2] + .030)
        self._move_cradle(scene, name, retreat, .58)
        stable = self._settle_support(scene, "recipient")
        neutral = scene.arm_motion("neutral") if stable else None
        if stable and self._arm_receipt_ok(neutral):
            self._bag_robot_filter.ClearTargets(True)
        complete = stable and self._arm_receipt_ok(neutral) and self._settle_support(scene, "recipient")
        return {"status": "completed" if complete else "transfer_failed", "actor": actor,
                "grip": self._grip_receipt, "arm_motion": arm, "neutral_motion": neutral,
                "recipient_contact_before_release": contact, "bag": self.bag_status()}

    def handoff(self, scene):
        if self.arm_link_path:
            return self._arm_handoff(scene)
        actor = "simulated_receptionist"
        if not self._docked(scene, self.reception):
            return {"status": "not_docked", "actor": actor}
        if not self.receptionist_present:
            return {"status": "receptionist_absent", "actor": actor}
        before = self.bag_status()
        if before["location"] != "reception":
            return {"status": "bag_unavailable", "actor": actor, "bag": before}
        scene.drive(0., 0.)

        def open_supports(fraction):
            for name, here in self._panel_home.items():
                there = self._panel_open[name]
                self._move(name, tuple(a + (b - a) * fraction for a, b in zip(here, there)))

        self._move_through(scene, .58, open_supports)
        stable = self._settle_support(scene, "robot")
        return {"status": "completed" if stable else "transfer_failed", "actor": actor,
                "action": "kinematic_split_support_released", "bag": self.bag_status()}

    def delivery(self, scene):
        if self.arm_link_path:
            return self._arm_delivery(scene)
        actor = "simulated_recipient"
        if not self._docked(scene, self.dropoff):
            return {"status": "not_docked", "actor": actor}
        before = self.bag_status()
        if before["location"] != "robot":
            return {"status": "bag_unavailable", "actor": actor, "bag": before}
        scene.drive(0., 0.)
        pose = scene.pose()
        target_z = before["position_m"][2] + .007
        approach = _point(pose, .137, 0., self._pusher_idle[2])
        start = _point(pose, .137, 0., target_z)
        end = _point(pose, .708, 0., target_z)
        exit_pose = (*end[:2], self._pusher_idle[2])
        self._move("RecipientPaddle", self._pusher_idle, pose[2])
        for here, there, duration in (
            (self._pusher_idle, approach, .60), (approach, start, .42),
            (start, end, 1.50), (end, exit_pose, .37), (exit_pose, self._pusher_idle, .55),
        ):
            def update(fraction):
                self._move("RecipientPaddle", tuple(a + (b - a) * fraction for a, b in zip(here, there)))

            self._move_through(scene, duration, update)
        stable = self._settle_support(scene, "recipient")
        return {"status": "completed" if stable else "transfer_failed", "actor": actor,
                "action": "kinematic_paddle_slid_bag_off_fixed_robot_tray", "bag": self.bag_status()}
