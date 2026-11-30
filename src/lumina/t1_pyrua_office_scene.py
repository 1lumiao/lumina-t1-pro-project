"""Wheel-driven T1 office simulation, including contact-based document handoffs."""

from __future__ import annotations

from collections.abc import Callable
from io import BytesIO
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
ELEVATOR_SCENE = ROOT / "runs/20261112_p5_elevator_model_benchmark_001/scene/elevator_scene.xml"
WHEEL_RADIUS_M = 0.07
WHEEL_BODIES = ("RL_FOOT_Link", "RR_FOOT_Link")
BASE_JOINTS = ("base_x", "base_y", "base_z", "base_yaw")
DOOR_PIVOT = (1.92, 1.65)
DOOR_WIDTH_M = 1.46
NORTH = math.pi / 2

STATIONS = {
    "issuer": (-3.22, -0.73, math.pi),
    "start": (-3.22, -0.73, math.pi),
    "reception": (-2.56, 0.91, NORTH),
    "printer": (0.14, 0.61, NORTH),
    "meeting_door": (2.65, 0.78, NORTH),
    "meeting_dropoff": (2.65, 2.76, NORTH),
}


def _numbers(values):
    return " ".join(str(value) for value in values)


def _box(parent, name, pos, size, rgba, *, physical=True, **attrs):
    if not physical:
        attrs.update(contype="0", conaffinity="0", mass="0")
    return ET.SubElement(
        parent, "geom", name=name, type="box", pos=_numbers(pos),
        size=_numbers(size), rgba=rgba, **attrs,
    )


def _actor(parent, name, x, y, color, *, look_south=True):
    """A visible avatar. A separate one-axis arm mechanism performs transfer."""
    body = ET.SubElement(parent, "body", name=name, pos=_numbers((x, y, 0)))
    skin = ".75 .49 .33 1"
    face = -1 if look_south else 1
    for s in (-1, 1):
        ET.SubElement(
            body, "geom", name=f"{name}_leg_{s}", type="capsule",
            fromto=_numbers((s * .092, 0, .16, s * .088, 0, .84)),
            size=".066", rgba=".19 .21 .24 1", contype="0", conaffinity="0",
        )
        _box(body, f"{name}_shoe_{s}", (s * .092, face * .055, .077),
             (.075, .12, .046), ".14 .16 .18 1", physical=False)
    for part, pos, size, rgba in (
        ("torso", (0, 0, 1.10), (.21, .115, .30), color),
        ("head", (0, 0, 1.53), (.126, .116, .155), skin),
        ("hair", (0, -.008 * face, 1.62), (.13, .118, .075), ".15 .10 .08 1"),
    ):
        ET.SubElement(body, "geom", name=f"{name}_{part}", type="ellipsoid",
                      pos=_numbers(pos), size=_numbers(size), rgba=rgba,
                      contype="0", conaffinity="0")
    for s in (-1, 1):
        ET.SubElement(body, "geom", name=f"{name}_eye_{s}", type="sphere",
                      pos=_numbers((s * .043, face * .111, 1.545)), size=".012",
                      rgba=".16 .12 .10 1", contype="0", conaffinity="0")
    ET.SubElement(
        body, "geom", name=f"{name}_sleeve", type="capsule",
        fromto=_numbers((.19, 0, 1.25, .23, .25 * face, 1.05)),
        size=".062", rgba=color, contype="0", conaffinity="0",
    )
    _box(body, f"{name}_badge", (-.07, face * .113, 1.21), (.037, .008, .025),
         ".93 .90 .78 1", physical=False)


def _sign_assets(asset, scenes):
    paths = (
        Path("C:/Windows/Fonts/msyhbd.ttc"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"),
    )
    font_path = next((path for path in paths if path.exists()), None)
    images = {}
    for name, (label, english, accent) in scenes.items():
        picture = Image.new("RGB", (512, 192), (241, 236, 222))
        draw = ImageDraw.Draw(picture)
        draw.rectangle((0, 0, 19, 192), fill=accent)
        if font_path:
            draw.text((45, 17), label, fill=(35, 45, 49),
                      font=ImageFont.truetype(str(font_path), 76))
        draw.text((47, 111 if font_path else 55), english, fill=accent,
                  font=ImageFont.load_default(size=37 if font_path else 54))
        buffer = BytesIO()
        picture.save(buffer, format="PNG")
        filename = f"{name}.png"
        images[filename] = buffer.getvalue()
        ET.SubElement(asset, "texture", name=name, type="2d", file=filename)
        ET.SubElement(asset, "material", name=name, texture=name, texrepeat="1 1",
                      specular="0", shininess="0")
    return images


def _build_office(box_present, receptionist_present):
    root = ET.parse(ELEVATOR_SCENE).getroot()
    root.set("model", "Lumina T1 assisted office handoff")
    root.find("compiler").set("meshdir", str(ROOT / "references/primebot-t1-model/meshes"))
    world, asset, actuators = (root.find(tag) for tag in ("worldbody", "asset", "actuator"))
    carrier = world.find("body[@name='planar_support']")
    floor = world.find("geom[@name='floor']")
    tile = asset.find("texture[@name='tiles']")
    tile.set("rgb1", ".82 .78 .71")
    tile.set("rgb2", ".72 .68 .61")
    floor.set("size", "6 6 .05")
    for element in list(world):
        if element is not carrier and element is not floor:
            world.remove(element)
    for element in list(asset):
        if element.get("name") in ("sign11f", "sign11fmat"):
            asset.remove(element)
    mounts = {
        "reception_sign": ("前台", "RECEPTION", (24, 104, 98)),
        "printer_sign": ("打印区", "PRINT STATION", (54, 92, 126)),
        "meeting_sign": ("会议室 A", "MEETING ROOM A", (78, 65, 109)),
        "xiaowang_sign": ("小王", "XIAO WANG", (78, 65, 109)),
    }
    images = _sign_assets(asset, mounts)
    root.find("visual/global").set("offwidth", "1280")
    root.find("visual/global").set("offheight", "720")
    for pos, illumination in (((0, -1, 6), ".76 .71 .65"), ((-3, 3, 5), ".45 .52 .58")):
        ET.SubElement(world, "light", pos=_numbers(pos), dir="0 0 -1",
                      diffuse=illumination, castshadow="false")
    camera = carrier.find("camera[@name='onboard']")
    camera.attrib.update(pos=".15 0 .45", xyaxes="0 -1 0 .20 0 .98", fovy="69")
    ET.SubElement(carrier, "camera", name="handoff_camera", pos=".15 0 .45",
                  xyaxes="0 -1 0 .91 0 .414", fovy="81")
    _box(carrier, "onboard_camera_mount", (.10, 0, .22), (.017, .017, .22),
         ".19 .23 .26 1", physical=False)
    _box(carrier, "onboard_camera_housing", (.11, 0, .45), (.031, .062, .027),
         ".15 .19 .23 1", physical=False)
    ET.SubElement(world, "camera", name="overhead", pos="0 -4.95 10.5",
                  xyaxes="1 0 0 0 .90 .47", fovy="49")
    ET.SubElement(world, "camera", name="office_wide", pos="-5.6 -6.6 6.4",
                  xyaxes=".802 -.597 0 .317 .426 .848", fovy="64")

    obstacles = []

    def fixture(name, pos, size, rgba, *, obstacle=False, **attrs):
        result = _box(world, name, pos, size, rgba, **attrs)
        if obstacle:
            x, y, _ = pos
            sx, sy, _ = size
            obstacles.append((x - sx, y - sy, x + sx, y + sy))
        return result

    def wall(name, x, y, sx, sy, *, group="0"):
        fixture(name, (x, y, 1.18), (sx, sy, 1.18), ".81 .83 .79 1",
                obstacle=True, group=group)
        fixture(f"{name}_baseboard", (x, y, .08), (sx + .008, sy + .008, .08),
                ".52 .55 .52 1", physical=False, group=group)

    def sign(name, pos, size):
        fixture(name, pos, size, "1 1 1 1", physical=False, material=name)

    wall("south_wall", -.20, -2.25, 4.63, .06, group="3")
    wall("west_wall", -4.80, .22, .06, 2.47, group="3")
    wall("east_wall", 4.40, .98, .06, 3.25)
    wall("lobby_north_wall", -1.76, 2.66, 3.04, .06)
    wall("meeting_west_wall", 1.28, 2.96, .07, 1.31)
    wall("meeting_north_wall", 2.84, 4.22, 1.57, .06)
    wall("meeting_south_west", 1.56, 1.65, .30, .06)
    wall("meeting_south_east", 3.92, 1.65, .51, .06)
    for x in (1.83, 3.43):
        fixture(f"door_jamb_{x}", (x, 1.66, 1.065), (.032, .09, 1.065),
                ".19 .24 .25 1", obstacle=True)
    fixture("door_lintel", (2.63, 1.65, 2.16), (.84, .105, .065), ".19 .24 .25 1")
    fixture("door_threshold", (2.65, 1.65, .002), (.78, .085, .002),
            ".47 .48 .46 1", physical=False)
    sign("meeting_sign", (2.66, 1.53, 2.275), (.50, .012, .13))
    door = ET.SubElement(world, "body", name="meeting_door_leaf",
                         pos=_numbers((*DOOR_PIVOT, 0)))
    ET.SubElement(door, "joint", name="meeting_door_hinge", type="hinge",
                  axis="0 0 1", range="-.03 1.62", damping="7")
    _box(door, "meeting_door_slab", (DOOR_WIDTH_M / 2, 0, 1.047),
         (DOOR_WIDTH_M / 2, .034, 1.031), ".30 .39 .40 1", mass="10")
    _box(door, "meeting_door_inset", (.78, -.038, 1.31), (.57, .005, .54),
         ".38 .47 .48 1", physical=False)
    _box(door, "meeting_door_plaque", (.73, -.044, 1.49), (.32, .005, .086),
         "1 1 1 1", material="meeting_sign", physical=False)
    for side in (-1, 1):
        _box(door, f"meeting_door_handle_{side}", (1.40, .055 * side, .98),
             (.081, .025, .017), ".83 .75 .58 1", physical=False)
    ET.SubElement(actuators, "position", name="meeting_door_motor", joint="meeting_door_hinge",
                  kp="140", kv="32", forcerange="-65 65")

    fixture("reception_counter_base", (-2.56, 2.11, .425), (.91, .41, .425),
            ".26 .38 .37 1", obstacle=True)
    fixture("reception_counter_top", (-2.56, 2.11, .87), (.96, .44, .023),
            ".66 .52 .38 1", obstacle=True)
    fixture("counter_trim", (-2.56, 1.691, .655), (.84, .008, .017),
            ".65 .49 .29 1", physical=False)
    sign("reception_sign", (-2.56, 1.687, .704), (.43, .008, .135))
    fixture("reception_display", (-2.04, 2.12, 1.04), (.20, .028, .126),
            ".12 .15 .17 1", physical=False)
    fixture("reception_glass", (-2.04, 2.09, 1.04), (.178, .007, .106),
            ".33 .48 .48 1", physical=False)
    if receptionist_present:
        _actor(world, "receptionist", -2.57, 2.40, ".19 .48 .45 1")

    fixture("print_cabinet", (.14, 1.65, .31), (.55, .43, .31),
            ".52 .42 .32 1", obstacle=True)
    fixture("print_cabinet_top", (.14, 1.65, .635), (.58, .44, .025),
            ".73 .62 .50 1", obstacle=True)
    fixture("printer_lower", (.14, 1.63, .72), (.32, .25, .065), ".22 .25 .26 1")
    fixture("printer_shell", (.14, 1.66, .855), (.33, .255, .084), ".86 .88 .86 1")
    fixture("printer_lid", (.14, 1.675, .953), (.31, .234, .022), ".74 .77 .77 1")
    fixture("printer_paper_slot", (.14, 1.397, .847), (.217, .012, .038),
            ".12 .13 .14 1", physical=False)
    fixture("printer_paper", (.14, 1.337, .824), (.135, .066, .004),
            ".97 .94 .84 1", physical=False)
    fixture("printer_control_panel", (.39, 1.435, .949), (.065, .053, .01),
            ".21 .25 .27 1", physical=False)
    fixture("printer_status_light", (.415, 1.414, .961), (.013, .011, .006),
            ".22 .77 .52 1", physical=False)
    sign("printer_sign", (.135, 2.568, 1.48), (.39, .013, .128))
    if box_present:
        blue = ET.SubElement(world, "body", name="blue_box", pos=".075 1.660 1.045")
        ET.SubElement(blue, "freejoint", name="blue_box_free")
        _box(blue, "blue_box_carton", (0, 0, 0), (.15, .11, .065), ".045 .31 .89 1",
             mass=".35")
        _box(blue, "blue_box_lid", (0, 0, .063), (.154, .114, .009), ".13 .46 .99 1",
             physical=False)

    fixture("meeting_table", (2.65, 3.73, .478), (.80, .31, .021),
            ".58 .44 .34 1", obstacle=True)
    for x in (2.04, 3.25):
        for y in (3.51, 3.94):
            fixture(f"meeting_table_leg_{x}_{y}", (x, y, .235), (.034, .034, .235),
                    ".27 .30 .30 1")
    _actor(world, "xiaowang", 2.64, 3.97, ".51 .29 .31 1")
    sign("xiaowang_sign", (2.65, 4.145, 1.92), (.39, .012, .13))
    fixture("meeting_chair", (3.77, 3.44, .39), (.19, .19, .053), ".34 .40 .36 1",
            obstacle=True)
    fixture("meeting_chair_back", (3.91, 3.44, .625), (.047, .19, .26),
            ".34 .40 .36 1", obstacle=True)
    _actor(world, "issuer_person", -4.24, -.72, ".35 .34 .51 1", look_south=False)
    fixture("issuer_chair", (-4.22, -1.15, .37), (.30, .25, .06), ".30 .34 .40 1",
            obstacle=True)
    fixture("lobby_sofa", (-2.58, -1.93, .23), (.83, .23, .23), ".39 .43 .41 1",
            obstacle=True)
    fixture("lobby_sofa_back", (-2.58, -2.12, .47), (.83, .077, .27), ".46 .51 .48 1")
    fixture("printer_drawer_handle", (.14, 1.213, .47), (.15, .012, .015),
            ".20 .23 .23 1", physical=False)
    fixture("lobby_mat", (-2.62, -.50, .002), (1.25, 1.02, .002),
            ".44 .52 .49 1", physical=False)
    fixture("meeting_mat", (2.64, 2.47, .002), (.96, .65, .002),
            ".54 .53 .52 1", physical=False)

    def servo(name, joint, kp, kv, force):
        ET.SubElement(actuators, "position", name=name, joint=joint, kp=str(kp),
                      kv=str(kv), forcerange=f"-{force} {force}")

    # The upper-body tool is a simulation-only tipping tray, attached to the chassis.
    tray = ET.SubElement(carrier, "body", name="robot_tray", pos=".085 0 .139")
    ET.SubElement(tray, "joint", name="robot_tray_hinge", type="hinge", axis="0 1 0",
                  range="-.04 .84", damping="2")
    _box(tray, "robot_tray_support", (.194, 0, 0), (.20, .223, .011),
         ".20 .32 .35 1", mass=".65", friction=".33 .003 .0001")
    _box(tray, "robot_tray_back", (.002, 0, .03), (.010, .224, .023),
         ".42 .61 .59 1", mass=".07")
    for s in (-1, 1):
        _box(tray, f"robot_tray_rail_{s}", (.19, s * .218, .030),
             (.20, .010, .023), ".40 .60 .57 1", mass=".055")
    servo("robot_tray_motor", "robot_tray_hinge", 200, 24, 30)

    supply = ET.SubElement(world, "body", name="reception_arm", pos="-2.56 1.93 1.048")
    ET.SubElement(supply, "inertial", pos="0 0 0", mass=".16", diaginertia=".001 .001 .001")
    ET.SubElement(supply, "joint", name="reception_arm_slide", type="slide",
                  axis="0 -1 0", range="-.015 .515", damping="5")
    supply_tray = ET.SubElement(supply, "body", name="reception_release_tray")
    ET.SubElement(supply_tray, "joint", name="reception_release_hinge", type="hinge",
                  axis="1 0 0", range="-.04 .83", damping="2")
    _box(supply_tray, "reception_bag_support", (0, 0, 0), (.195, .204, .010),
         ".42 .50 .47 1", mass=".48", friction=".31 .003 .0001")
    for s in (-1, 1):
        _box(supply_tray, f"reception_support_rail_{s}", (s * .19, 0, .022),
             (.009, .201, .017), ".49 .62 .59 1", mass=".04")
    servo("reception_arm_motor", "reception_arm_slide", 145, 35, 38)
    servo("reception_release_motor", "reception_release_hinge", 125, 22, 20)
    if receptionist_present:
        _box(supply, "reception_hand", (.167, .05, .020), (.045, .063, .032),
             ".75 .49 .33 1", physical=False)

    receiver = ET.SubElement(world, "body", name="recipient_arm", pos="2.65 3.73 .556")
    ET.SubElement(receiver, "joint", name="recipient_arm_slide", type="slide",
                  axis="0 -1 0", range="-.014 .50", damping="5")
    _box(receiver, "recipient_bag_support", (0, 0, 0), (.245, .249, .012),
         ".47 .39 .32 1", mass=".62", friction=".74 .004 .0001")
    _box(receiver, "recipient_back_stop", (0, .240, .032), (.243, .012, .022),
         ".61 .51 .39 1", mass=".07")
    for s in (-1, 1):
        _box(receiver, f"recipient_rail_{s}", (s * .236, 0, .032),
             (.011, .246, .022), ".61 .51 .39 1", mass=".06")
    _box(receiver, "recipient_hand", (.242, .080, .027), (.046, .060, .032),
         ".75 .49 .33 1", physical=False)
    servo("recipient_arm_motor", "recipient_arm_slide", 140, 34, 40)

    bag = ET.SubElement(world, "body", name="document_bag", pos="-2.56 1.90 1.084")
    ET.SubElement(bag, "freejoint", name="document_bag_free")
    _box(bag, "document_bag_shell", (0, 0, 0), (.156, .111, .021), ".82 .53 .22 1",
         mass=".24", friction=".33 .003 .0001")
    _box(bag, "document_bag_flap", (0, .041, .022), (.153, .065, .005),
         ".93 .66 .31 1", physical=False)
    _box(bag, "document_bag_fastener", (0, -.026, .028), (.023, .012, .004),
         ".28 .24 .20 1", physical=False)
    ET.SubElement(bag, "geom", name="document_bag_handle", type="capsule",
                  fromto="-.050 .117 .005 .050 .117 .005", size=".009",
                  rgba=".27 .19 .12 1", contype="0", conaffinity="0", mass="0")
    return root, images, tuple(obstacles)


class OfficeScene:
    """Physical sensors and station skills. Task decisions live outside this class."""

    stations = STATIONS
    navigation_bounds = (-4.80, -2.25, 4.40, 4.22)
    navigation_radius_m = .48

    def __init__(self, *, door_open=True, box_present=True, receptionist_present=True,
                 scene_path=None):
        root, images, self._obstacles = _build_office(box_present, receptionist_present)
        xml = ET.tostring(root, encoding="unicode")
        if scene_path is not None:
            self.scene_path = Path(scene_path)
            self.scene_path.parent.mkdir(parents=True, exist_ok=True)
            self.scene_path.write_text(xml, encoding="utf-8")
            for name, contents in images.items():
                (self.scene_path.parent / name).write_bytes(contents)
        self.model = mujoco.MjModel.from_xml_string(xml, assets=images)
        self.data = mujoco.MjData(self.model)
        self.on_step: Callable[[], None] | None = None
        self.box_present = bool(box_present)
        self.receptionist_present = bool(receptionist_present)
        self.dt = float(self.model.opt.timestep)
        self._base_pos = tuple(int(self.model.joint(name).qposadr[0]) for name in BASE_JOINTS)
        self._base_vel = tuple(int(self.model.joint(name).dofadr[0]) for name in BASE_JOINTS)
        self._actuator_ids = {name: self.model.actuator(name).id for name in (
            "wheel_motor_0", "wheel_motor_1", "meeting_door_motor", "robot_tray_motor",
            "reception_arm_motor", "reception_release_motor", "recipient_arm_motor",
        )}
        self._geom_names = tuple(
            self.model.geom(i).name for i in range(self.model.ngeom)
        )
        self._robot_geom_ids = frozenset(
            i for i, name in enumerate(self._geom_names)
            if name.startswith(("robot_geom_", "robot_tray_"))
        )
        self._bag_geom = self.model.geom("document_bag_shell").id
        self._bag_body = self.model.body("document_bag").id
        self._bag_dof = self.model.joint("document_bag_free").dofadr[0]
        self._renderer = None
        self._render_shape = None
        self._outside = mujoco.MjvOption()
        self._outside.geomgroup[3] = 0

        x, y, yaw = self.stations["start"]
        for i, value in zip((0, 1, 3), (x, y, yaw)):
            self.data.qpos[self._base_pos[i]] = value
        door_angle = NORTH if door_open else 0
        self.data.joint("meeting_door_hinge").qpos[0] = door_angle
        self._control("meeting_door_motor", door_angle)
        mujoco.mj_forward(self.model, self.data)
        centers = np.asarray([self.data.body(name).xpos for name in WHEEL_BODIES])
        self.wheel_track_m = float(np.linalg.norm(centers[0, :2] - centers[1, :2]))
        dx, dy = np.mean(centers[:, :2], axis=0) - (x, y)
        self.drive_axle_offset_m = (
            float(math.cos(yaw) * dx + math.sin(yaw) * dy),
            float(-math.sin(yaw) * dx + math.cos(yaw) * dy),
        )
        self.data.qpos[self._base_pos[2]] = .071 - float(np.mean(centers[:, 2]))
        for _ in range(round(.6 / self.dt)):
            self.step()
        self.start_time_s = float(self.data.time)

    def _control(self, name, value):
        self.data.ctrl[self._actuator_ids[name]] = value

    def pose(self):
        x, y, _, yaw = self._base_pos
        return (float(self.data.qpos[x]), float(self.data.qpos[y]), float(self.data.qpos[yaw]))

    def velocity(self):
        x, y, _, yaw = self._base_vel
        return math.hypot(self.data.qvel[x], self.data.qvel[y]), float(self.data.qvel[yaw])

    def drive(self, linear, angular):
        half_track = self.wheel_track_m / 2
        self._control("wheel_motor_0", (linear - angular * half_track) / WHEEL_RADIUS_M)
        self._control("wheel_motor_1", (linear + angular * half_track) / WHEEL_RADIUS_M)

    def step(self):
        mujoco.mj_step(self.model, self.data)
        if self.on_step is not None:
            self.on_step()

    def image(self, camera="onboard", *, width=640, height=480):
        if self._render_shape != (width, height):
            self.close()
            self._renderer = mujoco.Renderer(self.model, width=width, height=height)
            self._render_shape = (width, height)
        self._renderer.update_scene(
            self.data, camera=camera,
            scene_option=None if camera in ("onboard", "handoff_camera") else self._outside,
        )
        return self._renderer.render().copy()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
            self._render_shape = None

    def door_status(self):
        angle = float(self.data.joint("meeting_door_hinge").qpos[0])
        if angle >= 1.55:
            return "open"
        if angle <= .10:
            return "closed"
        return "moving"

    def set_door_open(self, is_open):
        """Request an outside intervention; the leaf moves as physics advances."""
        self._control("meeting_door_motor", NORTH if is_open else 0)

    def navigation_obstacles(self):
        # Conservative AABB for the current orientation of the physical leaf.
        angle = float(self.data.joint("meeting_door_hinge").qpos[0])
        x, y = DOOR_PIVOT
        tip_x = x + DOOR_WIDTH_M * math.cos(angle)
        tip_y = y + DOOR_WIDTH_M * math.sin(angle)
        return (*self._obstacles, (
            min(x, tip_x) - .04, min(y, tip_y) - .04,
            max(x, tip_x) + .04, max(y, tip_y) + .04,
        ))

    def unexpected_contacts(self):
        unexpected = []
        for contact in self.data.contact[:self.data.ncon]:
            a, b = int(contact.geom1), int(contact.geom2)
            if ((a in self._robot_geom_ids) == (b in self._robot_geom_ids)
                    or self._bag_geom in (a, b) or contact.dist >= -.0001):
                continue
            names = (self._geom_names[a], self._geom_names[b])
            if "floor" not in names:
                unexpected.append({
                    "names": names, "penetration_m": float(-contact.dist),
                    "sim_time_s": float(self.data.time),
                })
        return unexpected

    def bag_status(self):
        supports = set()
        for contact in self.data.contact[:self.data.ncon]:
            a, b = int(contact.geom1), int(contact.geom2)
            if self._bag_geom in (a, b):
                supports.add(self._geom_names[b if a == self._bag_geom else a])
        location = "unsupported"
        for name, support in (("robot", "robot_tray_support"), ("recipient", "recipient_bag_support"),
                              ("reception", "reception_bag_support"), ("floor", "floor")):
            if support in supports:
                location = name
                break
        return {
            "location": location,
            "support_contacts": sorted(supports),
            "position_m": self.data.xpos[self._bag_body].tolist(),
            "speed_mps": float(np.linalg.norm(self.data.qvel[self._bag_dof:self._bag_dof + 3])),
        }

    def blue_box_on_printer(self):
        if not self.box_present:
            return False
        box = self.model.geom("blue_box_carton").id
        lid = self.model.geom("printer_lid").id
        return any(
            {int(contact.geom1), int(contact.geom2)} == {box, lid}
            for contact in self.data.contact[:self.data.ncon]
        )

    def _advance_until(self, condition, timeout, on_step, *, stable_for=0):
        streak = 0
        required_steps = max(1, math.ceil(stable_for / self.dt))
        for _ in range(round(timeout / self.dt)):
            self.step()
            if on_step is not None and on_step is not self.on_step:
                on_step()
            streak = streak + 1 if condition() else 0
            if streak >= required_steps:
                return True
        return False

    def _joint_reached(self, name, target, tolerance=.025):
        joint = self.data.joint(name)
        return abs(float(joint.qpos[0]) - target) < tolerance and abs(float(joint.qvel[0])) < .06

    def _docked(self, station):
        x, y, yaw = self.pose()
        sx, sy, syaw = self.stations[station]
        yaw_delta = math.atan2(math.sin(yaw - syaw), math.cos(yaw - syaw))
        v, w = self.velocity()
        return math.hypot(x - sx, y - sy) < .12 and abs(yaw_delta) < .17 and abs(v) < .03 and abs(w) < .10

    def _bag_stable(self, location):
        measured = self.bag_status()
        return measured["location"] == location and measured["speed_mps"] < .045

    def handoff(self, on_step=None):
        """Execute the receptionist's drawer motion and verify free-body support."""
        actor = "simulated_receptionist"
        if not self._docked("reception"):
            return {"status": "not_docked", "actor": actor}
        if not self.receptionist_present:
            return {"status": "receptionist_absent", "actor": actor}
        if not self._bag_stable("reception"):
            return {"status": "bag_unavailable", "actor": actor, "bag": self.bag_status()}
        self.drive(0, 0)
        self._control("reception_arm_motor", .49)
        extended = self._advance_until(lambda: self._joint_reached("reception_arm_slide", .49), 3.0, on_step)
        self._control("reception_release_motor", .72 if extended else 0)
        supported = extended and self._advance_until(
            lambda: self._bag_stable("robot"), 3.0, on_step, stable_for=.10,
        )
        self._control("reception_release_motor", 0)
        self._advance_until(lambda: self._joint_reached("reception_release_hinge", 0), 2.0, on_step)
        self._control("reception_arm_motor", 0)
        retracted = self._advance_until(
            lambda: self._joint_reached("reception_arm_slide", 0), 3.0, on_step,
        )
        bag = self.bag_status()
        return {"status": "completed" if supported and retracted and bag["location"] == "robot" else "transfer_failed",
                "actor": actor, "robot_support": "tipping_tray", "bag": bag}

    def delivery(self, on_step=None):
        """Extend the recipient support and tip the robot tray under gravity."""
        actor = "simulated_recipient"
        if not self._docked("meeting_dropoff"):
            return {"status": "not_docked", "actor": actor}
        if not self._bag_stable("robot"):
            return {"status": "bag_unavailable", "actor": actor, "bag": self.bag_status()}
        self.drive(0, 0)
        self._control("recipient_arm_motor", .45)
        extended = self._advance_until(lambda: self._joint_reached("recipient_arm_slide", .45), 3.0, on_step)
        self._control("robot_tray_motor", .58 if extended else 0)
        def caught_bag():
            bag = self.bag_status()
            return "recipient_bag_support" in bag["support_contacts"] and bag["speed_mps"] < .10

        caught = extended and self._advance_until(caught_bag, 3.0, on_step, stable_for=.10)
        # Draw a bag that can initially bridge both supports off the still tilted
        # tray. The drawer retains it by friction at this speed.
        draw_start = float(self.data.time)

        def withdraw():
            travel = .18 * (float(self.data.time) - draw_start)
            self._control("recipient_arm_motor", max(0, .45 - travel) if caught else 0)
            return self._joint_reached("recipient_arm_slide", 0) and self._bag_stable("recipient")

        retracted = self._advance_until(
            withdraw, 4.0, on_step, stable_for=.10,
        )
        self._control("robot_tray_motor", 0)
        stowed = self._advance_until(lambda: self._joint_reached("robot_tray_hinge", 0), 2.0, on_step)
        bag = self.bag_status()
        done = caught and retracted and stowed and bag["location"] == "recipient"
        return {"status": "completed" if done else "transfer_failed", "actor": actor,
                "recipient_contact": caught, "drawer_retracted_with_bag": retracted,
                "tray_stowed": stowed, "robot_support": "tipping_tray", "bag": bag}
