"""Import the existing Lumina T1-V2 wheel model into Isaac Sim 6.2."""

import argparse
from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def isolate_robot(source, meshes, destination, *, factory_model=None, arm_side=None):
    tree = ET.parse(source)
    root = tree.getroot()
    root.find("compiler").set("meshdir", str(meshes.resolve()))
    world = root.find("worldbody")
    for element in list(world):
        if element.get("name") != "planar_support":
            world.remove(element)
    assets = root.find("asset")
    for asset in list(assets):
        if asset.tag != "mesh":
            assets.remove(asset)
    if arm_side:
        factory = ET.parse(factory_model).getroot()
        actuators = root.find("actuator")
        for joint_part in ("HIP_ROLL", "HIP_PITCH", "KNEE"):
            prefix = f"{arm_side}_{joint_part}"
            joint_name = f"{prefix}_Joint"
            link = world.find(f".//body[@name='{prefix}_Link']")
            joint = deepcopy(factory.find(f".//joint[@name='{joint_name}']"))
            # The wheel model bakes the standing shoulder-pitch offset into its link frame.
            if joint_part == "HIP_PITCH":
                low, high = map(float, joint.attrib["range"].split())
                joint.set("range", f"{low - math.pi / 2} {high - math.pi / 2}")
            joint.set("damping", "1")
            link.insert(1, joint)
            ET.SubElement(actuators, "position", name=f"{prefix}_position", joint=joint_name,
                          kp="170", kv="13", forcelimited="true", forcerange="-32 32")
    tree.write(destination, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--meshes", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--factory-model", type=Path)
    parser.add_argument("--arm-side", choices=("FL", "FR"))
    args = parser.parse_args()
    if args.arm_side and not args.factory_model:
        parser.error("--arm-side requires the unmodified --factory-model MJCF")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source = output / "t1-wheels.xml"
    isolate_robot(args.scene, args.meshes, source, factory_model=args.factory_model, arm_side=args.arm_side)

    from isaacsim.simulation_app import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True, "multi_gpu": False})
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.asset.importer.mjcf")
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

        config = MJCFImporterConfig(mjcf_path=str(source), usd_path=str(output), import_scene=False)
        result = Path(MJCFImporter(config).import_mjcf())
        (output / "asset-path.txt").write_text(str(result.resolve()) + "\n", encoding="utf-8")
        print(f"T1 USD: {result}", flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
