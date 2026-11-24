"""Import the existing Lumina T1-V2 wheel model into Isaac Sim 6.2."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def isolate_robot(source, meshes, destination):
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
    tree.write(destination, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--meshes", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source = output / "t1-wheels.xml"
    isolate_robot(args.scene, args.meshes, source)

    from isaacsim.simulation_app import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True, "multi_gpu": False})
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.asset.importer.mjcf")
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

        config = MJCFImporterConfig(mjcf_path=str(source), usd_path=str(output), import_scene=False)
        result = Path(MJCFImporter(config).import_mjcf())
        (output / "asset-path.txt").write_text(str(result.resolve()) + "\n")
        print(f"T1 USD: {result}", flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
