"""Convert a Z-up Scene-N1 demo GLB to metric USD in Isaac Sim."""

import argparse
import time
from pathlib import Path


def import_scene(app, source, output):
    import omni.kit.asset_converter
    from omni.kit.async_engine import run_coroutine
    from pxr import Gf, Usd, UsdGeom, UsdLux

    asset = output / "scan.usd"
    context = omni.kit.asset_converter.AssetConverterContext()
    context.use_meter_as_world_unit = True
    context.export_preview_surface = True
    context.create_world_as_default_root_prim = True
    task = omni.kit.asset_converter.get_instance().create_converter_task(str(source), str(asset), None, context)
    conversion = run_coroutine(task.wait_until_finished())
    deadline = time.monotonic() + 180
    while not conversion.done():
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Asset converter timed out for {source.name}")
        app.update()
    if not conversion.result():
        raise RuntimeError(task.get_error_message())

    converted = Usd.Stage.Open(str(asset))
    root = converted.GetDefaultPrim()
    if not root or UsdGeom.GetStageMetersPerUnit(converted) != 1:
        raise RuntimeError("The imported scan must have a default prim and metre units")
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    raw = bbox.ComputeWorldBound(root).ComputeAlignedRange()
    print("Converted bounds", raw.GetMin(), raw.GetMax(), "up axis", UsdGeom.GetStageUpAxis(converted), flush=True)

    stage = Usd.Stage.CreateNew(str(output / "scene.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    scan = UsdGeom.Xform.Define(stage, "/Scan")
    stage.SetDefaultPrim(scan.GetPrim())
    # Preserve the authored scan vertex axes and declare the actual vertical axis.
    scan.GetPrim().GetReferences().AddReference("./scan.usd", root.GetPath())
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    final = bounds.ComputeWorldBound(scan.GetPrim()).ComputeAlignedRange()
    print("Scene bounds", final.GetMin(), final.GetMax(), flush=True)
    dome = UsdLux.DomeLight.Define(stage, "/Lighting")
    dome.CreateIntensityAttr(750.)
    light = UsdLux.DistantLight.Define(stage, "/Fill")
    light.CreateIntensityAttr(650.)
    UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(-22, -15, 0))
    stage.GetRootLayer().Save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("glb", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source, output = args.glb.resolve(strict=True), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)

    from isaacsim.simulation_app import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True, "multi_gpu": False})
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("omni.kit.asset_converter")
        import_scene(app, source, output)
    finally:
        app.close()


if __name__ == "__main__":
    main()
