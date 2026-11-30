"""Convert the Renderpeople Y-up centimetre OBJ scans to visual-only metric USD."""

import argparse
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade


def convert(source, texture, output):
    points, coordinates, counts, indices, uv_indices = [], [], [], [], []
    with source.open(encoding="utf-8") as obj:
        for line in obj:
            fields = line.split()
            if not fields:
                continue
            kind, *values = fields
            if kind == "v":
                x, y, z = map(float, values[:3])
                # The scans face +X and stand along +Y. Isaac uses +Z for up.
                points.append((x / 100, -z / 100, y / 100))
            elif kind == "vt":
                coordinates.append(tuple(map(float, values[:2])))
            elif kind == "f":
                counts.append(len(values))
                for corner in values:
                    point, uv, *_ = corner.split("/")
                    indices.append(int(point) - 1)
                    uv_indices.append(int(uv) - 1)

    floor = min(z for _, _, z in points)
    points = [(x, y, z - floor) for x, y, z in points]
    stage = Usd.Stage.CreateNew(str(output))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Person")
    stage.SetDefaultPrim(root.GetPrim())
    mesh = UsdGeom.Mesh.Define(stage, "/Person/Body")
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get()))
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set(coordinates)
    st.SetIndices(uv_indices)

    material = UsdShade.Material.Define(stage, "/Person/Material")
    surface = UsdShade.Shader.Define(stage, "/Person/Material/Surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.78)
    material.CreateSurfaceOutput().ConnectToSource(
        surface.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    reader = UsdShade.Shader.Define(stage, "/Person/Material/UV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    color = UsdShade.Shader.Define(stage, "/Person/Material/Albedo")
    color.CreateIdAttr("UsdUVTexture")
    color.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(texture)))
    color.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    color.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2))
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        color.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    stage.GetRootLayer().Save()
    print(output, "faces", len(counts), "height_m", round(max(v[2] for v in points), 3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("texture", type=Path, help="Texture path relative to the output USD")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    convert(args.source, args.texture, args.output)
