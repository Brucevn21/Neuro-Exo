"""Convert the CAD assembly into the light triangle mesh the arm app and visualizer draw.

Usage (needs cadquery-ocp, only for this conversion):
    pip install cadquery-ocp
    python step_to_arm_model.py ["Neuro-Exo Arm Assembly.step"]
Writes NeuroExoFirmware/tools/arm_app/web/arm_model.json.

Model frame (what the viewers use): elbow axis along y through the origin, z up (normal to the
base plate), forearm along +x at encoder 0 deg; flexion at angle a puts it along (cos a, 0, sin a).
Units: 1 = SCALE_MM mm. "center" is the middle of the model at 0 deg, for framing the view.
The STEP is drawn with the arm straight (encoder 0 deg); its elbow axis is CAD X through PIVOT.
"""

import json
import sys
from pathlib import Path

from OCP.BRep import BRep_Tool
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

HERE = Path(__file__).resolve().parent
STEP = HERE / "Neuro-Exo Arm Assembly.step"
OUT = HERE.parent / "NeuroExoFirmware" / "tools" / "arm_app" / "web" / "arm_model.json"

PIVOT_Y, PIVOT_Z = 64.6, -224.7   # motor axis in CAD coordinates (mm)
CENTER_X = 183.0                  # forearm rest centerline: model is centered on it along the axis
SCALE_MM = 450.0
MIN_VOLUME_MM3 = 1500             # skip fasteners and other small parts
DEFLECTION_MM = 1.5               # tessellation tolerance
CELL_MM = 20                      # vertex-clustering cell: bigger = fewer triangles
STATIC_NAMES = ("Base Plate", "Clamp")  # forearm-side parts that don't move with the joint
# Fusion exports hidden bodies too (STEP has no "hidden" flag). The hidden spare rods sit beside the
# device, so skip any body centered outside the base plate's width (CAD X 0..330 mm).
BASE_X_MM = (0.0, 330.0)

COLORS = [("Base Plate", "#33475c"), ("Motor", "#293f58"), ("Hoop", "#a1b5c9"), ("Rod", "#a1b5c9"),
          ("Clamp", "#5b6f84"), ("Forearm Rest", "#49c8b7")]


def color_for(name, moving):
    for key, color in COLORS:
        if key in name:
            return color
    return "#3fa89a" if moving else "#8196ad"


def label_name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ""


def leaf_parts(shapes, label, location, name):
    """Yield (name, located shape) for every part, walking sub-assemblies."""
    if shapes.IsReference_s(label):
        target = TDF_Label()
        shapes.GetReferredShape_s(label, target)
        yield from leaf_parts(shapes, target, location * shapes.GetLocation_s(label), label_name(target) or name)
    elif shapes.IsAssembly_s(label):
        children = TDF_LabelSequence()
        shapes.GetComponents_s(label, children)
        for i in range(1, children.Length() + 1):
            yield from leaf_parts(shapes, children.Value(i), location, name)
    else:
        yield name, shapes.GetShape_s(label).Moved(location)


def triangles(shape):
    BRepMesh_IncrementalMesh(shape, DEFLECTION_MM, False, 0.6, True)
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(TopoDS.Face(faces.Current()), location)
        if mesh is not None:
            trsf = location.Transformation()
            nodes = [mesh.Node(i).Transformed(trsf) for i in range(1, mesh.NbNodes() + 1)]
            nodes = [(p.X(), p.Y(), p.Z()) for p in nodes]
            for t in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(t).Get()
                yield nodes[a - 1], nodes[b - 1], nodes[c - 1]
        faces.Next()


def main(step):
    doc = TDocStd_Document(TCollection_ExtendedString("step"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(step)) != 1 or not reader.Transfer(doc):
        sys.exit(f"Could not read {step}")
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    shapes.GetFreeShapes(roots)

    parts = []
    for r in range(1, roots.Length() + 1):
        root = roots.Value(r)
        for name, shape in leaf_parts(shapes, root, TopLoc_Location(), label_name(root)):
            solids = TopExp_Explorer(shape, TopAbs_SOLID)
            while solids.More():
                solid = solids.Current()
                props = GProp_GProps()
                BRepGProp.VolumeProperties_s(solid, props)
                com = props.CentreOfMass()
                if props.Mass() >= MIN_VOLUME_MM3 and BASE_X_MM[0] <= com.X() <= BASE_X_MM[1]:
                    moving = com.Z() < PIVOT_Z - 40 and not any(k in name for k in STATIC_NAMES)
                    parts.append({"name": name, "moving": moving, "tris": list(triangles(solid))})
                solids.Next()

    def to_model(p):  # CAD -Z -> +x (forearm), CAD Y -> +z (up), -CAD X -> y keeps it right-handed
        return (-(p[2] - PIVOT_Z) / SCALE_MM, -(p[0] - CENTER_X) / SCALE_MM, (p[1] - PIVOT_Y) / SCALE_MM)

    out = {"note": "Generated by CAD/step_to_arm_model.py; do not edit.", "groups": []}
    total = 0
    for part in parts:
        # Vertex clustering: snap to a grid, keep triangles whose corners land in 3 different cells.
        cells, verts, faces = {}, [], set()
        for tri in part["tris"]:
            ids = []
            for p in tri:
                key = tuple(round(c / CELL_MM) for c in p)
                if key not in cells:
                    cells[key] = len(verts)
                    verts.append([round(v, 4) for v in to_model([k * CELL_MM for k in key])])
                ids.append(cells[key])
            if len(set(ids)) == 3:
                faces.add(tuple(ids))
        if faces:
            total += len(faces)
            out["groups"].append({"name": part["name"], "moving": part["moving"],
                                  "color": color_for(part["name"], part["moving"]),
                                  "vertices": verts, "faces": sorted(faces)})
    every = [v for g in out["groups"] for v in g["vertices"]]
    out["center"] = [round((min(v[i] for v in every) + max(v[i] for v in every)) / 2, 3) for i in range(3)]
    OUT.write_text(json.dumps(out, separators=(",", ":")))
    for g in out["groups"]:
        print(f"{'MOVING' if g['moving'] else 'static'}  {len(g['faces']):5d}  {g['name']}")
    print(f"{total} triangles, {len(out['groups'])} parts -> {OUT} ({OUT.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else STEP)
