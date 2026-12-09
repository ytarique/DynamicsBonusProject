"""
OPTIONAL: re-measure the part properties used in engine_params.py straight
from the STEP exports.  Needs:  pip install cadquery-ocp

Run:  python cad_properties.py ../cad/step
(the folder must contain Part1.step ... Part6.step exported from SolidWorks)

Prints each part's volume, centroid and moment of inertia (divided by
density), plus every cylindrical face's radius and axis position -- that is
how r = 44 mm (crank-pin offset) and l = 201.2 mm (rod bore spacing) were found.
"""
import sys
from collections import Counter
from pathlib import Path

from OCP.STEPControl import STEPControl_Reader
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

NAMES = {1: "piston", 2: "piston ring", 3: "wrist pin", 4: "rod cap", 5: "rod body", 6: "crankshaft"}


def load(path):
    reader = STEPControl_Reader()
    reader.ReadFile(str(path))
    reader.TransferRoots()
    return reader.OneShape()


def describe(path):
    shape = load(path)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    c = props.CentreOfMass()
    izz = props.MatrixOfInertia().Value(3, 3)
    print(f"  volume   {props.Mass():.2f} mm^3")
    print(f"  centroid ({c.X():.3f}, {c.Y():.3f}, {c.Z():.3f}) mm")
    print(f"  Izz/rho  {izz:.6e} mm^5 (about the centroid)")

    cylinders = Counter()
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        surf = BRepAdaptor_Surface(TopoDS.Face(exp.Current()))
        if surf.GetType() == GeomAbs_Cylinder:
            cyl = surf.Cylinder()
            loc, d = cyl.Axis().Location(), cyl.Axis().Direction()
            # project the axis point onto the plane normal to the axis
            dot = loc.X() * d.X() + loc.Y() * d.Y() + loc.Z() * d.Z()
            point = tuple(round(v - dot * w, 2) + 0.0 for v, w in
                          zip((loc.X(), loc.Y(), loc.Z()), (d.X(), d.Y(), d.Z())))
            axis = "xyz"[max(range(3), key=lambda i: abs((d.X(), d.Y(), d.Z())[i]))]
            cylinders[(round(cyl.Radius(), 2), axis, point)] += 1
        exp.Next()
    for (radius, axis, point), n in sorted(cylinders.items(), key=lambda kv: -kv[0][0]):
        if radius >= 5:
            print(f"  cylinder R={radius:6.2f} mm, axis {axis}, through {point}  ({n} faces)")


if __name__ == "__main__":
    folder = Path(sys.argv[1] if len(sys.argv) > 1 else "../cad/step")
    for i, name in NAMES.items():
        f = folder / f"Part{i}.step"
        if f.exists():
            print(f"\nPart{i} ({name})")
            describe(f)
        else:
            print(f"\nPart{i}: {f} not found")
