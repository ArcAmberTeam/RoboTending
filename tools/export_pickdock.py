"""Run with FreeCAD's freecadcmd from this checkout; never saves the CAD source."""
import hashlib
import json
from pathlib import Path

import FreeCAD as App
import MeshPart


root = Path(__file__).resolve().parents[1]
source = root / "cad/cnc-fixture/B601-PickDock.FCStd"
output = root / "ros/src/robotending/models"
document = App.openDocument(str(source))
try:
    for name, filename in (("Dock", "pickdock-base.stl"), ("Cassette", "pickdock-cassette.stl")):
        obj = document.getObject(name)
        shape = obj.Shape.copy()
        shape.Placement = obj.getGlobalPlacement().multiply(obj.Placement.inverse()).multiply(shape.Placement)
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.3, AngularDeflection=.25, Relative=False)
        mesh.write(str(output / filename))
    manifest = {
        "source": str(source.relative_to(root)), "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "meshUnits": "mm", "tagFamily": "25h9", "tagSideMm": 40,
        "tag0CenterMm": [-11, -49.4, 41.5], "tag2CenterMm": [0, -98, 4],
        "gripTipMm": [0, 0, 80], "gripPocketFloorMm": 74, "graspWidthMm": 40,
        "pegHeightMm": 14, "liftMm": 60, "retractMm": 60,
    }
    (output / "pickdock.json").write_text(json.dumps(manifest, indent=2) + "\n")
finally:
    App.closeDocument(document.Name)
