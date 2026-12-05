"""Check the Python dependency boundaries of the operator, ROS nodes and core."""

import ast
from graphlib import CycleError, TopologicalSorter
from importlib.util import resolve_name
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
LAYERS = {
    "robotending_core": ROOT / "src/robotending_core/robotending_core",
    "robotending": ROOT / "ros/src/robotending/robotending",
    "robotending_operator": ROOT / "app/operator_tk/robotending_operator",
}
ALLOWED = {
    "robotending_core": {"robotending_core"},
    "robotending": {"robotending_core", "robotending"},
    "robotending_operator": set(LAYERS),
}
ROS = {"rclpy", "ament_index_python", "tf2_ros", "launch", "launch_ros", "rebotarmcontroller"}


def check():
    errors = []
    graph = TopologicalSorter()
    for layer, root in LAYERS.items():
        for path in root.rglob("*.py"):
            relative = path.relative_to(root).with_suffix("")
            parts = (layer, *relative.parts[:-1])
            package = ".".join(parts)
            owner = package if relative.name == "__init__" else package + "." + relative.name
            for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
                if isinstance(node, ast.ImportFrom):
                    base = resolve_name("." * node.level + (node.module or ""), package)
                    names = [base]
                    # "from . import sibling" and "from package import module" also add a module edge.
                    for item in node.names:
                        candidate = base + "." + item.name
                        parts = candidate.split(".")
                        if parts[0] in LAYERS:
                            target = LAYERS[parts[0]].joinpath(*parts[1:])
                            if target.with_suffix(".py").is_file() or (target / "__init__.py").is_file():
                                names.append(candidate)
                elif isinstance(node, ast.Import):
                    names = [item.name for item in node.names]
                else:
                    continue
                for name in names:
                    top = name.split(".")[0]
                    forbidden_layer = top in LAYERS and top not in ALLOWED[layer]
                    ros_dependency = top in ROS or top.endswith(("_msgs", "_interfaces"))
                    if forbidden_layer or (layer == "robotending_core" and ros_dependency):
                        errors.append(f"{path.relative_to(ROOT)}:{node.lineno}: {layer} imports {name}")
                    if top in LAYERS and name != owner:
                        graph.add(owner, name)
    # A cycle has no valid import order.
    try:
        tuple(graph.static_order())
    except CycleError as exc:
        errors.append("Import cycle: " + " -> ".join(exc.args[1]))
    return errors


if __name__ == "__main__":
    violations = check()
    if violations:
        sys.exit("\n".join(violations))
    print("Python dependency boundaries OK")
