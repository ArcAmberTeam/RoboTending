"""Official B601-DM URDF/STL loading and forward kinematics.

The renderer is deliberately kept separate so model loading and joint mapping
can be tested without a display or hardware. Motor observations use degrees;
URDF revolute joints use radians and prismatic finger joints use metres.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


APP_DIR = Path(__file__).resolve().parent
DEFAULT_URDF = APP_DIR / "assets" / "B601-DM" / "urdf" / "ReBot_Arm_DM.urdf"
MOTOR_TO_URDF = {
    "shoulder_pan": "joint1",
    "shoulder_lift": "joint2",
    "elbow_flex": "joint3",
    "wrist_flex": "joint4",
    "wrist_yaw": "joint5",
    "wrist_roll": "joint6",
}
FINGER_TRAVEL_M = 0.0285
GRIPPER_OPEN_RAD = -5.0
# Official finger geometry extends along -X in end_link; its opening axis is Y.
# Express grasp frames with Z=approach, Y=closing and a right-handed X axis.
GRASP_ALIGNMENT = np.array(
    ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)), dtype=np.float64
)


def vector(text: str | None, length: int = 3) -> np.ndarray:
    if not text:
        return np.zeros(length, dtype=np.float64)
    values = np.fromstring(text, sep=" ", dtype=np.float64)
    if values.size != length or not np.all(np.isfinite(values)):
        raise ValueError(f"Invalid URDF vector: {text!r}")
    return values


def compose_transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Build a homogeneous transform from metres and URDF-order radians."""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = np.asarray(xyz, dtype=np.float64)
    roll, pitch, yaw = np.asarray(rpy, dtype=np.float64)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array(((1, 0, 0), (0, cr, -sr), (0, sr, cr)))
    ry = np.array(((cp, 0, sp), (0, 1, 0), (-sp, 0, cp)))
    rz = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)))
    transform[:3, :3] = rz @ ry @ rx
    return transform


def origin_transform(element: ET.Element | None) -> np.ndarray:
    if element is None:
        return np.eye(4, dtype=np.float64)
    return compose_transform(vector(element.get("xyz")), vector(element.get("rpy")))


def axis_transform(axis: np.ndarray, value: float, prismatic: bool) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    if prismatic:
        transform[:3, 3] = axis * value
        return transform
    # Rodrigues' formula handles arbitrary URDF axes, not just XYZ rotations.
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)), dtype=np.float64)
    transform[:3, :3] = (
        np.eye(3) + math.sin(value) * cross + (1.0 - math.cos(value)) * (cross @ cross)
    )
    return transform


def load_stl(path: Path) -> np.ndarray:
    """Return an (N, 3, 3) float32 triangle array from a binary or ASCII STL."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        expected = 84 + count * 50
        if expected == len(data) and count > 0:
            # Each record is normal (3f), vertices (9f), attribute (u2).
            dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])
            records = np.frombuffer(data, dtype=dtype, count=count, offset=84)
            triangles = np.array(records["vertices"], dtype=np.float32)
            if np.all(np.isfinite(triangles)):
                return triangles
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError as exc:
        raise ValueError(f"Malformed or truncated STL: {path}") from exc
    vertices = []
    for line in text.splitlines():
        fields = line.strip().split()
        if len(fields) == 4 and fields[0].lower() == "vertex":
            vertices.append([float(value) for value in fields[1:]])
    if not vertices or len(vertices) % 3:
        raise ValueError(f"Malformed or empty STL: {path}")
    triangles = np.asarray(vertices, dtype=np.float32).reshape((-1, 3, 3))
    if not np.all(np.isfinite(triangles)):
        raise ValueError(f"Non-finite STL vertices: {path}")
    return triangles


def observation_to_urdf(observation: dict[str, float]) -> dict[str, float]:
    """Map raw calibrated follower motor feedback to the official URDF.

    URDF axes already contain the physical joint directions, so the console's
    presentation-only DIRECTIONS must not be applied a second time here.
    """
    joints: dict[str, float] = {}
    for motor, urdf_name in MOTOR_TO_URDF.items():
        value = observation.get(f"{motor}.pos")
        if value is not None and math.isfinite(float(value)):
            joints[urdf_name] = math.radians(float(value))
    gripper = observation.get("gripper.pos")
    if gripper is not None and math.isfinite(float(gripper)):
        opening = min(1.0, max(0.0, float(gripper) / GRIPPER_OPEN_RAD))
        joints["finger_left"] = opening * FINGER_TRAVEL_M
    return joints


@dataclass(frozen=True)
class Visual:
    mesh_path: Path
    origin: np.ndarray
    color: tuple[float, float, float, float]


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    mimic: tuple[str, float, float] | None


class RobotModel:
    def __init__(self, urdf_path: Path = DEFAULT_URDF) -> None:
        self.urdf_path = Path(urdf_path)
        self.root = ET.parse(self.urdf_path).getroot()
        self.materials: dict[str, tuple[float, float, float, float]] = {}
        for material in self.root.findall("material"):
            color = material.find("color")
            if color is not None:
                self.materials[material.get("name", "")] = tuple(
                    float(value) for value in vector(color.get("rgba"), 4)
                )

        self.links: dict[str, list[Visual]] = {}
        self.triangles: dict[Path, np.ndarray] = {}
        for link in self.root.findall("link"):
            visuals = []
            for element in link.findall("visual"):
                mesh = element.find("geometry/mesh")
                if mesh is None or not mesh.get("filename"):
                    continue
                path = (self.urdf_path.parent / mesh.get("filename", "")).resolve()
                if not path.is_file():
                    raise FileNotFoundError(f"Missing visual mesh: {path}")
                material = element.find("material")
                material_name = material.get("name", "") if material is not None else ""
                color = self.materials.get(material_name, (0.55, 0.60, 0.64, 1.0))
                if material is not None and material.find("color") is not None:
                    color = tuple(float(value) for value in vector(material.find("color").get("rgba"), 4))
                visuals.append(Visual(path, origin_transform(element.find("origin")), color))
                if path not in self.triangles:
                    self.triangles[path] = load_stl(path)
            self.links[link.get("name", "")] = visuals

        self.joints: dict[str, Joint] = {}
        child_links = set()
        for element in self.root.findall("joint"):
            parent = element.find("parent")
            child = element.find("child")
            if parent is None or child is None:
                raise ValueError("URDF joint is missing parent/child")
            mimic = None
            mimic_element = element.find("mimic")
            if mimic_element is not None:
                mimic = (
                    mimic_element.get("joint", ""),
                    float(mimic_element.get("multiplier", "1")),
                    float(mimic_element.get("offset", "0")),
                )
            name = element.get("name", "")
            self.joints[name] = Joint(
                name=name,
                kind=element.get("type", "fixed"),
                parent=parent.get("link", ""),
                child=child.get("link", ""),
                origin=origin_transform(element.find("origin")),
                axis=vector(element.find("axis").get("xyz")) if element.find("axis") is not None else np.zeros(3),
                mimic=mimic,
            )
            child_links.add(child.get("link", ""))
        roots = set(self.links) - child_links
        if len(roots) != 1:
            raise ValueError(f"Expected one URDF root link, got {sorted(roots)}")
        self.root_link = roots.pop()
        self._validate_tree()

    def _validate_tree(self) -> None:
        for joint in self.joints.values():
            if joint.parent not in self.links or joint.child not in self.links:
                raise ValueError(f"Joint {joint.name} refers to an unknown link")
            if joint.kind in {"revolute", "continuous", "prismatic"}:
                norm = np.linalg.norm(joint.axis)
                if not math.isfinite(norm) or norm == 0:
                    raise ValueError(f"Joint {joint.name} has no valid axis")

    def forward_kinematics(self, positions: dict[str, float]) -> dict[str, np.ndarray]:
        values = dict(positions)
        for joint in self.joints.values():
            if joint.mimic:
                source, multiplier, offset = joint.mimic
                values[joint.name] = values.get(source, 0.0) * multiplier + offset
        transforms = {self.root_link: np.eye(4, dtype=np.float64)}
        pending = set(self.joints)
        while pending:
            progressed = False
            for name in tuple(pending):
                joint = self.joints[name]
                if joint.parent not in transforms:
                    continue
                motion = axis_transform(
                    joint.axis, values.get(name, 0.0), joint.kind == "prismatic"
                ) if joint.kind != "fixed" else np.eye(4)
                transforms[joint.child] = transforms[joint.parent] @ joint.origin @ motion
                pending.remove(name)
                progressed = True
            if not progressed:
                raise ValueError(f"URDF contains a disconnected or cyclic chain: {sorted(pending)}")
        return transforms

    def gripper_geometry_center(self) -> np.ndarray:
        """Centre of the combined official finger bounds in end_link coordinates.

        This is a geometric reference, not a claim about a custom fixture's
        measured contact point. The latter is represented by grasp_delta below.
        """
        if hasattr(self, "_gripper_center"):
            return self._gripper_center.copy()
        zero_fk = self.forward_kinematics({})
        inverse_end = np.linalg.inv(zero_fk["end_link"])
        points = []
        for link_name in ("finger_left_link", "finger_right_link"):
            for visual in self.links[link_name]:
                relative = inverse_end @ zero_fk[link_name] @ visual.origin
                vertices = self.triangles[visual.mesh_path].reshape(-1, 3)
                homogeneous = np.concatenate((vertices, np.ones((len(vertices), 1))), axis=1)
                points.append((homogeneous @ relative.T)[:, :3])
        bounds = np.concatenate(points)
        self._gripper_center = (bounds.min(axis=0) + bounds.max(axis=0)) / 2.0
        return self._gripper_center.copy()

    def tool_frames(
        self, transforms: dict[str, np.ndarray], grasp_delta: np.ndarray | None = None
    ) -> dict[str, np.ndarray]:
        """Return end-link, geometric gripper-centre and configurable grasp frames.

        grasp_delta is expressed in the aligned grasp frame (Z approach, Y close),
        so users can tune a fixture without altering the official robot URDF.
        """
        end = transforms["end_link"]
        gripper = end @ compose_transform(xyz=self.gripper_geometry_center())
        aligned = gripper.copy()
        aligned[:3, :3] = gripper[:3, :3] @ GRASP_ALIGNMENT
        if grasp_delta is None:
            grasp_delta = np.eye(4)
        grasp = aligned @ grasp_delta
        return {"end": end.copy(), "gripper": gripper, "grasp": grasp}
