"""The RoboForge robot model format.

A model is plain JSON. Units are SI (metres, kilograms, radians).

    {
      "name": "my_arm",
      "base": "fixed" | "floating",
      "materials": {"aluminum_6061": {"density": 2700, "color": "#b8c0c8"}},
      "links": [
        {"name": "base_link", "material": "aluminum_6061",
         "parts": [
           {"id": "p1", "type": "rounded_box",
            "params": {"size": [0.2, 0.2, 0.05], "radius": 0.01},
            "origin": {"xyz": [0, 0, 0.025], "rpy": [0, 0, 0]},
            "material": null, "collision": "auto"}
         ],
         "inertial": null}
      ],
      "joints": [
        {"name": "joint1", "type": "revolute", "parent": "base_link", "child": "link1",
         "origin": {"xyz": [0, 0, 0.05], "rpy": [0, 0, 0]}, "axis": [0, 0, 1],
         "limits": {"lower": -3.14, "upper": 3.14, "effort": 40, "velocity": 2.0},
         "dynamics": {"damping": 0.1, "friction": 0.0},
         "actuator": {"kind": "position", "kp": 200},
         "mimic": null}
      ],
      "sensors": [{"name": "cam", "type": "camera", "link": "link6",
                   "origin": {"xyz": [0, 0, 0.05], "rpy": [0, 0, 0]}, "params": {}}]
    }

Link frames follow URDF: a child link's frame is the joint frame at zero position.
"""
from __future__ import annotations

import copy
import math
import re
from typing import Any

import numpy as np

JOINT_TYPES = ("revolute", "continuous", "prismatic", "fixed")
SENSOR_TYPES = ("camera", "depth_camera", "lidar", "imu", "contact", "force_torque")
COLLISION_MODES = ("auto", "primitive", "box", "mesh", "none")

# Engineering materials with density (kg/m^3) and display colour.
MATERIALS: dict[str, dict[str, Any]] = {
    "aluminum_6061": {"density": 2700, "color": "#b8c0c8", "metalness": 0.7, "roughness": 0.35},
    "aluminum_anodized_black": {"density": 2700, "color": "#2b2e33", "metalness": 0.5, "roughness": 0.45},
    "aluminum_anodized_blue": {"density": 2700, "color": "#2f6fb5", "metalness": 0.5, "roughness": 0.4},
    "aluminum_anodized_red": {"density": 2700, "color": "#b5372f", "metalness": 0.5, "roughness": 0.4},
    "steel": {"density": 7850, "color": "#8a9097", "metalness": 0.8, "roughness": 0.3},
    "stainless_steel": {"density": 8000, "color": "#a9afb5", "metalness": 0.85, "roughness": 0.25},
    "titanium": {"density": 4430, "color": "#8c8a85", "metalness": 0.75, "roughness": 0.35},
    "brass": {"density": 8500, "color": "#c9a44a", "metalness": 0.85, "roughness": 0.3},
    "carbon_fiber": {"density": 1600, "color": "#1d1f22", "metalness": 0.2, "roughness": 0.5},
    "pla": {"density": 1240, "color": "#e8e8e8", "metalness": 0.0, "roughness": 0.7},
    "pla_orange": {"density": 1240, "color": "#ee7a1f", "metalness": 0.0, "roughness": 0.65},
    "petg": {"density": 1270, "color": "#4fa3d9", "metalness": 0.0, "roughness": 0.6},
    "abs": {"density": 1050, "color": "#d9d9d9", "metalness": 0.0, "roughness": 0.7},
    "nylon": {"density": 1150, "color": "#f2efe6", "metalness": 0.0, "roughness": 0.8},
    "polycarbonate": {"density": 1200, "color": "#cfd8dc", "metalness": 0.0, "roughness": 0.3},
    "rubber": {"density": 1100, "color": "#222222", "metalness": 0.0, "roughness": 0.95},
    "tpu": {"density": 1210, "color": "#333438", "metalness": 0.0, "roughness": 0.9},
    "fr4_pcb": {"density": 1850, "color": "#1f6b3a", "metalness": 0.1, "roughness": 0.6},
    "electronics": {"density": 1500, "color": "#3a3d42", "metalness": 0.3, "roughness": 0.5},
    "battery": {"density": 2200, "color": "#3d4a5c", "metalness": 0.2, "roughness": 0.6},
    "motor": {"density": 4500, "color": "#4a4e55", "metalness": 0.6, "roughness": 0.4},
    "glass": {"density": 2500, "color": "#a8d8ea", "metalness": 0.1, "roughness": 0.05},
    "wood": {"density": 700, "color": "#a47148", "metalness": 0.0, "roughness": 0.8},
}

DEFAULT_MATERIAL = "aluminum_6061"

_NAME_RE = re.compile(r"[^A-Za-z0-9_]+")


class SpecError(ValueError):
    """Raised when a model cannot be used at all."""


def safe_name(name: str, fallback: str = "item") -> str:
    out = _NAME_RE.sub("_", str(name or "")).strip("_")
    if not out:
        out = fallback
    if out[0].isdigit():
        out = "_" + out
    return out


def _vec(v: Any, n: int, default: float = 0.0) -> list[float]:
    if v is None:
        return [default] * n
    if isinstance(v, (int, float)):
        return [float(v)] * n
    out = [float(x) for x in list(v)[:n]]
    while len(out) < n:
        out.append(default)
    return out


def norm_origin(o: Any) -> dict[str, list[float]]:
    o = o or {}
    return {"xyz": _vec(o.get("xyz"), 3), "rpy": _vec(o.get("rpy"), 3)}


def normalize(model: dict[str, Any]) -> dict[str, Any]:
    """Fill defaults and coerce types. Returns a new dict; never mutates input."""
    if not isinstance(model, dict):
        raise SpecError("model must be a JSON object")
    m = copy.deepcopy(model)
    m["name"] = safe_name(m.get("name") or "robot", "robot")
    m["base"] = m.get("base") if m.get("base") in ("fixed", "floating") else "fixed"
    mats = dict(MATERIALS)
    for k, v in (m.get("materials") or {}).items():
        base = dict(mats.get(k, {"density": 1000, "color": "#cccccc", "metalness": 0.1, "roughness": 0.6}))
        base.update(v or {})
        mats[k] = base
    m["materials"] = {k: v for k, v in mats.items() if k in (m.get("materials") or {})}

    links = []
    seen_parts: set[str] = set()
    for i, link in enumerate(m.get("links") or []):
        link = dict(link or {})
        link["name"] = safe_name(link.get("name") or f"link{i}", f"link{i}")
        link["material"] = link.get("material") or DEFAULT_MATERIAL
        parts = []
        for j, p in enumerate(link.get("parts") or []):
            p = dict(p or {})
            pid = safe_name(p.get("id") or f"{link['name']}_p{j}", f"p{j}")
            while pid in seen_parts:
                pid = pid + "_"
            seen_parts.add(pid)
            p["id"] = pid
            p["type"] = str(p.get("type") or "box")
            p["params"] = dict(p.get("params") or {})
            p["origin"] = norm_origin(p.get("origin"))
            p["material"] = p.get("material") or None
            p["collision"] = p.get("collision") if p.get("collision") in COLLISION_MODES else "auto"
            if p.get("label") is not None:
                p["label"] = str(p["label"])
            parts.append(p)
        link["parts"] = parts
        inert = link.get("inertial")
        if inert:
            inert = {
                "mass": float(inert.get("mass", 0.0)),
                "com": _vec(inert.get("com"), 3),
                "inertia": _vec(inert.get("inertia"), 6),  # ixx iyy izz ixy ixz iyz
            }
        link["inertial"] = inert or None
        links.append(link)
    m["links"] = links

    joints = []
    for i, j in enumerate(m.get("joints") or []):
        j = dict(j or {})
        j["name"] = safe_name(j.get("name") or f"joint{i}", f"joint{i}")
        j["type"] = j.get("type") if j.get("type") in JOINT_TYPES else "revolute"
        j["parent"] = safe_name(j.get("parent") or "", "")
        j["child"] = safe_name(j.get("child") or "", "")
        j["origin"] = norm_origin(j.get("origin"))
        ax = np.array(_vec(j.get("axis"), 3), dtype=float)
        n = float(np.linalg.norm(ax))
        j["axis"] = (ax / n).round(9).tolist() if n > 1e-9 else [0.0, 0.0, 1.0]
        lim = dict(j.get("limits") or {})
        if j["type"] == "prismatic":
            lim.setdefault("lower", 0.0)
            lim.setdefault("upper", 0.1)
            lim.setdefault("effort", 100.0)
            lim.setdefault("velocity", 0.5)
        else:
            lim.setdefault("lower", -math.pi)
            lim.setdefault("upper", math.pi)
            lim.setdefault("effort", 20.0)
            lim.setdefault("velocity", 2.0)
        j["limits"] = {k: float(lim[k]) for k in ("lower", "upper", "effort", "velocity")}
        if j["limits"]["lower"] > j["limits"]["upper"]:
            j["limits"]["lower"], j["limits"]["upper"] = j["limits"]["upper"], j["limits"]["lower"]
        dyn = dict(j.get("dynamics") or {})
        j["dynamics"] = {"damping": float(dyn.get("damping", 0.05)), "friction": float(dyn.get("friction", 0.0))}
        # missing key -> default position servo; explicit null -> passive joint
        act = j.get("actuator", {"kind": "position"})
        if j["type"] == "fixed" or (j.get("mimic") and act is not None and "actuator" not in j):
            act = None
        elif act == {}:
            act = {"kind": "position"}
        if act is not None:
            act = dict(act)
            act["kind"] = act.get("kind") if act.get("kind") in ("position", "velocity", "motor", "none") else "position"
            if act["kind"] == "none":
                act = None
        j["actuator"] = act
        mim = j.get("mimic")
        if mim and mim.get("joint"):
            j["mimic"] = {
                "joint": safe_name(mim["joint"]),
                "multiplier": float(mim.get("multiplier", 1.0)),
                "offset": float(mim.get("offset", 0.0)),
            }
        else:
            j["mimic"] = None
        joints.append(j)
    m["joints"] = joints

    sensors = []
    for i, s in enumerate(m.get("sensors") or []):
        s = dict(s or {})
        s["name"] = safe_name(s.get("name") or f"sensor{i}", f"sensor{i}")
        s["type"] = s.get("type") if s.get("type") in SENSOR_TYPES else "camera"
        s["link"] = safe_name(s.get("link") or "", "")
        s["origin"] = norm_origin(s.get("origin"))
        s["params"] = dict(s.get("params") or {})
        sensors.append(s)
    m["sensors"] = sensors
    m.setdefault("description", "")
    return m


def material_of(model: dict, link: dict, part: dict | None = None) -> tuple[str, dict]:
    key = (part or {}).get("material") or link.get("material") or DEFAULT_MATERIAL
    mats = model.get("materials") or {}
    mat = mats.get(key) or MATERIALS.get(key)
    if mat is None:
        key, mat = DEFAULT_MATERIAL, MATERIALS[DEFAULT_MATERIAL]
    return key, mat


def tree(model: dict) -> dict[str, Any]:
    """Return root link name plus child map. Does not raise; see validate()."""
    names = [l["name"] for l in model["links"]]
    children = {n: [] for n in names}
    parent_of: dict[str, str] = {}
    for j in model["joints"]:
        if j["parent"] in children and j["child"] in children:
            children[j["parent"]].append(j)
            parent_of[j["child"]] = j["parent"]
    roots = [n for n in names if n not in parent_of]
    return {"roots": roots, "children": children, "parent_of": parent_of}


def validate(model: dict) -> list[dict[str, str]]:
    """Return a list of issues: {level: error|warning|info, where, message}."""
    issues: list[dict[str, str]] = []

    def add(level: str, where: str, msg: str) -> None:
        issues.append({"level": level, "where": where, "message": msg})

    from .parts import CATALOG  # local import to avoid a cycle

    links = model["links"]
    if not links:
        add("error", "model", "The model has no links.")
        return issues
    names = [l["name"] for l in links]
    for n in set(names):
        if names.count(n) > 1:
            add("error", n, f"Link name '{n}' is used {names.count(n)} times.")
    jnames = [j["name"] for j in model["joints"]]
    for n in set(jnames):
        if jnames.count(n) > 1:
            add("error", n, f"Joint name '{n}' is used {jnames.count(n)} times.")
    nameset = set(names)
    child_count: dict[str, int] = {}
    for j in model["joints"]:
        if j["parent"] not in nameset:
            add("error", j["name"], f"Parent link '{j['parent']}' does not exist.")
        if j["child"] not in nameset:
            add("error", j["name"], f"Child link '{j['child']}' does not exist.")
        if j["parent"] == j["child"]:
            add("error", j["name"], "A joint cannot connect a link to itself.")
        child_count[j["child"]] = child_count.get(j["child"], 0) + 1
        if j["type"] in ("revolute", "prismatic"):
            lim = j["limits"]
            if lim["upper"] - lim["lower"] < 1e-6:
                add("warning", j["name"], "Joint range is zero; it cannot move.")
            if lim["effort"] <= 0:
                add("warning", j["name"], "Effort limit is zero; simulators will not move it.")
        if j["mimic"] and j["mimic"]["joint"] not in jnames:
            add("error", j["name"], f"Mimic target '{j['mimic']['joint']}' does not exist.")
    for c, k in child_count.items():
        if k > 1:
            add("error", c, f"Link '{c}' has {k} parent joints. Kinematic trees allow one (closed loops are not supported by URDF).")
    t = tree(model)
    if len(t["roots"]) == 0:
        add("error", "model", "Every link has a parent: the joints form a loop.")
    elif len(t["roots"]) > 1:
        add("error", "model", f"The model has {len(t['roots'])} separate pieces (roots: {', '.join(t['roots'])}). Connect them with joints.")
    # Cycle detection
    seen: set[str] = set()
    for r in t["roots"]:
        stack = [r]
        while stack:
            n = stack.pop()
            if n in seen:
                add("error", n, "Kinematic loop detected.")
                break
            seen.add(n)
            stack.extend(j["child"] for j in t["children"].get(n, []))
    fixed_children = {j["child"] for j in model["joints"] if j["type"] == "fixed"}
    for l in links:
        # empty links on fixed joints are reference frames (TCP, sensor mounts): fine
        if not l["parts"] and not l.get("inertial") and l["name"] not in fixed_children:
            add("warning", l["name"], "Moving link has no geometry and no inertial; simulators need mass.")
        for p in l["parts"]:
            if p["type"] not in CATALOG:
                add("error", f"{l['name']}/{p['id']}", f"Unknown part type '{p['type']}'.")
    for s in model["sensors"]:
        if s["link"] not in nameset:
            add("error", s["name"], f"Sensor link '{s['link']}' does not exist.")
    return issues


# ---------------------------------------------------------------- transforms

def rpy_matrix(rpy: list[float]) -> np.ndarray:
    """URDF convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_rpy(R: np.ndarray) -> list[float]:
    sp = -R[2, 0]
    sp = max(-1.0, min(1.0, sp))
    p = math.asin(sp)
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = 0.0
        y = math.atan2(-R[0, 1], R[1, 1])
    return [r, p, y]


def origin_matrix(o: dict) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(o["rpy"])
    T[:3, 3] = o["xyz"]
    return T


def axis_angle(axis: list[float], angle: float) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / (np.linalg.norm(a) or 1.0)
    x, y, z = a
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def forward_kinematics(model: dict, q: dict[str, float] | None = None) -> dict[str, np.ndarray]:
    """World pose (4x4) of every link for joint values q."""
    q = q or {}
    t = tree(model)
    poses: dict[str, np.ndarray] = {}
    for r in t["roots"]:
        poses[r] = np.eye(4)
        stack = [r]
        while stack:
            n = stack.pop()
            for j in t["children"].get(n, []):
                if j["child"] in poses:
                    continue
                T = poses[n] @ origin_matrix(j["origin"])
                v = float(q.get(j["name"], 0.0))
                M = np.eye(4)
                if j["type"] in ("revolute", "continuous"):
                    M[:3, :3] = axis_angle(j["axis"], v)
                elif j["type"] == "prismatic":
                    M[:3, 3] = np.asarray(j["axis"]) * v
                poses[j["child"]] = T @ M
                stack.append(j["child"])
    return poses


def fmt(v: float) -> str:
    """Compact float formatting for XML exports."""
    if abs(v) < 1e-12:
        return "0"
    s = f"{v:.9g}"
    return s


def fmtv(vs) -> str:
    return " ".join(fmt(float(v)) for v in vs)
