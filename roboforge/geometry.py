"""Turns model parts into meshes and mass properties, with caching."""
from __future__ import annotations

import hashlib
import json
import threading
from collections import OrderedDict
from typing import Any

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from .parts import CATALOG, MM, build_shape
from .spec import material_of, origin_matrix, rpy_matrix

_CACHE: "OrderedDict[str, dict]" = OrderedDict()
_CACHE_MAX = 600
_LOCK = threading.Lock()


def part_key(part: dict) -> str:
    blob = json.dumps({"t": part["type"], "p": part.get("params") or {}, "o": part.get("ops") or []}, sort_keys=True)
    return hashlib.sha1(blob.encode()).hexdigest()[:20]


def _mass_props_mm(shape) -> tuple[float, np.ndarray, np.ndarray]:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    vol = props.Mass()
    c = props.CentreOfMass()
    M = props.MatrixOfInertia()
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return vol, np.array([c.X(), c.Y(), c.Z()]), I


def build_part(part: dict) -> dict[str, Any]:
    """Return cached geometry for a part in its local frame (metres)."""
    key = part_key(part)
    with _LOCK:
        hit = _CACHE.get(key)
        if hit is not None:
            _CACHE.move_to_end(key)
            return hit
    shape, warnings = build_shape(part["type"], part.get("params") or {}, part.get("ops") or [])
    bb = shape.BoundingBox()
    diag = max((bb.xlen ** 2 + bb.ylen ** 2 + bb.zlen ** 2) ** 0.5, 1.0)
    tol = max(0.02, min(diag * 0.0015, 0.5))
    verts, tris = shape.tessellate(tol, 0.25)
    V = np.array([(v.x, v.y, v.z) for v in verts], dtype=np.float64) / MM
    T = np.array(tris, dtype=np.uint32).reshape(-1, 3) if tris else np.zeros((0, 3), np.uint32)
    vol, com, I = _mass_props_mm(shape)
    if vol <= 0:
        warnings.append("solid has zero or negative volume (open shell?)")
        vol = abs(vol)
    out = {
        "key": key,
        "shape": shape,
        "vertices": V.astype(np.float32),
        "triangles": T,
        "volume": vol * 1e-9,                 # m^3
        "com": com / MM,                      # m, part frame
        "inertia_unit": I * 1e-15,            # m^5 (per unit density), about COM, part frame
        "bbox": [[bb.xmin / MM, bb.ymin / MM, bb.zmin / MM], [bb.xmax / MM, bb.ymax / MM, bb.zmax / MM]],
        "warnings": warnings,
    }
    with _LOCK:
        _CACHE[key] = out
        while len(_CACHE) > _CACHE_MAX:
            _CACHE.popitem(last=False)
    return out


def part_mass(model: dict, link: dict, part: dict, geo: dict) -> tuple[float, float]:
    """(mass kg, effective density) for a part, honouring overrides and purchased-part masses."""
    _, mat = material_of(model, link, part)
    density = float(mat.get("density", 1000))
    override = part.get("mass")
    if override is None:
        nm = CATALOG[part["type"]].get("nominal_mass")
        override = nm(part.get("params") or {}) if nm else None
    if override is not None and geo["volume"] > 0:
        mass = float(override)
        return mass, mass / geo["volume"]
    return density * geo["volume"], density


def link_inertial(model: dict, link: dict) -> dict[str, Any]:
    """Mass, COM and inertia tensor (about COM, link frame) of a link."""
    if link.get("inertial"):
        i = link["inertial"]
        return {"mass": i["mass"], "com": list(i["com"]), "inertia": list(i["inertia"]), "source": "manual"}
    total = 0.0
    first = np.zeros(3)
    items = []
    for part in link["parts"]:
        geo = build_part(part)
        mass, dens = part_mass(model, link, part, geo)
        T = origin_matrix(part["origin"])
        R = T[:3, :3]
        c = R @ geo["com"] + T[:3, 3]
        I = dens * (R @ geo["inertia_unit"] @ R.T)
        items.append((mass, c, I))
        total += mass
        first += mass * c
    if total <= 0:
        return {"mass": 0.001, "com": [0, 0, 0], "inertia": [1e-6, 1e-6, 1e-6, 0, 0, 0], "source": "placeholder"}
    com = first / total
    Itot = np.zeros((3, 3))
    for mass, c, I in items:
        d = c - com
        Itot += I + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    # guard against degenerate tensors
    ev = np.linalg.eigvalsh((Itot + Itot.T) / 2)
    floor = max(total * 1e-7, 1e-9)
    if ev.min() < floor:
        Itot += np.eye(3) * (floor - min(ev.min(), 0))
    return {"mass": total, "com": com.tolist(),
            "inertia": [Itot[0, 0], Itot[1, 1], Itot[2, 2], Itot[0, 1], Itot[0, 2], Itot[1, 2]], "source": "cad"}


def collision_shapes(link: dict) -> list[dict[str, Any]]:
    """Collision geometry per part, in the link frame."""
    out = []
    for part in link["parts"]:
        mode = part.get("collision", "auto")
        if mode == "none":
            continue
        geo = build_part(part)
        entry = CATALOG[part["type"]]
        prim = None
        fr = part.get("friction")
        if mode in ("auto", "primitive") and entry.get("primitive") and not part.get("ops"):
            prim = entry["primitive"](part.get("params") or {})
        if mode == "mesh":
            out.append({"part": part["id"], "type": "mesh", "origin": part["origin"], "friction": fr})
            continue
        if prim is not None:
            out.append({"part": part["id"], "type": prim[0], "size": [float(v) for v in prim[1]], "origin": part["origin"], "friction": fr})
            continue
        # oriented bounding box in the part frame
        lo, hi = np.array(geo["bbox"][0]), np.array(geo["bbox"][1])
        size = np.maximum(hi - lo, 1e-4)
        centre = (lo + hi) / 2
        T = origin_matrix(part["origin"])
        c = T[:3, :3] @ centre + T[:3, 3]
        out.append({"part": part["id"], "type": "box", "size": size.tolist(), "friction": fr,
                    "origin": {"xyz": c.tolist(), "rpy": list(part["origin"]["rpy"])}})
    return out


def link_mesh(link: dict) -> tuple[np.ndarray, np.ndarray]:
    """All parts of a link merged into one mesh in the link frame."""
    Vs, Ts, off = [], [], 0
    for part in link["parts"]:
        geo = build_part(part)
        T = origin_matrix(part["origin"])
        V = (geo["vertices"].astype(np.float64) @ T[:3, :3].T) + T[:3, 3]
        Vs.append(V)
        Ts.append(geo["triangles"].astype(np.int64) + off)
        off += len(V)
    if not Vs:
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    return np.vstack(Vs), np.vstack(Ts)


def write_stl(path, V: np.ndarray, T: np.ndarray, name: str = "roboforge") -> None:
    """Binary STL writer (metres)."""
    import struct
    V = np.asarray(V, np.float32)
    T = np.asarray(T, np.int64)
    tri = V[T] if len(T) else np.zeros((0, 3, 3), np.float32)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]) if len(T) else np.zeros((0, 3), np.float32)
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
    rec = np.zeros(len(T), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"] = n
    rec["v"] = tri
    with open(path, "wb") as f:
        f.write(name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(T)))
        f.write(rec.tobytes())


def model_summary(model: dict) -> dict[str, Any]:
    from .spec import forward_kinematics
    poses = forward_kinematics(model)
    links = []
    total, first = 0.0, np.zeros(3)
    for link in model["links"]:
        inert = link_inertial(model, link)
        P = poses.get(link["name"], np.eye(4))
        cw = P[:3, :3] @ np.array(inert["com"]) + P[:3, 3]
        total += inert["mass"]
        first += inert["mass"] * cw
        links.append({"name": link["name"], "mass": inert["mass"], "com": inert["com"], "inertia": inert["inertia"],
                      "source": inert["source"]})
    allV = []
    for link in model["links"]:
        V, _ = link_mesh(link)
        if len(V):
            P = poses.get(link["name"], np.eye(4))
            allV.append(V @ P[:3, :3].T + P[:3, 3])
    if allV:
        A = np.vstack(allV)
        bbox = [A.min(0).tolist(), A.max(0).tolist()]
    else:
        bbox = [[0, 0, 0], [0, 0, 0]]
    dof = sum(1 for j in model["joints"] if j["type"] != "fixed" and not j.get("mimic"))
    return {"total_mass": total, "com": (first / total).tolist() if total > 0 else [0, 0, 0], "links": links,
            "bbox": bbox, "dof": dof, "parts": sum(len(l["parts"]) for l in model["links"])}
