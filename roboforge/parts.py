"""Parametric robot part library built on CadQuery / OpenCascade (B-rep solids).

Conventions (shared with the AI prompt and the UI):
* Spec values are SI metres; builders work internally in millimetres.
* Parts are centred on their local origin unless the description says otherwise.
* Rotational parts (cylinders, wheels, gears, motors, shafts...) have their axis along local +Z.
  Use origin rpy [1.5708, 0, 0] to lay a Z axis along -Y, or [0, 1.5708, 0] to lay it along +X.
"""
from __future__ import annotations

import math
from typing import Any, Callable

import cadquery as cq
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf

from .spec import rpy_matrix

MM = 1000.0  # metres -> millimetres


# ----------------------------------------------------------------- helpers

def transform(shape: cq.Shape, xyz_mm=(0, 0, 0), rpy=(0, 0, 0)) -> cq.Shape:
    R = rpy_matrix(list(rpy))
    t = gp_Trsf()
    t.SetValues(R[0, 0], R[0, 1], R[0, 2], xyz_mm[0],
                R[1, 0], R[1, 1], R[1, 2], xyz_mm[1],
                R[2, 0], R[2, 1], R[2, 2], xyz_mm[2])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def solid(x) -> cq.Shape:
    if isinstance(x, cq.Workplane):
        vals = [v for v in x.vals() if isinstance(v, cq.Shape)]
        if not vals:
            raise ValueError("empty geometry")
        return vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    return x


def union(*shapes: cq.Shape) -> cq.Shape:
    shapes = [s for s in shapes if s is not None]
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


def cyl(r, h, z0=None, center=(0, 0)) -> cq.Shape:
    """Cylinder along Z (mm). Centred on z unless z0 given (base height)."""
    base = -h / 2 if z0 is None else z0
    return cq.Solid.makeCylinder(r, h, cq.Vector(center[0], center[1], base), cq.Vector(0, 0, 1))


def box(x, y, z, c=(0, 0, 0)) -> cq.Shape:
    return cq.Solid.makeBox(x, y, z, cq.Vector(c[0] - x / 2, c[1] - y / 2, c[2] - z / 2))


def cyl_dir(r, length, center, direction) -> cq.Shape:
    d = cq.Vector(*direction).normalized()
    p = cq.Vector(*center) - d * (length / 2)
    return cq.Solid.makeCylinder(r, length, p, d)


def holes_z(shape: cq.Shape, pts_mm, d_mm) -> cq.Shape:
    bb = shape.BoundingBox()
    h = (bb.zlen + 2) * 2
    for (x, y) in pts_mm:
        shape = shape.cut(cyl(d_mm / 2, h, z0=bb.zmin - 1 - bb.zlen, center=(x, y)))
    return shape


def dedupe(pts, tol=1e-6):
    """Drop consecutive (and closing) duplicate points: OCC rejects zero-length edges."""
    out = []
    for q in pts:
        if not out or abs(q[0] - out[-1][0]) > tol or abs(q[1] - out[-1][1]) > tol:
            out.append((float(q[0]), float(q[1])))
    while len(out) > 2 and abs(out[0][0] - out[-1][0]) <= tol and abs(out[0][1] - out[-1][1]) <= tol:
        out.pop()
    return out


def m(p: dict, k: str, default: float) -> float:
    """Length param (metres in spec) -> millimetres."""
    v = p.get(k, default)
    return float(v) * MM


def m3(p: dict, k: str, default) -> list[float]:
    v = p.get(k, default)
    if isinstance(v, (int, float)):
        v = [v, v, v]
    v = list(v) + list(default)[len(v):]
    return [float(a) * MM for a in v[:3]]


def m2(p: dict, k: str, default) -> list[float]:
    v = p.get(k, default)
    if isinstance(v, (int, float)):
        v = [v, v]
    v = list(v) + list(default)[len(v):]
    return [float(a) * MM for a in v[:2]]


def iv(p, k, d) -> int:
    try:
        return int(round(float(p.get(k, d))))
    except (TypeError, ValueError):
        return d


def fv(p, k, d) -> float:
    try:
        return float(p.get(k, d))
    except (TypeError, ValueError):
        return d


# ------------------------------------------------------------ primitives

def b_box(p):
    x, y, z = m3(p, "size", [0.1, 0.1, 0.1])
    return box(x, y, z)


def b_rounded_box(p):
    x, y, z = m3(p, "size", [0.1, 0.1, 0.05])
    r = m(p, "radius", 0.005)
    s = box(x, y, z)
    r = min(r, min(x, y, z) / 2 - 0.05)
    if r > 0.05:
        sel = None if p.get("all_edges", False) else "|Z"
        wp = cq.Workplane().add(s)
        s = solid((wp.edges(sel) if sel else wp.edges()).fillet(r))
    return s


def b_cylinder(p):
    return cyl(m(p, "radius", 0.025), m(p, "length", 0.1))


def b_tube(p):
    ro, ri, h = m(p, "outer_radius", 0.025), m(p, "inner_radius", 0.02), m(p, "length", 0.1)
    ri = min(ri, ro - 0.2)
    return cyl(ro, h).cut(cyl(ri, h + 2))


def b_sphere(p):
    return cq.Solid.makeSphere(m(p, "radius", 0.025), angleDegrees1=-90, angleDegrees2=90)


def b_capsule(p):
    r, L = m(p, "radius", 0.02), m(p, "length", 0.1)
    body = max(L - 2 * r, 0.01)
    s = cyl(r, body)
    s = s.fuse(cq.Solid.makeSphere(r, cq.Vector(0, 0, body / 2), angleDegrees1=-90, angleDegrees2=90))
    s = s.fuse(cq.Solid.makeSphere(r, cq.Vector(0, 0, -body / 2), angleDegrees1=-90, angleDegrees2=90))
    return s.clean()


def b_cone(p):
    r1, r2, h = m(p, "radius_bottom", 0.03), m(p, "radius_top", 0.01), m(p, "length", 0.06)
    return cq.Solid.makeCone(r1, r2, h, cq.Vector(0, 0, -h / 2), cq.Vector(0, 0, 1))


def b_torus(p):
    return cq.Solid.makeTorus(m(p, "major_radius", 0.04), m(p, "minor_radius", 0.008))


def b_dome(p):
    r = m(p, "radius", 0.03)
    s = cq.Solid.makeSphere(r, angleDegrees1=0, angleDegrees2=90)
    return s


# ------------------------------------------------------------ structural

def b_plate(p):
    x, y = m2(p, "size", [0.15, 0.1])
    t = m(p, "thickness", 0.003)
    cr = m(p, "corner_radius", 0.004)
    s = box(x, y, t)
    if cr > 0.05 and cr < min(x, y) / 2:
        s = solid(cq.Workplane().add(s).edges("|Z").fillet(cr))
    hd = m(p, "hole_diameter", 0.0034)
    nx, ny = iv(p, "holes_x", 2), iv(p, "holes_y", 2)
    margin = m(p, "hole_margin", 0.006)
    if hd > 0 and nx > 0 and ny > 0:
        xs = [0.0] if nx == 1 else [-x / 2 + margin + i * (x - 2 * margin) / (nx - 1) for i in range(nx)]
        ys = [0.0] if ny == 1 else [-y / 2 + margin + i * (y - 2 * margin) / (ny - 1) for i in range(ny)]
        pts = [(a, b) for a in xs for b in ys]
        s = holes_z(s, pts, hd)
    return s


TSLOT = {"2020": (20, 1, 6.2, 6, 4.2), "2040": (20, 2, 6.2, 6, 4.2), "3030": (30, 1, 8.2, 9, 6.8),
         "4040": (40, 1, 8.2, 12, 8.4), "4080": (40, 2, 8.2, 12, 8.4)}


def b_tslot(p):
    series = str(p.get("series", "2020"))
    s_, n, slot_w, slot_d, core = TSLOT.get(series, TSLOT["2020"])
    L = m(p, "length", 0.2)
    shape = None
    for k in range(n):
        cx = (k - (n - 1) / 2) * s_
        sq = box(s_, s_, L, (cx, 0, 0))
        shape = sq if shape is None else shape.fuse(sq)
    shape = shape.clean()
    W = s_ * n
    cuts = []
    for k in range(n):
        cx = (k - (n - 1) / 2) * s_
        cuts.append(box(slot_w, slot_d, L + 2, (cx, s_ / 2 - slot_d / 2 + 0.01, 0)))
        cuts.append(box(slot_w, slot_d, L + 2, (cx, -s_ / 2 + slot_d / 2 - 0.01, 0)))
        cuts.append(cyl(core / 2, L + 2, center=(cx, 0)))
    cuts.append(box(slot_d, slot_w, L + 2, (W / 2 - slot_d / 2 + 0.01, 0, 0)))
    cuts.append(box(slot_d, slot_w, L + 2, (-W / 2 + slot_d / 2 - 0.01, 0, 0)))
    for c in cuts:
        shape = shape.cut(c)
    return shape


def b_link_bar(p):
    L, w, t = m(p, "length", 0.15), m(p, "width", 0.03), m(p, "thickness", 0.006)
    hd = m(p, "hole_diameter", 0.008)
    L = max(L, w + 0.1)
    s = solid(cq.Workplane("XY").slot2D(L, w).extrude(t).translate((0, 0, -t / 2)))
    if hd > 0:
        s = holes_z(s, [(-(L - w) / 2, 0), ((L - w) / 2, 0)], hd)
    if p.get("lightening_slot", False) and L > 3 * w:
        sl = solid(cq.Workplane("XY").slot2D(L - 2.2 * w, w * 0.45).extrude(t + 2).translate((0, 0, -t / 2 - 1)))
        s = s.cut(sl)
    return s


def b_l_bracket(p):
    w, a, b, t = m(p, "width", 0.03), m(p, "leg_x", 0.04), m(p, "leg_z", 0.04), m(p, "thickness", 0.003)
    s = box(a, w, t, (a / 2, 0, t / 2)).fuse(box(t, w, b, (t / 2, 0, b / 2))).clean()
    hd = m(p, "hole_diameter", 0.0034)
    if hd > 0:
        s = s.cut(cyl(hd / 2, t * 4, center=(a * 0.6 + t * 0.4, 0)))
        s = s.cut(cyl_dir(hd / 2, t * 4, (0, 0, b * 0.6 + t * 0.4), (1, 0, 0)))
    return s


def b_u_bracket(p):
    wi, d, h, t = m(p, "inner_width", 0.03), m(p, "depth", 0.025), m(p, "height", 0.04), m(p, "thickness", 0.002)
    W = wi + 2 * t
    s = box(W, d, t, (0, 0, t / 2))
    s = s.fuse(box(t, d, h, (-W / 2 + t / 2, 0, h / 2))).fuse(box(t, d, h, (W / 2 - t / 2, 0, h / 2))).clean()
    hd = m(p, "hole_diameter", 0.003)
    if hd > 0:
        s = s.cut(cyl_dir(hd / 2, W + 4, (0, 0, h - d / 2), (1, 0, 0)))
        s = s.cut(cyl(hd / 2 * 2.5, t * 4))
    return s


def b_square_tube(p):
    w, h = m2(p, "size", [0.02, 0.02])
    wall, L = m(p, "wall", 0.0015), m(p, "length", 0.2)
    return box(w, h, L).cut(box(max(w - 2 * wall, 0.1), max(h - 2 * wall, 0.1), L + 2))


def b_frame_tube(p):
    pts = [[float(c) * MM for c in pt] for pt in (p.get("points") or [[0, 0, 0], [0.1, 0, 0]])]
    r = m(p, "radius", 0.006)
    shape = None
    for a, b in zip(pts, pts[1:]):
        va, vb = cq.Vector(*a), cq.Vector(*b)
        L = (vb - va).Length
        if L < 1e-6:
            continue
        c = cq.Solid.makeCylinder(r, L, va, (vb - va).normalized())
        shape = c if shape is None else shape.fuse(c)
    for pt in pts[1:-1]:
        shape = shape.fuse(cq.Solid.makeSphere(r, cq.Vector(*pt), angleDegrees1=-90, angleDegrees2=90))
    return shape.clean()


def b_enclosure(p):
    x, y, z = m3(p, "size", [0.15, 0.1, 0.06])
    wall = m(p, "wall", 0.002)
    cr = m(p, "corner_radius", 0.005)
    wp = cq.Workplane().box(x, y, z)
    if cr > 0.05:
        wp = wp.edges("|Z").fillet(min(cr, min(x, y) / 2 - 0.1))
    if p.get("open_top", False):
        wp = wp.faces(">Z").shell(-wall)
    else:
        cavity = cq.Workplane().box(x - 2 * wall, y - 2 * wall, z - 2 * wall)
        inner = min(cr, min(x, y) / 2 - 0.1) - wall  # rounded with the outside, or the cavity cuts through the corners
        if cr > 0.05 and inner > 0.05:
            cavity = cavity.edges("|Z").fillet(inner)
        wp = cq.Workplane().add(solid(wp)).cut(cavity)
    return solid(wp)


# ------------------------------------------------------ power transmission

def _involute_profile(module, z, pa_deg, clearance=0.25, pts_per_flank=8):
    pa = math.radians(pa_deg)
    rp = module * z / 2
    rb = rp * math.cos(pa)
    ra = rp + module
    rf = max(rp - (1 + clearance) * module, 0.5 * rp)
    inv = lambda a: math.tan(a) - a
    half_base = math.pi / (2 * z) + inv(pa)
    r_start = max(rb, rf)
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        # root on the right side of the tooth
        right_root = c - half_base
        pts.append((rf * math.cos(right_root), rf * math.sin(right_root)))
        flank = []
        for i in range(pts_per_flank + 1):
            r = r_start + (ra - r_start) * i / pts_per_flank
            th = inv(math.acos(min(1.0, rb / r)))
            flank.append((r, half_base - th))
        for r, a in flank:
            pts.append((r * math.cos(c - a), r * math.sin(c - a)))
        for r, a in reversed(flank):
            pts.append((r * math.cos(c + a), r * math.sin(c + a)))
        left_root = c + half_base
        pts.append((rf * math.cos(left_root), rf * math.sin(left_root)))
    # remove consecutive duplicates
    out = []
    for q in pts:
        if not out or (abs(q[0] - out[-1][0]) > 1e-6 or abs(q[1] - out[-1][1]) > 1e-6):
            out.append(q)
    return out


def b_spur_gear(p):
    mod = fv(p, "module", 0.001) * MM
    z = max(iv(p, "teeth", 24), 6)
    t = m(p, "thickness", 0.008)
    bore = m(p, "bore", 0.005)
    pts = _involute_profile(mod, z, fv(p, "pressure_angle", 20.0))
    s = solid(cq.Workplane("XY").polyline(dedupe(pts)).close().extrude(t).translate((0, 0, -t / 2)))
    if bore > 0:
        s = s.cut(cyl(bore / 2, t + 2))
    hub = m(p, "hub_length", 0.0)
    if hub > 0:
        hr = max(bore * 1.0, mod * z / 2 * 0.35)
        s = s.fuse(cyl(hr, hub, z0=t / 2)).cut(cyl(bore / 2, t + hub + 4))
    return s


def b_rack(p):
    mod = fv(p, "module", 0.001) * MM
    L, w, h = m(p, "length", 0.1), m(p, "width", 0.008), m(p, "height", 0.01)
    pitch = math.pi * mod
    n = max(int(L / pitch), 1)
    prof = [(-L / 2, -h / 2)]
    top = h / 2
    for i in range(n):
        x0 = -L / 2 + i * pitch
        tw = pitch / 2
        slope = mod * math.tan(math.radians(20))
        prof += [(x0, top - mod * 1.25), (x0 + pitch / 4 - slope, top - mod * 1.25),
                 (x0 + pitch / 4 + slope * 0.2, top), (x0 + pitch / 4 + tw - slope * 0.2, top),
                 (x0 + pitch / 4 + tw + slope, top - mod * 1.25)]
    prof += [(-L / 2 + n * pitch, top - mod * 1.25), (L / 2, top - mod * 1.25), (L / 2, -h / 2)]
    clean = []
    for q in prof:
        q = (min(max(q[0], -L / 2), L / 2), q[1])
        if not clean or abs(q[0] - clean[-1][0]) > 1e-6 or abs(q[1] - clean[-1][1]) > 1e-6:
            clean.append(q)
    return solid(cq.Workplane("XZ").polyline(dedupe(clean)).close().extrude(w / 2, both=True))


def b_pulley(p):
    teeth = max(iv(p, "teeth", 20), 8)
    pitch = m(p, "belt_pitch", 0.002)
    w = m(p, "width", 0.007)
    bore = m(p, "bore", 0.005)
    rp = teeth * pitch / math.pi / 2
    ro, ri = rp - 0.25, rp - 0.25 - 0.75
    pts = []
    for k in range(teeth):
        a0 = 2 * math.pi * k / teeth
        da = 2 * math.pi / teeth
        pts += [(ro * math.cos(a0), ro * math.sin(a0)), (ro * math.cos(a0 + da * 0.55), ro * math.sin(a0 + da * 0.55)),
                (ri * math.cos(a0 + da * 0.6), ri * math.sin(a0 + da * 0.6)), (ri * math.cos(a0 + da * 0.95), ri * math.sin(a0 + da * 0.95))]
    s = solid(cq.Workplane("XY").polyline(dedupe(pts)).close().extrude(w).translate((0, 0, -w / 2)))
    fl = 1.0
    s = s.fuse(cyl(ro + 1.2, fl, z0=w / 2)).fuse(cyl(ro + 1.2, fl, z0=-w / 2 - fl))
    hub = m(p, "hub_length", 0.006)
    if hub > 0:
        s = s.fuse(cyl(max(bore, ro * 0.6), hub, z0=w / 2 + fl))
    return s.cut(cyl(bore / 2, w + 2 * fl + hub + 4, z0=-w / 2 - fl - 2))


def b_shaft(p):
    d, L = m(p, "diameter", 0.008), m(p, "length", 0.1)
    s = cyl(d / 2, L)
    if p.get("d_flat", False):
        s = s.cut(box(d, d, L + 2, (d / 2 + d / 2 - d * 0.1, 0, 0)))
    return s


def b_bearing(p):
    di, do, w = m(p, "inner_diameter", 0.008), m(p, "outer_diameter", 0.022), m(p, "width", 0.007)
    s = cyl(do / 2, w).cut(cyl(di / 2, w + 2))
    mid = (di + do) / 4
    gw = (do - di) / 2 * 0.35
    for z0 in (w / 2 - 0.4, -w / 2 - 0.6):
        ring = cyl(mid + gw / 2, 1.0, z0=z0).cut(cyl(mid - gw / 2, 1.2, z0=z0 - 0.1))
        s = s.cut(ring)
    return s


def b_coupling(p):
    d, L, bore = m(p, "diameter", 0.019), m(p, "length", 0.025), m(p, "bore", 0.005)
    s = cyl(d / 2, L).cut(cyl(bore / 2, L + 2))
    for z0 in (-L * 0.15, L * 0.15):
        s = s.cut(box(d + 2, 0.8, 0.8, (0, 0, z0)))
    return s


def b_lead_screw(p):
    d, L, pitch = m(p, "diameter", 0.008), m(p, "length", 0.2), m(p, "pitch", 0.002)
    r_o, r_i = d / 2, d / 2 - pitch * 0.5
    n = max(int(L / pitch), 1)
    prof = [(0, -L / 2)]
    for i in range(n):
        z0 = -L / 2 + i * pitch
        prof += [(r_i, z0), (r_o, z0 + pitch * 0.35), (r_o, z0 + pitch * 0.65), (r_i, z0 + pitch)]
    prof += [(r_i, L / 2), (0, L / 2)]
    return solid(cq.Workplane("XZ").polyline(dedupe(prof)).close().revolve(360, (0, 0, 0), (0, 1, 0)))


def b_linear_rail(p):
    L, w, h = m(p, "length", 0.3), m(p, "width", 0.012), m(p, "height", 0.008)
    s = box(L, w, h)
    g = min(w * 0.15, 2.0)
    for sy in (1, -1):
        s = s.cut(cyl_dir(g, L + 2, (0, sy * w / 2, h * 0.15), (1, 0, 0)))
    hd = m(p, "hole_diameter", 0.0035)
    sp = m(p, "hole_spacing", 0.025)
    if hd > 0 and sp > 0:
        n = int(L // sp)
        pts = [(-((n - 1) * sp) / 2 + i * sp, 0) for i in range(n)]
        s = holes_z(s, pts, hd)
    return s


def b_linear_carriage(p):
    L, w, h = m(p, "length", 0.045), m(p, "width", 0.027), m(p, "height", 0.01)
    rw = m(p, "rail_width", 0.012)
    s = box(L, w, h).cut(box(L + 2, rw + 0.4, h * 0.55, (0, 0, -h / 2 + h * 0.27)))
    hd = m(p, "hole_diameter", 0.003)
    if hd > 0:
        s = holes_z(s, [(sx * L * 0.3, sy * w * 0.33) for sx in (1, -1) for sy in (1, -1)], hd)
    return s


# ----------------------------------------------------------- actuators

SERVOS = {
    #            L     W     H    ear_span ear_t ear_z  shaft_off horn_d horn_h mass(kg)
    "micro_9g": (23.0, 12.2, 22.5, 32.0, 2.5, 15.5, 5.6, 5.0, 3.5, 0.009),
    "standard": (40.7, 19.7, 37.0, 54.0, 2.5, 27.0, 10.0, 6.0, 5.0, 0.055),
    "dynamixel_xl430": (46.5, 28.5, 34.0, 0.0, 0.0, 0.0, 11.25, 20.0, 3.0, 0.0572),
    "dynamixel_xm430": (46.5, 28.5, 34.0, 0.0, 0.0, 0.0, 11.25, 20.0, 3.0, 0.082),
    "dynamixel_xm540": (58.5, 33.5, 44.0, 0.0, 0.0, 0.0, 13.0, 24.0, 3.0, 0.165),
}


def b_servo(p):
    model = str(p.get("model", "standard"))
    L, W, H, ear, et, ez, off, hd, hh, _ = SERVOS.get(model, SERVOS["standard"])
    # shaft axis is the local Z axis; top of the body is z=0.
    body = box(L, W, H, (-(L / 2 - off), 0, -H / 2))
    if model.startswith("dynamixel"):
        body = solid(cq.Workplane().add(body).edges("|Y").fillet(2.0))
        horn = cyl(hd / 2, hh, z0=0)
        horn = holes_z(horn, [(hd * 0.33 * math.cos(a), hd * 0.33 * math.sin(a)) for a in [i * math.pi / 2 + math.pi / 4 for i in range(4)]], 2.0)
        s = body.fuse(horn).fuse(cyl(hd * 0.2, hh * 0.6, z0=-hh * 0.2, center=(-(L - 2 * off), 0)).translate(cq.Vector(0, 0, -H - hh * 0.4)))
    else:
        ears = box(ear, W, et, (-(L / 2 - off), 0, -(H - ez)))
        ears = holes_z(ears, [(-(L / 2 - off) + sx * (ear / 2 - 2.5), 0) for sx in (1, -1)], 2.2)
        boss = cyl(W * 0.3, 2.0, z0=0)
        spline = cyl(hd / 2 * 0.55, hh, z0=2.0)
        horn = solid(cq.Workplane("XY").slot2D(hd * 3.2, hd * 0.9).extrude(1.6).translate((0, 0, 2.0 + hh - 1.6)))
        s = union(body, ears, boss, spline, horn)
    return s


def m_servo(p):
    return SERVOS.get(str(p.get("model", "standard")), SERVOS["standard"])[9]


def b_dc_motor(p):
    d, L = m(p, "diameter", 0.025), m(p, "length", 0.035)
    sd, sl = m(p, "shaft_diameter", 0.004), m(p, "shaft_length", 0.012)
    body = cyl(d / 2, L, z0=-L)
    if p.get("gearbox_length", 0) and float(p.get("gearbox_length", 0)) > 0:
        g = m(p, "gearbox_length", 0.02)
        body = cyl(d / 2, L, z0=-L - g).fuse(cyl(d / 2 * 0.95, g, z0=-g))
    boss = cyl(min(d * 0.25, d / 2), 1.5, z0=0)
    shaft = cyl(sd / 2, sl, z0=1.5)
    if p.get("d_flat", True):
        shaft = shaft.cut(box(sd, sd, sl, (sd * 0.9, 0, 1.5 + sl / 2 + 0.5)))
    s = union(body, boss, shaft)
    s = holes_z(s, [(d * 0.3, 0), (-d * 0.3, 0)], 2.0) if d > 15 else s
    return s


def b_bldc(p):
    d, h = m(p, "diameter", 0.028), m(p, "height", 0.02)
    sd = m(p, "shaft_diameter", 0.005)
    base = cyl(d / 2 * 0.95, h * 0.15, z0=0)
    bell = cyl(d / 2, h * 0.75, z0=h * 0.15).cut(cyl(d / 2 * 0.88, h * 0.62, z0=h * 0.15))
    cap = cyl(d / 2, h * 0.1, z0=h * 0.9)
    for k in range(6):
        a = k * math.pi / 3
        cap = cap.cut(cyl(d * 0.09, h, center=(d * 0.3 * math.cos(a), d * 0.3 * math.sin(a))))
    stator = cyl(d / 2 * 0.84, h * 0.62, z0=h * 0.18)
    shaft = cyl(sd / 2, h * 0.4, z0=h)
    return union(base, bell, cap, stator, shaft)


NEMA = {"nema14": (35.2, 26.0, 22.0, 5.0, 3.0), "nema17": (42.3, 31.0, 22.0, 5.0, 3.0),
        "nema23": (57.2, 47.1, 38.1, 6.35, 5.0), "nema34": (86.0, 69.6, 73.0, 14.0, 5.5)}


def b_stepper(p):
    size = str(p.get("size", "nema17"))
    W, hs, boss_d, sd, hd = NEMA.get(size, NEMA["nema17"])
    L = m(p, "length", 0.04)
    body = solid(cq.Workplane().add(box(W, W, L, (0, 0, -L / 2))).edges("|Z").chamfer(W * 0.08))
    body = body.cut(box(W + 2, W + 2, L * 0.08, (0, 0, -L * 0.5)).cut(box(W - 1.5, W - 1.5, L, (0, 0, -L * 0.5))))
    body = holes_z(body, [(sx * hs / 2, sy * hs / 2) for sx in (1, -1) for sy in (1, -1)], hd)
    boss = cyl(boss_d / 2, 2.0, z0=0)
    shaft = cyl(sd / 2, m(p, "shaft_length", 0.024), z0=2.0)
    return union(body, boss, shaft)


def m_stepper(p):
    size = str(p.get("size", "nema17"))
    W = NEMA.get(size, NEMA["nema17"])[0] / MM
    return round(W * W * fv(p, "length", 0.04) * 4100, 4)  # empirical steel/copper fill


def b_actuator_module(p):
    d, L = m(p, "diameter", 0.08), m(p, "length", 0.06)
    s = cyl(d / 2, L)
    s = solid(cq.Workplane().add(s).edges().chamfer(min(2.0, d * 0.03)))
    flange = cyl(d / 2 * 0.72, 3.0, z0=L / 2)
    bc = d / 2 * 0.55
    flange = holes_z(flange, [(bc * math.cos(a), bc * math.sin(a)) for a in [k * math.pi / 4 for k in range(8)]], max(d * 0.035, 2.5))
    s = s.fuse(flange)
    for z0 in (-L * 0.3, L * 0.1):
        s = s.cut(cyl(d / 2 + 1, 0.8, z0=z0).cut(cyl(d / 2 - 0.6, 2, z0=z0 - 0.5)))
    return s.clean()


def b_linear_actuator(p):
    d, L = m(p, "diameter", 0.03), m(p, "body_length", 0.15)
    rd, ext = m(p, "rod_diameter", 0.012), m(p, "rod_extension", 0.05)
    body = cyl(d / 2, L, z0=0)
    rod = cyl(rd / 2, ext, z0=L)
    eye = cyl_dir(rd * 0.8, d * 0.6, (0, 0, L + ext + rd * 0.4), (0, 1, 0))
    eye0 = cyl_dir(d * 0.35, d * 0.6, (0, 0, -d * 0.3), (0, 1, 0))
    return union(body, rod, eye, eye0)


# --------------------------------------------------------- locomotion

def b_wheel(p):
    r, w = m(p, "radius", 0.05), m(p, "width", 0.025)
    hub_r = m(p, "hub_radius", 0.01)
    bore = m(p, "bore", 0.005)
    tire_t = r * fv(p, "tire_ratio", 0.22)
    spokes = iv(p, "spokes", 5)
    tire = cyl(r, w).cut(cyl(r - tire_t, w + 2))
    if p.get("tread", True):
        for z0 in (-w * 0.25, w * 0.25):
            tire = tire.cut(cyl(r + 1, 1.2, z0=z0 - 0.6).cut(cyl(r - 1.2, 2, z0=z0 - 1)))
    rim_w = w * 0.85
    rim = cyl(r - tire_t, rim_w).cut(cyl(r - tire_t - max(2.0, r * 0.06), rim_w + 2))
    hub = cyl(hub_r, w)
    parts = [tire, rim, hub]
    inner = r - tire_t - max(2.0, r * 0.06)
    if spokes <= 0:
        parts.append(cyl(inner + 0.5, w * 0.25))
    else:
        for k in range(spokes):
            a = 2 * math.pi * k / spokes
            mid = (inner + hub_r) / 2
            sp = box(inner - hub_r + 1, max(r * 0.12, 2.0), w * 0.3)
            sp = transform(sp, (mid * math.cos(a), mid * math.sin(a), 0), (0, 0, a))
            parts.append(sp)
    s = union(*parts)
    return s.cut(cyl(bore / 2, w + 2)) if bore > 0 else s


def _roller_wheel(p, angle_deg, rows=1):
    r, w = m(p, "radius", 0.05), m(p, "width", 0.04)
    n = max(iv(p, "rollers", 9), 5)
    rr = r * 0.2
    hub = cyl(r - 2 * rr + 0.5, w * 0.9)
    plates = [cyl(r - rr * 0.8, 1.5, z0=w / 2 - 1.5), cyl(r - rr * 0.8, 1.5, z0=-w / 2)] if rows == 1 else []
    rollers = []
    for row in range(rows):
        zoff = 0 if rows == 1 else (row - 0.5) * w * 0.5
        for k in range(n):
            a = 2 * math.pi * (k + 0.5 * row) / n
            t = (-math.sin(a), math.cos(a), 0)
            ang = math.radians(angle_deg)
            d = (t[0] * math.sin(ang), t[1] * math.sin(ang), math.cos(ang))
            L = (w * 0.95 / max(math.cos(ang), 0.5)) if rows == 1 else (2 * math.pi * r / n * 0.9)
            c = ((r - rr) * math.cos(a), (r - rr) * math.sin(a), zoff)
            rollers.append(cyl_dir(rr, L, c, d))
    s = union(hub, *plates, *rollers)
    bore = m(p, "bore", 0.006)
    return s.cut(cyl(bore / 2, w * 2)) if bore > 0 else s


def b_mecanum(p):
    return _roller_wheel(p, 45.0 if p.get("hand", "left") == "left" else -45.0)


def b_omni(p):
    return _roller_wheel(p, 90.0, rows=2)


def b_ball_caster(p):
    r = m(p, "ball_radius", 0.0125)
    ball = cq.Solid.makeSphere(r, angleDegrees1=-90, angleDegrees2=90)
    house = cyl(r * 1.35, r * 1.1, z0=r * 0.15).cut(cq.Solid.makeSphere(r * 1.03, angleDegrees1=-90, angleDegrees2=90))
    flange = box(r * 4, r * 2.2, r * 0.25, (0, 0, r * 1.25 + r * 0.125))
    flange = holes_z(flange, [(r * 1.55, 0), (-r * 1.55, 0)], max(r * 0.25, 2.0))
    return union(ball, house, flange)


def b_track(p):
    L, r, w, t = m(p, "length", 0.25), m(p, "wheel_radius", 0.04), m(p, "width", 0.04), m(p, "thickness", 0.006)
    outer = solid(cq.Workplane("XZ").slot2D(L + 2 * (r + t), 2 * (r + t)).extrude(w / 2, both=True))
    inner = solid(cq.Workplane("XZ").slot2D(L + 2 * r, 2 * r).extrude(w / 2 + 1, both=True))
    s = outer.cut(inner)
    n = max(int(L / (t * 3)), 2)
    for i in range(n):
        x = -L / 2 + (i + 0.5) * L / n
        for zs in (1, -1):
            s = s.fuse(box(t * 0.9, w, t * 0.6, (x, 0, zs * (r + t + t * 0.25))))
    return s.clean()


def b_propeller(p):
    D = m(p, "diameter", 0.127)
    n = max(iv(p, "blades", 2), 2)
    chord = m(p, "chord", 0.014)
    pitch = fv(p, "pitch_deg", 12.0)
    hub_r, hub_h = m(p, "hub_radius", 0.006), m(p, "hub_height", 0.007)
    hub = cyl(hub_r, hub_h)
    blades = []
    span = D / 2 - hub_r * 0.6
    for k in range(n):
        a = 2 * math.pi * k / n
        bl = solid(cq.Workplane("XY").ellipse(span / 2, chord / 2).extrude(max(chord * 0.12, 0.8)).translate((0, 0, -0.4)))
        bl = transform(bl, (0, 0, 0), (math.radians(pitch), 0, 0))
        bl = transform(bl, ((hub_r * 0.6 + span / 2) * math.cos(a), (hub_r * 0.6 + span / 2) * math.sin(a), 0), (0, 0, a))
        blades.append(bl)
    s = union(hub, *blades)
    return s.cut(cyl(max(hub_r * 0.4, 1.0), hub_h + 2))


def b_foot_pad(p):
    r, h = m(p, "radius", 0.02), m(p, "height", 0.02)
    prof = [(0, 0), (r * 0.6, 0), (r, h * 0.35), (r * 0.9, h * 0.7), (r * 0.5, h), (0, h)]
    s = solid(cq.Workplane("XZ").polyline(dedupe(prof)).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    return s.translate(cq.Vector(0, 0, 0))


# ------------------------------------------------------ end effectors

def b_gripper_finger(p):
    L, w, t = m(p, "length", 0.06), m(p, "width", 0.02), m(p, "thickness", 0.008)
    tip = fv(p, "tip_ratio", 0.5)
    prof = [(-w / 2, 0), (w / 2, 0), (w / 2, L * 0.7), (w / 2 * tip, L), (-w / 2 * tip, L), (-w / 2, L * 0.7)]
    s = solid(cq.Workplane("XZ").polyline(dedupe(prof)).close().extrude(t / 2, both=True))
    if p.get("pad", True):
        pad = box(w * tip * 0.9, 1.2, L * 0.45, (0, -t / 2 - 0.6, L * 0.7))
        s = s.fuse(pad)
    s = s.cut(cyl_dir(1.6, t * 3, (0, 0, L * 0.12), (0, 1, 0)))
    return s


def b_suction_cup(p):
    d, h = m(p, "diameter", 0.03), m(p, "height", 0.025)
    r = d / 2
    prof = [(0, 0), (r * 0.25, 0), (r * 0.25, h * 0.4), (r * 0.45, h * 0.55), (r * 0.35, h * 0.7),
            (r, h), (r * 0.9, h), (r * 0.15, h * 0.72), (0, h * 0.72)]
    return solid(cq.Workplane("XZ").polyline(dedupe(prof)).close().revolve(360, (0, 0, 0), (0, 1, 0)))


# -------------------------------------------------- electronics/sensors

def b_pcb(p):
    x, y = m2(p, "size", [0.069, 0.054])
    t = m(p, "thickness", 0.0016)
    s = solid(cq.Workplane().add(box(x, y, t)).edges("|Z").fillet(min(2.0, min(x, y) * 0.08)))
    inset = min(3.5, min(x, y) * 0.12)
    s = holes_z(s, [(sx * (x / 2 - inset), sy * (y / 2 - inset)) for sx in (1, -1) for sy in (1, -1)], 3.2 if min(x, y) > 25 else 2.0)
    if p.get("components", True):
        s = s.fuse(box(x * 0.25, y * 0.25, 1.2, (x * 0.05, 0, t / 2 + 0.6)))
        s = s.fuse(box(x * 0.18, y * 0.3, max(t * 4, 4.0), (-x * 0.32, y * 0.18, t / 2 + max(t * 2, 2.0))))
        s = s.fuse(box(x * 0.6, 2.5, 8.5, (x * 0.05, y / 2 - 3.5, t / 2 + 4.25)))
    return s.clean()


def b_battery(p):
    x, y, z = m3(p, "size", [0.1, 0.035, 0.03])
    s = solid(cq.Workplane().add(box(x, y, z)).edges("|X").fillet(min(y, z) * 0.12))
    lead = box(10, 4, 3, (x / 2 + 5, y * 0.2, 0))
    return s.fuse(lead)


def b_lidar(p):
    r, h = m(p, "radius", 0.035), m(p, "height", 0.04)
    base = solid(cq.Workplane().add(box(r * 2.1, r * 2.1, h * 0.35, (0, 0, h * 0.175))).edges("|Z").fillet(r * 0.25))
    head = cyl(r, h * 0.65, z0=h * 0.35)
    window = cyl(r + 1, h * 0.18, z0=h * 0.6).cut(cyl(r - 1.5, h * 0.3, z0=h * 0.55))
    return base.fuse(head).cut(window).clean()


def b_camera(p):
    x, y, z = m3(p, "size", [0.025, 0.09, 0.025])
    s = solid(cq.Workplane().add(box(x, y, z)).edges("|X").fillet(min(y, z) * 0.45))
    lens_r = m(p, "lens_radius", 0.0045)
    n = max(iv(p, "lenses", 2), 1)
    for k in range(n):
        yy = 0 if n == 1 else (-y * 0.33 + k * (y * 0.66) / (n - 1))
        s = s.cut(cyl_dir(lens_r, 2.0, (x / 2, yy, 0), (1, 0, 0)))
        s = s.fuse(cyl_dir(lens_r * 0.75, 1.0, (x / 2 - 0.5, yy, 0), (1, 0, 0)))
    s = s.cut(cyl(1.4, 6, z0=-z / 2 - 1))
    return s


# ------------------------------------------------------------ custom

def b_extrude(p):
    pts = [(float(a) * MM, float(b) * MM) for a, b in (p.get("points") or [[0, 0], [0.05, 0], [0, 0.05]])]
    h = m(p, "height", 0.005)
    return solid(cq.Workplane("XY").polyline(dedupe(pts)).close().extrude(h).translate((0, 0, -h / 2)))


def b_revolve(p):
    pts = [(abs(float(a)) * MM, float(b) * MM) for a, b in (p.get("points") or [[0, 0], [0.02, 0], [0.02, 0.03], [0, 0.03]])]
    ang = fv(p, "angle_deg", 360.0)
    return solid(cq.Workplane("XZ").polyline(dedupe(pts)).close().revolve(ang, (0, 0, 0), (0, 1, 0)))


# ----------------------------------------------------------- catalog

def P(name, kind, default, label=None, **kw):
    d = {"name": name, "kind": kind, "default": default, "label": label or name.replace("_", " ")}
    d.update(kw)
    return d


CATALOG: dict[str, dict[str, Any]] = {}


def reg(type_, category, label, desc, params, build, nominal_mass: Callable | None = None, primitive=None):
    CATALOG[type_] = {"type": type_, "category": category, "label": label, "description": desc,
                      "params": params, "build": build, "nominal_mass": nominal_mass, "primitive": primitive}


reg("box", "Primitives", "Box", "Rectangular block centred on origin.", [P("size", "vec3", [0.1, 0.1, 0.1])], b_box,
    primitive=lambda p: ("box", list(p.get("size", [0.1, 0.1, 0.1]))))
reg("rounded_box", "Primitives", "Rounded box", "Block with filleted vertical edges (all_edges=true rounds every edge).",
    [P("size", "vec3", [0.1, 0.1, 0.05]), P("radius", "length", 0.005), P("all_edges", "bool", False)], b_rounded_box,
    primitive=lambda p: ("box", list(p.get("size", [0.1, 0.1, 0.05]))))
reg("cylinder", "Primitives", "Cylinder", "Solid cylinder, axis +Z, centred.", [P("radius", "length", 0.025), P("length", "length", 0.1)], b_cylinder,
    primitive=lambda p: ("cylinder", [p.get("radius", 0.025), p.get("length", 0.1)]))
reg("tube", "Primitives", "Tube", "Hollow round tube, axis +Z, centred.",
    [P("outer_radius", "length", 0.025), P("inner_radius", "length", 0.02), P("length", "length", 0.1)], b_tube,
    primitive=lambda p: ("cylinder", [p.get("outer_radius", 0.025), p.get("length", 0.1)]))
reg("sphere", "Primitives", "Sphere", "Sphere centred on origin.", [P("radius", "length", 0.025)], b_sphere,
    primitive=lambda p: ("sphere", [p.get("radius", 0.025)]))
reg("capsule", "Primitives", "Capsule", "Cylinder with hemispherical ends, axis +Z; length is overall.",
    [P("radius", "length", 0.02), P("length", "length", 0.1)], b_capsule,
    primitive=lambda p: ("capsule", [p.get("radius", 0.02), p.get("length", 0.1)]))
reg("cone", "Primitives", "Cone / frustum", "Frustum along +Z, centred.",
    [P("radius_bottom", "length", 0.03), P("radius_top", "length", 0.01), P("length", "length", 0.06)], b_cone)
reg("torus", "Primitives", "Torus", "Ring in the XY plane.", [P("major_radius", "length", 0.04), P("minor_radius", "length", 0.008)], b_torus)
reg("dome", "Primitives", "Dome", "Half sphere; flat face on z=0, bulging to +Z.", [P("radius", "length", 0.03)], b_dome)

reg("plate", "Structure", "Mounting plate", "Flat plate (thickness along Z) with a grid of mounting holes.",
    [P("size", "vec2", [0.15, 0.1]), P("thickness", "length", 0.003), P("corner_radius", "length", 0.004),
     P("hole_diameter", "length", 0.0034), P("holes_x", "int", 2), P("holes_y", "int", 2), P("hole_margin", "length", 0.006)], b_plate,
    primitive=lambda p: ("box", list(p.get("size", [0.15, 0.1])) [:2] + [p.get("thickness", 0.003)]))
reg("tslot_extrusion", "Structure", "T-slot extrusion", "Aluminium T-slot profile along Z, centred. series: 2020, 2040, 3030, 4040, 4080.",
    [P("series", "choice", "2020", options=list(TSLOT)), P("length", "length", 0.2)], b_tslot,
    primitive=lambda p: ("box", [{"2040": 0.04, "4080": 0.08, "3030": 0.03, "4040": 0.04}.get(str(p.get("series", "2020")), 0.02),
                                 {"3030": 0.03, "4040": 0.04, "4080": 0.04}.get(str(p.get("series", "2020")), 0.02), p.get("length", 0.2)]))
reg("link_bar", "Structure", "Link bar", "Flat arm link with rounded ends along X, holes at both ends (centres at ±(length-width)/2), thickness along Z.",
    [P("length", "length", 0.15), P("width", "length", 0.03), P("thickness", "length", 0.006), P("hole_diameter", "length", 0.008),
     P("lightening_slot", "bool", False)], b_link_bar,
    primitive=lambda p: ("box", [p.get("length", 0.15), p.get("width", 0.03), p.get("thickness", 0.006)]))
reg("l_bracket", "Structure", "L bracket", "Angle bracket: inner corner at origin, one leg along +X, other leg along +Z, width along Y.",
    [P("width", "length", 0.03), P("leg_x", "length", 0.04), P("leg_z", "length", 0.04), P("thickness", "length", 0.003),
     P("hole_diameter", "length", 0.0034)], b_l_bracket)
reg("u_bracket", "Structure", "U bracket", "Servo/joint bracket: base on z=0 (centred), two side walls rising to +Z at ±X; pivot holes along X near the top.",
    [P("inner_width", "length", 0.03), P("depth", "length", 0.025), P("height", "length", 0.04), P("thickness", "length", 0.002),
     P("hole_diameter", "length", 0.003)], b_u_bracket)
reg("square_tube", "Structure", "Square tube", "Rectangular hollow section along Z, centred.",
    [P("size", "vec2", [0.02, 0.02]), P("wall", "length", 0.0015), P("length", "length", 0.2)], b_square_tube,
    primitive=lambda p: ("box", list(p.get("size", [0.02, 0.02]))[:2] + [p.get("length", 0.2)]))
reg("frame_tube", "Structure", "Bent tube / frame", "Round tube following a 3D polyline of points (metres, part frame).",
    [P("points", "points3", [[0, 0, 0], [0.1, 0, 0], [0.1, 0, 0.1]]), P("radius", "length", 0.006)], b_frame_tube)
reg("enclosure", "Structure", "Enclosure / shell", "Hollow box (body shell, electronics case). open_top removes the +Z face.",
    [P("size", "vec3", [0.15, 0.1, 0.06]), P("wall", "length", 0.002), P("corner_radius", "length", 0.005), P("open_top", "bool", False)],
    b_enclosure, primitive=lambda p: ("box", list(p.get("size", [0.15, 0.1, 0.06]))))

reg("spur_gear", "Transmission", "Spur gear", "True involute spur gear, axis +Z, centred. Pitch diameter = module*teeth.",
    [P("module", "float", 0.001, unit="m"), P("teeth", "int", 24), P("thickness", "length", 0.008), P("bore", "length", 0.005),
     P("pressure_angle", "float", 20.0, unit="deg"), P("hub_length", "length", 0.0)], b_spur_gear,
    primitive=lambda p: ("cylinder", [float(p.get("module", 0.001)) * (int(p.get("teeth", 24)) + 2) / 2, p.get("thickness", 0.008)]))
reg("rack", "Transmission", "Gear rack", "Straight rack along X, teeth on +Z face.",
    [P("module", "float", 0.001, unit="m"), P("length", "length", 0.1), P("width", "length", 0.008), P("height", "length", 0.01)], b_rack,
    primitive=lambda p: ("box", [p.get("length", 0.1), p.get("width", 0.008), p.get("height", 0.01)]))
reg("timing_pulley", "Transmission", "Timing pulley", "Toothed belt pulley (GT2 default) with flanges and hub, axis +Z.",
    [P("teeth", "int", 20), P("belt_pitch", "length", 0.002), P("width", "length", 0.007), P("bore", "length", 0.005),
     P("hub_length", "length", 0.006)], b_pulley)
reg("shaft", "Transmission", "Shaft", "Round shaft along Z, centred; optional D-flat.",
    [P("diameter", "length", 0.008), P("length", "length", 0.1), P("d_flat", "bool", False)], b_shaft,
    primitive=lambda p: ("cylinder", [float(p.get("diameter", 0.008)) / 2, p.get("length", 0.1)]))
reg("bearing", "Transmission", "Ball bearing", "Deep-groove bearing (608 default), axis +Z.",
    [P("inner_diameter", "length", 0.008), P("outer_diameter", "length", 0.022), P("width", "length", 0.007)], b_bearing,
    primitive=lambda p: ("cylinder", [float(p.get("outer_diameter", 0.022)) / 2, p.get("width", 0.007)]))
reg("coupling", "Transmission", "Shaft coupling", "Rigid/flexible coupling, axis +Z.",
    [P("diameter", "length", 0.019), P("length", "length", 0.025), P("bore", "length", 0.005)], b_coupling,
    primitive=lambda p: ("cylinder", [float(p.get("diameter", 0.019)) / 2, p.get("length", 0.025)]))
reg("lead_screw", "Transmission", "Lead screw", "Threaded rod (trapezoidal look) along Z, centred.",
    [P("diameter", "length", 0.008), P("length", "length", 0.2), P("pitch", "length", 0.002)], b_lead_screw,
    primitive=lambda p: ("cylinder", [float(p.get("diameter", 0.008)) / 2, p.get("length", 0.2)]))
reg("linear_rail", "Transmission", "Linear rail", "Profile guide rail along X (MGN12 default), centred, mounting holes on top.",
    [P("length", "length", 0.3), P("width", "length", 0.012), P("height", "length", 0.008), P("hole_diameter", "length", 0.0035),
     P("hole_spacing", "length", 0.025)], b_linear_rail,
    primitive=lambda p: ("box", [p.get("length", 0.3), p.get("width", 0.012), p.get("height", 0.008)]))
reg("linear_carriage", "Transmission", "Rail carriage", "Carriage block for linear_rail; length along X, rail channel underneath.",
    [P("length", "length", 0.045), P("width", "length", 0.027), P("height", "length", 0.01), P("rail_width", "length", 0.012),
     P("hole_diameter", "length", 0.003)], b_linear_carriage,
    primitive=lambda p: ("box", [p.get("length", 0.045), p.get("width", 0.027), p.get("height", 0.01)]))

reg("servo", "Actuators", "Servo motor", "Hobby/smart servo. Output shaft on local Z axis at x=y=0; body top face at z=0, body below (z<0) extending toward -X; horn above z=0. Models: " + ", ".join(SERVOS) + ".",
    [P("model", "choice", "standard", options=list(SERVOS))], b_servo, nominal_mass=m_servo)
reg("dc_motor", "Actuators", "DC gear motor", "Round DC motor: body from z=-(length+gearbox) to 0, shaft up along +Z.",
    [P("diameter", "length", 0.025), P("length", "length", 0.035), P("gearbox_length", "length", 0.0), P("shaft_diameter", "length", 0.004),
     P("shaft_length", "length", 0.012), P("d_flat", "bool", True)], b_dc_motor)
reg("bldc_outrunner", "Actuators", "BLDC outrunner", "Brushless outrunner (drone motor): base on z=0, bell up to z=height, shaft above.",
    [P("diameter", "length", 0.028), P("height", "length", 0.02), P("shaft_diameter", "length", 0.005)], b_bldc)
reg("stepper", "Actuators", "Stepper motor", "NEMA stepper: square body from z=-length to 0, boss and shaft up along +Z.",
    [P("size", "choice", "nema17", options=list(NEMA)), P("length", "length", 0.04), P("shaft_length", "length", 0.024)], b_stepper,
    nominal_mass=m_stepper)
reg("actuator_module", "Actuators", "Joint actuator", "Integrated robot joint actuator (motor+gearbox), axis +Z, centred, output flange with bolt circle on +Z.",
    [P("diameter", "length", 0.08), P("length", "length", 0.06)], b_actuator_module,
    # real joint modules (motor + strain-wave/planetary gear in an Al housing) average ~2100 kg/m^3 of envelope
    nominal_mass=lambda p: round(2100 * math.pi * (fv(p, "diameter", 0.08) / 2) ** 2 * fv(p, "length", 0.06), 4),
    primitive=lambda p: ("cylinder", [float(p.get("diameter", 0.08)) / 2, p.get("length", 0.06)]))
reg("linear_actuator", "Actuators", "Linear actuator", "Electric/hydraulic cylinder: body from z=0 to body_length, rod extends further along +Z.",
    [P("diameter", "length", 0.03), P("body_length", "length", 0.15), P("rod_diameter", "length", 0.012), P("rod_extension", "length", 0.05)],
    b_linear_actuator)

reg("wheel", "Locomotion", "Wheel", "Spoked wheel with tyre, axle along +Z, centred. For a vehicle wheel rolling along X, use rpy [1.5708, 0, 0].",
    [P("radius", "length", 0.05), P("width", "length", 0.025), P("hub_radius", "length", 0.01), P("bore", "length", 0.005),
     P("spokes", "int", 5), P("tire_ratio", "float", 0.22), P("tread", "bool", True)], b_wheel,
    primitive=lambda p: ("cylinder", [p.get("radius", 0.05), p.get("width", 0.025)]))
reg("mecanum_wheel", "Locomotion", "Mecanum wheel", "Mecanum wheel with 45° rollers, axle +Z. hand: left/right.",
    [P("radius", "length", 0.05), P("width", "length", 0.04), P("rollers", "int", 9), P("hand", "choice", "left", options=["left", "right"]),
     P("bore", "length", 0.006)], b_mecanum,
    primitive=lambda p: ("cylinder", [p.get("radius", 0.05), p.get("width", 0.04)]))
reg("omni_wheel", "Locomotion", "Omni wheel", "Double-row omni wheel, axle +Z.",
    [P("radius", "length", 0.05), P("width", "length", 0.03), P("rollers", "int", 8), P("bore", "length", 0.006)], b_omni,
    primitive=lambda p: ("cylinder", [p.get("radius", 0.05), p.get("width", 0.03)]))
reg("ball_caster", "Locomotion", "Ball caster", "Ball caster: ball centred at origin, housing and mounting flange above (+Z).",
    [P("ball_radius", "length", 0.0125)], b_ball_caster, primitive=lambda p: ("sphere", [p.get("ball_radius", 0.0125)]))
reg("track", "Locomotion", "Track / tread", "Tank track loop in the XZ plane (runs along X), width along Y; wheel centres at x=±length/2.",
    [P("length", "length", 0.25), P("wheel_radius", "length", 0.04), P("width", "length", 0.04), P("thickness", "length", 0.006)], b_track)
reg("propeller", "Locomotion", "Propeller", "Multi-blade propeller in the XY plane, spin axis +Z.",
    [P("diameter", "length", 0.127), P("blades", "int", 2), P("chord", "length", 0.014), P("pitch_deg", "float", 12.0, unit="deg"),
     P("hub_radius", "length", 0.006), P("hub_height", "length", 0.007)], b_propeller,
    primitive=lambda p: ("cylinder", [float(p.get("diameter", 0.127)) / 2, 0.004]))
reg("foot_pad", "Locomotion", "Foot pad", "Rounded rubber foot; flat top at z=height, contact at z=0.",
    [P("radius", "length", 0.02), P("height", "length", 0.02)], b_foot_pad)

reg("gripper_finger", "End effectors", "Gripper finger", "Tapered finger: base at z=0, tip at z=length; width along X, thickness along Y; grip pad on -Y face.",
    [P("length", "length", 0.06), P("width", "length", 0.02), P("thickness", "length", 0.008), P("tip_ratio", "float", 0.5),
     P("pad", "bool", True)], b_gripper_finger)
reg("suction_cup", "End effectors", "Suction cup", "Bellows suction cup: stem at z=0, lip at z=height.",
    [P("diameter", "length", 0.03), P("height", "length", 0.025)], b_suction_cup)

reg("pcb", "Electronics", "Circuit board", "PCB (Raspberry Pi footprint default), thickness along Z, components on +Z.",
    [P("size", "vec2", [0.085, 0.056]), P("thickness", "length", 0.0016), P("components", "bool", True)], b_pcb,
    nominal_mass=lambda p: 0.045)
reg("battery_pack", "Electronics", "Battery pack", "LiPo/Li-ion pack, length along X.",
    [P("size", "vec3", [0.1, 0.035, 0.03])], b_battery, primitive=lambda p: ("box", list(p.get("size", [0.1, 0.035, 0.03]))))
reg("lidar", "Sensors", "2D/3D LiDAR", "Spinning LiDAR: base on z=0, optical head above. Scan plane near z=0.7*height.",
    [P("radius", "length", 0.035), P("height", "length", 0.04)], b_lidar, nominal_mass=lambda p: 0.17)
reg("camera", "Sensors", "Camera / depth camera", "Camera bar (RealSense-like): looks along +X, lenses on the +X face.",
    [P("size", "vec3", [0.025, 0.09, 0.025]), P("lens_radius", "length", 0.0045), P("lenses", "int", 2)], b_camera,
    nominal_mass=lambda p: 0.072, primitive=lambda p: ("box", list(p.get("size", [0.025, 0.09, 0.025]))))

reg("extrude_profile", "Custom", "Extruded profile", "Any closed 2D polygon (XY points, metres) extruded along Z by height, centred.",
    [P("points", "points2", [[0, 0], [0.05, 0], [0.05, 0.02], [0.02, 0.05], [0, 0.05]]), P("height", "length", 0.005)], b_extrude)
reg("revolve_profile", "Custom", "Revolved profile", "Closed 2D profile of [radius, z] points revolved about Z.",
    [P("points", "points2", [[0, 0], [0.02, 0], [0.025, 0.01], [0.01, 0.04], [0, 0.04]]), P("angle_deg", "float", 360.0, unit="deg")], b_revolve)


# ------------------------------------------------------------------ ops

OPS_DOC = """Optional "ops" list on any part, applied in order (lengths in metres, part frame):
  {"op":"fillet","radius":r,"edges":"|Z"}  edges: CadQuery selector (|Z, >Z, <Z, |X ...) or omitted for all edges
  {"op":"chamfer","length":c,"edges":">Z"}
  {"op":"holes","diameter":d,"points":[[x,y],...],"axis":"z"}   through-holes parallel to axis (x|y|z)
  {"op":"shell","thickness":t,"face":">Z"}   hollow out, removing the selected face
  {"op":"cut","part":{"type":..,"params":{..},"origin":{"xyz":[..],"rpy":[..]}}}   boolean subtract another catalog part
  {"op":"add","part":{...}}   boolean union with another catalog part
  {"op":"polar_array","count":n}   n copies rotated about local Z
  {"op":"linear_array","count":n,"step":[dx,dy,dz]}"""


def _apply_ops(shape: cq.Shape, ops: list, warnings: list[str]) -> cq.Shape:
    for op in ops or []:
        kind = op.get("op")
        try:
            if kind in ("fillet", "chamfer"):
                r = float(op.get("radius", op.get("length", 0.001))) * MM
                wp = cq.Workplane().add(shape)
                sel = op.get("edges")
                e = wp.edges(sel) if sel else wp.edges()
                shape = solid(e.fillet(r) if kind == "fillet" else e.chamfer(r))
            elif kind == "holes":
                d = float(op.get("diameter", 0.003)) * MM
                ax = str(op.get("axis", "z")).lower()
                bb = shape.BoundingBox()
                span = max(bb.xlen, bb.ylen, bb.zlen) * 3 + 10
                for pt in op.get("points") or []:
                    a, b = float(pt[0]) * MM, float(pt[1]) * MM
                    if ax == "x":
                        c, dirv = (0, a, b), (1, 0, 0)
                    elif ax == "y":
                        c, dirv = (a, 0, b), (0, 1, 0)
                    else:
                        c, dirv = (a, b, 0), (0, 0, 1)
                    shape = shape.cut(cyl_dir(d / 2, span, c, dirv))
            elif kind == "shell":
                t = float(op.get("thickness", 0.002)) * MM
                shape = solid(cq.Workplane().add(shape).faces(op.get("face", ">Z")).shell(-t))
            elif kind in ("cut", "add"):
                sub = op.get("part") or {}
                other, w2 = build_shape(sub.get("type", "box"), sub.get("params") or {}, sub.get("ops") or [])
                warnings.extend(w2)
                o = sub.get("origin") or {}
                other = transform(other, [float(v) * MM for v in (o.get("xyz") or [0, 0, 0])], o.get("rpy") or [0, 0, 0])
                shape = shape.cut(other) if kind == "cut" else shape.fuse(other).clean()
            elif kind == "polar_array":
                n = max(int(op.get("count", 2)), 1)
                base = shape
                for k in range(1, n):
                    shape = shape.fuse(base.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 360.0 * k / n))
                shape = shape.clean()
            elif kind == "linear_array":
                n = max(int(op.get("count", 2)), 1)
                st = [float(v) * MM for v in (op.get("step") or [0.01, 0, 0])]
                base = shape
                for k in range(1, n):
                    shape = shape.fuse(base.translate(cq.Vector(st[0] * k, st[1] * k, st[2] * k)))
                shape = shape.clean()
            else:
                warnings.append(f"unknown op '{kind}' skipped")
        except Exception as exc:  # OCC failures (e.g. fillet too large) should not kill the model
            warnings.append(f"op '{kind}' failed and was skipped: {exc.__class__.__name__}")
    return shape


def build_shape(type_: str, params: dict, ops: list | None = None) -> tuple[cq.Shape, list[str]]:
    """Build a part solid in its local frame, millimetres. Returns (shape, warnings)."""
    entry = CATALOG.get(type_)
    if entry is None:
        raise ValueError(f"unknown part type '{type_}'")
    warnings: list[str] = []
    shape = entry["build"](params)
    if ops:
        shape = _apply_ops(shape, ops, warnings)
    return shape, warnings


def catalog_public() -> list[dict]:
    """Catalog without builder functions, for the UI and the AI prompt."""
    out = []
    for e in CATALOG.values():
        out.append({k: v for k, v in e.items() if k not in ("build", "nominal_mass", "primitive")})
    return out


def defaults_for(type_: str) -> dict:
    return {p["name"]: p["default"] for p in CATALOG[type_]["params"]}
