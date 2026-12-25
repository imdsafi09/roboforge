"""Parametric robot generators: arms, mobile bases, legged robots, drones, grippers, gantries."""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from .spec import forward_kinematics, normalize, tree

PI = math.pi
G = 9.81


class B:
    """Small builder for model dicts."""

    def __init__(self, name: str, base: str = "fixed", description: str = ""):
        self.m: dict[str, Any] = {"name": name, "base": base, "description": description,
                                  "links": [], "joints": [], "sensors": [], "materials": {}}
        self._links: dict[str, dict] = {}

    def link(self, name: str, material: str = "aluminum_6061") -> str:
        l = {"name": name, "material": material, "parts": []}
        self.m["links"].append(l)
        self._links[name] = l
        return name

    def part(self, link: str, type_: str, params: dict, xyz=(0, 0, 0), rpy=(0, 0, 0), material=None,
             collision="auto", label=None, mass=None, ops=None, friction=None, pid=None) -> dict:
        l = self._links[link]
        p = {"id": pid or f"{link}_{len(l['parts'])}", "type": type_, "params": params,
             "origin": {"xyz": [float(v) for v in xyz], "rpy": [float(v) for v in rpy]}, "collision": collision}
        if material:
            p["material"] = material
        if label:
            p["label"] = label
        if mass is not None:
            p["mass"] = float(mass)
        if ops:
            p["ops"] = ops
        if friction is not None:
            p["friction"] = float(friction)
        l["parts"].append(p)
        return p

    def joint(self, name, type_, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0), axis=(0, 0, 1), lower=-PI, upper=PI,
              effort=10.0, velocity=2.0, actuator="position", mimic=None, damping=0.05, kp=None) -> dict:
        j = {"name": name, "type": type_, "parent": parent, "child": child,
             "origin": {"xyz": [float(v) for v in xyz], "rpy": [float(v) for v in rpy]}, "axis": list(axis),
             "limits": {"lower": lower, "upper": upper, "effort": effort, "velocity": velocity},
             "dynamics": {"damping": damping, "friction": 0.0},
             "actuator": None if type_ == "fixed" or actuator is None else ({"kind": actuator} | ({"kp": kp} if kp else {})),
             "mimic": mimic}
        self.m["joints"].append(j)
        return j

    def sensor(self, name, type_, link, xyz=(0, 0, 0), rpy=(0, 0, 0), **params):
        self.m["sensors"].append({"name": name, "type": type_, "link": link,
                                  "origin": {"xyz": list(xyz), "rpy": list(rpy)}, "params": params})

    def done(self) -> dict:
        return normalize(self.m)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def nice_effort(t: float) -> float:
    """Round a torque up to a catalogue-like value."""
    if t <= 0:
        return 0.5
    e = 10 ** math.floor(math.log10(t))
    for s in (1, 1.5, 2, 3, 4, 5, 6, 8, 10):
        if t <= s * e:
            return round(s * e, 6)
    return round(10 * e, 6)


# ------------------------------------------------------------ actuator sizing

SPIN_UP = 0.25  # s from standstill to a joint's velocity limit


def size_actuators(model: dict, payload: float = 0.0, safety: float = 2.0, samples: int = 300,
                   only_unset: bool = False, seed: int = 0) -> dict:
    """Set each fixed-base joint's effort from its worst case over random poses, payload at the leaf links included.

    The motor must cover gravity x safety, and gravity plus the torque that takes the joint to its top speed in SPIN_UP
    seconds. The second part is what sizes joints that carry no weight, such as the vertical base axis of an arm.
    """
    from .geometry import link_inertial
    model = normalize(model)
    if model["base"] != "fixed":
        return model
    t = tree(model)
    inert = {l["name"]: link_inertial(model, l) for l in model["links"]}
    leaves = [l["name"] for l in model["links"] if not t["children"].get(l["name"])]
    sub: dict[str, list[str]] = {}

    def subtree(n):
        out = [n]
        for j in t["children"].get(n, []):
            out += subtree(j["child"])
        return out

    for j in model["joints"]:
        sub[j["name"]] = subtree(j["child"])
    rng = np.random.default_rng(seed)
    mov = [j for j in model["joints"] if j["type"] != "fixed"]
    worst = {j["name"]: 0.0 for j in mov}
    gvec = np.array([0, 0, -G])
    for k in range(samples):
        q = {}
        for j in mov:
            if k == 0:
                q[j["name"]] = 0.0
            else:
                lo, hi = (-PI, PI) if j["type"] == "continuous" else (j["limits"]["lower"], j["limits"]["upper"])
                q[j["name"]] = rng.uniform(lo, hi)
        P = forward_kinematics(model, q)
        for j in mov:
            parent = P[j["parent"]]
            from .spec import origin_matrix
            Jf = parent @ origin_matrix(j["origin"])
            a = Jf[:3, :3] @ np.asarray(j["axis"])
            p0 = Jf[:3, 3]
            tau = inertia = 0.0
            for n in sub[j["name"]]:
                mi = inert[n]["mass"] + (payload if n in leaves else 0.0)
                c = P[n][:3, :3] @ np.asarray(inert[n]["com"]) + P[n][:3, 3]
                f = mi * gvec
                if j["type"] == "prismatic":
                    inertia += mi
                else:
                    ixx, iyy, izz, ixy, ixz, iyz = inert[n]["inertia"]
                    al = P[n][:3, :3].T @ a
                    inertia += float(al @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ al)
                    inertia += mi * float(np.sum(np.cross(a, c - p0) ** 2))
                tau += float(np.dot(f, a)) if j["type"] == "prismatic" else float(np.dot(np.cross(c - p0, f), a))
            speed_up = inertia * j["limits"]["velocity"] / SPIN_UP
            worst[j["name"]] = max(worst[j["name"]], abs(tau) * safety, abs(tau) + speed_up)
    for j in model["joints"]:
        if j["name"] in worst and not j.get("mimic"):
            need = nice_effort(max(worst[j["name"]], 0.2))
            if not only_unset or j["limits"]["effort"] <= 0:
                j["limits"]["effort"] = need
    return model


# ---------------------------------------------------------------- arms

def arm(dof: int = 6, reach: float = 0.8, payload: float = 2.0, gripper: bool = True, name: str = "robot_arm",
        color: str = "aluminum_anodized_blue") -> dict:
    dof = int(clamp(dof, 3, 7))
    R = clamp(reach, 0.2, 3.0)
    if R < 0.4:
        return servo_arm(dof=min(dof, 6), reach=R, gripper=gripper, name=name)
    d = clamp(0.11 * R + 0.035, 0.05, 0.2)
    L2, L3a, L3b, w = 0.42 * R, 0.18 * R, 0.24 * R, max(0.09 * R, d * 0.8)
    b = B(name, "fixed", f"{dof}-DOF articulated arm, ~{R:.2f} m reach, {payload:g} kg payload")
    hb = 0.06 * R + 0.04
    b.link("base_link", "aluminum_anodized_black")
    b.part("base_link", "rounded_box", {"size": [2.4 * d, 2.4 * d, 0.015], "radius": 0.01}, (0, 0, 0.0075), label="mounting flange")
    b.part("base_link", "cylinder", {"radius": d * 0.75, "length": hb - 0.015}, (0, 0, 0.015 + (hb - 0.015) / 2), label="pedestal")
    h1 = d * 1.35
    b.link("shoulder_link", color)
    b.part("shoulder_link", "actuator_module", {"diameter": d * 1.05, "length": d * 0.6}, (0, 0, d * 0.3), label="J1 actuator", material="motor")
    b.part("shoulder_link", "enclosure", {"size": [d * 0.95, d * 0.9, h1 - d * 0.6], "wall": 0.003, "corner_radius": d * 0.2}, (0, 0, d * 0.6 + (h1 - d * 0.6) / 2 - d * 0.25))
    b.part("shoulder_link", "actuator_module", {"diameter": d, "length": d * 0.8}, (0, -d * 0.05, h1), (PI / 2, 0, 0), label="J2 actuator", material="motor")
    b.joint("joint1", "revolute", "base_link", "shoulder_link", (0, 0, hb), axis=(0, 0, 1), lower=-PI, upper=PI, velocity=2.0)
    b.link("upper_arm_link", color)
    b.part("upper_arm_link", "tube", {"outer_radius": d * 0.34, "inner_radius": d * 0.28, "length": L2 - d * 0.6}, (0, d * 0.62, L2 / 2), label="upper arm tube")
    b.part("upper_arm_link", "cylinder", {"radius": d * 0.48, "length": d * 0.35}, (0, d * 0.62, 0), (PI / 2, 0, 0), label="shoulder hub")
    b.part("upper_arm_link", "actuator_module", {"diameter": d * 0.85, "length": d * 0.7}, (0, d * 0.62, L2), (PI / 2, 0, 0), label="J3 actuator", material="motor")
    b.joint("joint2", "revolute", "shoulder_link", "upper_arm_link", (0, 0, h1), axis=(0, 1, 0), lower=-PI / 2 - 0.3, upper=PI / 2 + 0.3, velocity=1.8)
    prev, off = "upper_arm_link", L2
    if dof == 7:
        b.link("upper_arm_roll_link", color)
        b.part("upper_arm_roll_link", "tube", {"outer_radius": d * 0.3, "inner_radius": d * 0.25, "length": L2 * 0.25}, (0, d * 0.62, L2 * 0.125))
        b.joint("joint2b", "revolute", "upper_arm_link", "upper_arm_roll_link", (0, 0, L2 * 0.5), axis=(0, 0, 1), velocity=2.2)
    b.link("forearm_link", color)
    b.part("forearm_link", "cylinder", {"radius": d * 0.42, "length": d * 0.3}, (0, 0, 0), (PI / 2, 0, 0), label="elbow hub")
    b.part("forearm_link", "tube", {"outer_radius": d * 0.29, "inner_radius": d * 0.24, "length": L3a}, (0, 0, L3a / 2))
    b.joint("joint3", "revolute", prev, "forearm_link", (0, 0, off), axis=(0, 1, 0), lower=-2.6, upper=2.6, velocity=2.2)
    if dof >= 6:
        b.part("forearm_link", "actuator_module", {"diameter": d * 0.66, "length": d * 0.45}, (0, 0, L3a), label="J4 actuator", material="motor")
    b.link("forearm_roll_link", color)
    b.part("forearm_roll_link", "tube", {"outer_radius": d * 0.26, "inner_radius": d * 0.21, "length": L3b - d * 0.3}, (0, 0, (L3b - d * 0.3) / 2 + d * 0.05))
    b.part("forearm_roll_link", "actuator_module", {"diameter": d * 0.62, "length": d * 0.55}, (0, 0, L3b), (PI / 2, 0, 0), label="J5 actuator", material="motor")
    b.joint("joint4", "revolute" if dof >= 6 else "fixed", "forearm_link", "forearm_roll_link", (0, 0, L3a), axis=(0, 0, 1), lower=-PI, upper=PI, velocity=3.0)
    if dof >= 4:
        b.link("wrist_link", color)
        b.part("wrist_link", "cylinder", {"radius": d * 0.33, "length": d * 0.3}, (0, 0, 0), (PI / 2, 0, 0))
        b.part("wrist_link", "actuator_module", {"diameter": d * 0.5, "length": w * 0.55}, (0, 0, w * 0.55), label="J6 actuator", material="motor")
        b.joint("joint5", "revolute", "forearm_roll_link", "wrist_link", (0, 0, L3b), axis=(0, 1, 0), lower=-2.2, upper=2.2, velocity=3.0)
        last, last_off = "wrist_link", w * 0.55 + w * 0.275
    else:
        last, last_off = "forearm_roll_link", L3b + d * 0.3
    b.link("flange_link", "steel")
    b.part("flange_link", "cylinder", {"radius": d * 0.24, "length": 0.012}, (0, 0, 0.006), label="ISO tool flange",
           ops=[{"op": "holes", "diameter": 0.0055, "points": [[d * 0.16 * math.cos(a), d * 0.16 * math.sin(a)] for a in np.linspace(0, 2 * PI, 4, endpoint=False) + PI / 4]}])
    b.joint("joint6", "revolute" if dof in (5, 6, 7) else "fixed", last, "flange_link", (0, 0, last_off), axis=(0, 0, 1), lower=-2 * PI, upper=2 * PI, velocity=3.5)
    tip = "flange_link"
    if gripper:
        tip = add_parallel_gripper(b, "flange_link", (0, 0, 0.012), size=clamp(d * 1.1, 0.05, 0.16), stroke=clamp(d * 0.4, 0.02, 0.08))
    b.sensor("wrist_camera", "camera", "flange_link", (d * 0.4, 0, 0.03), (0, -PI / 2, 0), width=640, height=480, hfov=1.2)
    b.sensor("wrist_ft", "force_torque", "flange_link", (0, 0, 0.012))
    model = b.done()
    return size_actuators(model, payload=payload, safety=2.0)


def servo_arm(dof: int = 5, reach: float = 0.3, gripper: bool = True, name: str = "desktop_arm") -> dict:
    """Small hobby-servo arm (MG996R style)."""
    R = clamp(reach, 0.15, 0.45)
    L2, L3 = R * 0.42, R * 0.38
    b = B(name, "fixed", f"Desktop servo arm, {dof} DOF, ~{R:.2f} m reach")
    b.link("base_link", "pla_orange")
    b.part("base_link", "cylinder", {"radius": 0.055, "length": 0.012}, (0, 0, 0.006), label="base plate")
    b.part("base_link", "enclosure", {"size": [0.07, 0.07, 0.045], "wall": 0.002, "corner_radius": 0.008}, (0, 0, 0.0345))
    b.part("base_link", "servo", {"model": "standard"}, (0, 0, 0.057), (0, 0, 0), label="base servo")
    b.link("turntable", "pla_orange")
    # each servo horn touches the part it turns: base horn under the turntable, shoulder horn on the right bar,
    # elbow horn on the forearm bar, wrist horn on the bracket
    b.part("turntable", "cylinder", {"radius": 0.035, "length": 0.008}, (0, 0, 0.011))
    b.part("turntable", "u_bracket", {"inner_width": 0.044, "depth": 0.03, "height": 0.045, "thickness": 0.003}, (0, 0, 0.015))
    b.part("turntable", "servo", {"model": "standard"}, (0.021, 0, 0.045), (0, PI / 2, 0), label="shoulder servo", material="motor")
    b.joint("base_yaw", "revolute", "base_link", "turntable", (0, 0, 0.057), axis=(0, 0, 1), lower=-PI / 2, upper=PI / 2, velocity=5.0)
    b.link("upper_arm", "pla")
    b.part("upper_arm", "link_bar", {"length": L2 + 0.03, "width": 0.03, "thickness": 0.004, "lightening_slot": True}, (0.03, 0, L2 / 2), (0, -PI / 2, 0))
    b.part("upper_arm", "link_bar", {"length": L2 + 0.03, "width": 0.03, "thickness": 0.004, "lightening_slot": True}, (-0.03, 0, L2 / 2), (0, -PI / 2, 0))
    b.part("upper_arm", "cylinder", {"radius": 0.005, "length": 0.012}, (-0.028, 0, 0), (0, PI / 2, 0), label="shoulder pivot pin", collision="none")
    b.part("upper_arm", "servo", {"model": "standard"}, (-0.009, 0, L2), (0, -PI / 2, 0), label="elbow servo", material="motor")
    b.joint("shoulder", "revolute", "turntable", "upper_arm", (0, 0, 0.045), axis=(1, 0, 0), lower=-1.6, upper=1.6, velocity=5.0)
    b.link("forearm", "pla")
    b.part("forearm", "link_bar", {"length": L3 + 0.026, "width": 0.026, "thickness": 0.004, "lightening_slot": True}, (-0.0175, 0, L3 / 2), (0, -PI / 2, 0))
    b.part("forearm", "servo", {"model": "micro_9g"}, (0.007, 0, L3), (PI, -PI / 2, 0), label="wrist servo", collision="none", material="motor")
    b.joint("elbow", "revolute", "upper_arm", "forearm", (0, 0, L2), axis=(1, 0, 0), lower=-2.4, upper=2.4, velocity=5.0)
    last, mount = "forearm", (0, 0, L3 + 0.0125)
    if dof >= 4:
        b.link("wrist", "pla")
        b.part("wrist", "u_bracket", {"inner_width": 0.033, "depth": 0.02, "height": 0.028, "thickness": 0.002}, (-0.004, 0, 0.018), (PI, 0, 0))
        b.joint("wrist_pitch", "revolute", "forearm", "wrist", (0, 0, L3), axis=(1, 0, 0), lower=-1.6, upper=1.6, velocity=6.0)
        last, mount = "wrist", (0, 0, 0.018)
    if dof >= 5:
        b.part("wrist", "servo", {"model": "micro_9g"}, (0, 0, 0.0405), (0, 0, 0), label="roll servo", collision="none", material="motor")
        b.link("wrist_roll", "pla")
        b.part("wrist_roll", "plate", {"size": [0.04, 0.03], "thickness": 0.003, "holes_x": 0}, (0, 0, 0.007))
        b.joint("wrist_roll_joint", "revolute", "wrist", "wrist_roll", (0, 0, 0.0405), axis=(0, 0, 1), lower=-PI / 2, upper=PI / 2, velocity=6.0)
        last, mount = "wrist_roll", (0, 0, 0.0085)
    if gripper:
        add_parallel_gripper(b, last, mount, size=0.045, stroke=0.02, material="pla")
    return size_actuators(b.done(), payload=0.1, safety=1.6)


def add_parallel_gripper(b: B, parent: str, xyz, size: float = 0.08, stroke: float = 0.04, material: str = "aluminum_anodized_black") -> str:
    b.link("gripper_base", material)
    b.part("gripper_base", "rounded_box", {"size": [size * 0.7, size * 1.3, size * 0.45], "radius": size * 0.06}, (0, 0, size * 0.225))
    b.part("gripper_base", "linear_rail", {"length": size * 1.2, "width": size * 0.12, "height": size * 0.08, "hole_spacing": 0}, (0, 0, size * 0.49), (0, 0, PI / 2))
    b.joint("gripper_mount", "fixed", parent, "gripper_base", xyz)
    fl = size * 0.75
    for side, sgn in (("left", 1), ("right", -1)):
        n = f"finger_{side}"
        b.link(n, material)
        b.part(n, "gripper_finger", {"length": fl, "width": size * 0.3, "thickness": size * 0.1}, (0, 0, 0), (0, 0, 0 if sgn > 0 else PI))
        b.part(n, "box", {"size": [size * 0.3, size * 0.16, size * 0.06]}, (0, sgn * size * 0.03, size * 0.03), label="finger carriage")
        mim = None if side == "left" else {"joint": "finger_left_joint", "multiplier": 1.0, "offset": 0.0}
        b.joint(f"{n}_joint", "prismatic", "gripper_base", n, (0, sgn * (size * 0.08), size * 0.53), axis=(0, sgn, 0),
                lower=0.0, upper=stroke / 2, effort=40.0, velocity=0.1, mimic=mim, actuator=None if mim else "position")
    b.link("tcp", material)
    b.joint("tcp_joint", "fixed", "gripper_base", "tcp", (0, 0, size * 0.53 + fl * 0.85))
    return "tcp"


def scara(reach: float = 0.5, stroke: float = 0.2, name: str = "scara_robot") -> dict:
    R = clamp(reach, 0.2, 1.2)
    a1, a2 = R * 0.55, R * 0.45
    d = clamp(0.12 * R + 0.04, 0.06, 0.16)
    H = stroke + 0.25
    b = B(name, "fixed", f"SCARA robot, {R:.2f} m reach, {stroke:.2f} m Z stroke")
    b.link("base_link", "aluminum_anodized_black")
    b.part("base_link", "rounded_box", {"size": [d * 2.4, d * 2.4, 0.02], "radius": 0.01}, (0, 0, 0.01))
    b.part("base_link", "enclosure", {"size": [d * 1.6, d * 1.6, H], "wall": 0.004, "corner_radius": d * 0.25}, (-d * 0.2, 0, 0.02 + H / 2))
    b.link("arm1", "aluminum_6061")
    b.part("arm1", "actuator_module", {"diameter": d * 1.2, "length": d * 0.6}, (0, 0, d * 0.3), material="motor")
    b.part("arm1", "enclosure", {"size": [a1, d * 1.0, d * 0.45], "wall": 0.004, "corner_radius": d * 0.2}, (a1 / 2, 0, d * 0.6 + d * 0.225))
    b.part("arm1", "cylinder", {"radius": d * 0.55, "length": d * 0.45}, (a1, 0, d * 0.6 + d * 0.225))
    b.joint("joint1", "revolute", "base_link", "arm1", (0, 0, 0.02 + H), axis=(0, 0, 1), lower=-2.5, upper=2.5, velocity=3.0)
    b.link("arm2", "aluminum_6061")
    b.part("arm2", "actuator_module", {"diameter": d, "length": d * 0.5}, (0, 0, d * 0.25), material="motor")
    b.part("arm2", "enclosure", {"size": [a2, d * 0.85, d * 0.4], "wall": 0.004, "corner_radius": d * 0.18}, (a2 / 2, 0, d * 0.5 + d * 0.2))
    b.part("arm2", "rounded_box", {"size": [d * 0.9, d * 0.9, d * 0.9], "radius": d * 0.15}, (a2, 0, d * 0.5 + d * 0.45))
    b.joint("joint2", "revolute", "arm1", "arm2", (a1, 0, d * 1.05), axis=(0, 0, 1), lower=-2.6, upper=2.6, velocity=4.0)
    b.link("quill", "stainless_steel")
    b.part("quill", "lead_screw", {"diameter": 0.016, "length": 1.9 * stroke + 0.9 * d}, (0, 0, (0.9 * d - 0.1 * stroke) / 2), label="quill shaft")  # long enough to stay in the housing at full stroke
    b.part("quill", "cylinder", {"radius": 0.025, "length": 0.012}, (0, 0, -stroke - 0.006))
    b.joint("joint3", "prismatic", "arm2", "quill", (a2, 0, 0.0), axis=(0, 0, 1), lower=-0.0, upper=stroke * 0.9, velocity=0.5)
    b.link("tool", "aluminum_anodized_black")
    b.part("tool", "suction_cup", {"diameter": 0.03, "height": 0.03}, (0, 0, 0), (PI, 0, 0))
    b.joint("joint4", "revolute", "quill", "tool", (0, 0, -stroke - 0.012), axis=(0, 0, 1), lower=-2 * PI, upper=2 * PI, velocity=6.0)
    m = size_actuators(b.done(), payload=1.0, safety=2.0)
    for j in m["joints"]:
        if j["name"] == "joint3":
            j["limits"]["lower"], j["limits"]["upper"] = -stroke * 0.9, 0.0
    return m


def gantry(size=(0.6, 0.5, 0.3), name: str = "gantry_robot") -> dict:
    X, Y, Z = size
    b = B(name, "fixed", f"Cartesian gantry {X:.2f} x {Y:.2f} x {Z:.2f} m")
    h = max(Z + 0.15, 1.8 * Z + 0.03)  # the tool stays above the floor at full stroke
    b.link("frame", "aluminum_6061")
    for sx in (1, -1):
        for sy in (1, -1):
            b.part("frame", "tslot_extrusion", {"series": "2020", "length": h}, (sx * X / 2, sy * (Y / 2 + 0.04), h / 2))
        b.part("frame", "tslot_extrusion", {"series": "2040", "length": Y + 0.1}, (sx * X / 2, 0, h + 0.01), (PI / 2, 0, 0))
        b.part("frame", "linear_rail", {"length": Y, "width": 0.012, "height": 0.008}, (sx * X / 2, 0, h + 0.025), (0, 0, PI / 2))
    for sy in (1, -1):
        b.part("frame", "tslot_extrusion", {"series": "2020", "length": X}, (0, sy * (Y / 2 + 0.04), 0.03), (0, PI / 2, 0), label="cross member")
    b.link("y_carriage", "aluminum_anodized_black")
    b.part("y_carriage", "tslot_extrusion", {"series": "2040", "length": X + 0.06}, (0, 0, 0.035), (PI / 2, 0, PI / 2))
    for sx in (1, -1):
        b.part("y_carriage", "linear_carriage", {"length": 0.045, "width": 0.027, "height": 0.012}, (sx * X / 2, 0, 0.006), (0, 0, PI / 2))
        b.part("y_carriage", "box", {"size": [0.04, 0.04, 0.014]}, (sx * X / 2, 0, 0.0185), label="riser block")
    b.part("y_carriage", "linear_rail", {"length": X, "width": 0.012, "height": 0.008}, (0, -0.024, 0.035), (PI / 2, 0, 0))
    b.part("y_carriage", "stepper", {"size": "nema17", "length": 0.04}, (X / 2 + 0.03, 0, 0.06), material="motor")
    b.joint("axis_y", "prismatic", "frame", "y_carriage", (0, 0, h + 0.029), axis=(0, 1, 0), lower=-Y / 2 + 0.04, upper=Y / 2 - 0.04, velocity=0.5)
    b.link("x_carriage", "aluminum_anodized_red")
    b.part("x_carriage", "plate", {"size": [0.08, 0.1], "thickness": 0.006}, (0, -0.03, 0.035), (PI / 2, 0, 0))
    b.part("x_carriage", "stepper", {"size": "nema17", "length": 0.04}, (0.04, -0.054, 0.085), material="motor")
    b.joint("axis_x", "prismatic", "y_carriage", "x_carriage", (0, 0, 0), axis=(1, 0, 0), lower=-X / 2 + 0.06, upper=X / 2 - 0.06, velocity=0.5)
    b.link("z_slide", "aluminum_6061")
    b.part("z_slide", "square_tube", {"size": [0.03, 0.03], "wall": 0.002, "length": 1.8 * Z}, (0, -0.048, 0.01 - 0.1 * Z))  # still held by the carriage at full stroke
    b.part("z_slide", "cylinder", {"radius": 0.0135, "length": 0.04}, (0, -0.048, -Z - 0.005), label="spindle / tool")
    b.joint("axis_z", "prismatic", "x_carriage", "z_slide", (0, 0, 0), axis=(0, 0, 1), lower=-Z * 0.8, upper=0.0, velocity=0.3)
    return size_actuators(b.done(), payload=0.5, safety=2.5)


# ------------------------------------------------------- mobile robots

def diff_drive(length=0.35, width=0.3, wheel_radius=0.05, lidar=True, camera=True, name="diff_drive_robot") -> dict:
    L, W, r = length, width, wheel_radius
    ww = clamp(r * 0.5, 0.015, 0.06)
    H = clamp(0.4 * min(L, W), 0.06, 0.3)
    clear = r * 0.45
    zc = clear + H / 2 - r            # chassis centre relative to axle height (base_link origin)
    b = B(name, "floating", f"Differential-drive mobile robot {L:.2f} x {W:.2f} m")
    b.link("base_link", "aluminum_anodized_black")
    b.part("base_link", "enclosure", {"size": [L, W, H], "wall": 0.003, "corner_radius": min(L, W) * 0.12}, (0, 0, zc), label="chassis", mass=None)
    b.part("base_link", "plate", {"size": [L * 0.92, W * 0.92], "thickness": 0.004, "holes_x": 4, "holes_y": 3}, (0, 0, zc + H / 2 + 0.002),
           material="aluminum_6061", label="top deck")
    b.part("base_link", "battery_pack", {"size": [L * 0.45, W * 0.35, H * 0.4]}, (-L * 0.1, 0, zc - H * 0.2), material="battery", collision="none")
    b.part("base_link", "pcb", {"size": [0.085, 0.056]}, (L * 0.2, 0, zc - H * 0.25), material="fr4_pcb", collision="none")
    for side, sgn in (("left", 1), ("right", -1)):
        b.part("base_link", "dc_motor", {"diameter": r * 0.6, "length": r * 0.8, "gearbox_length": r * 0.5}, (0, sgn * (W / 2 - r * 1.35), 0),
               (sgn * PI / 2, 0, 0) if sgn < 0 else (-PI / 2, 0, 0), material="motor", collision="none")
        n = f"{side}_wheel"
        b.link(n, "rubber")
        b.part(n, "wheel", {"radius": r, "width": ww, "hub_radius": r * 0.25, "spokes": 6}, (0, 0, 0), (PI / 2, 0, 0))
        b.joint(f"{side}_wheel_joint", "continuous", "base_link", n, (0, sgn * (W / 2 + ww / 2 + 0.006), 0), axis=(0, 1, 0),
                effort=1.0, velocity=12.0, actuator="velocity")
    br = clamp(r * 0.35, 0.008, 0.03)
    b.part("base_link", "ball_caster", {"ball_radius": br}, (-L / 2 + br * 2.2, 0, br - r), label="rear caster", friction=0.02)
    b.part("base_link", "cylinder", {"radius": br * 0.9, "length": max(zc - H / 2 - (br * 2.6 - r), 0.002)},
           (-L / 2 + br * 2.2, 0, (zc - H / 2 + br * 2.6 - r) / 2), collision="none", label="caster standoff")
    top = zc + H / 2 + 0.004
    if lidar:
        b.part("base_link", "lidar", {"radius": 0.035, "height": 0.04}, (L * 0.15, 0, top), label="2D lidar")
        b.sensor("lidar", "lidar", "base_link", (L * 0.15, 0, top + 0.028), samples=360, range=12)
    if camera:
        b.part("base_link", "camera", {"size": [0.025, 0.09, 0.025]}, (L / 2 - 0.0125, 0, top + 0.0125), label="depth camera")
        b.sensor("front_camera", "depth_camera", "base_link", (L / 2 + 0.001, 0, top + 0.0125), width=640, height=480, hfov=1.5)
    b.sensor("imu", "imu", "base_link", (0, 0, zc))
    m = b.done()
    _wheel_effort(m, r)
    return m


def _wheel_effort(m: dict, r: float, accel: float = 1.5) -> None:
    from .geometry import link_inertial
    M = sum(link_inertial(m, l)["mass"] for l in m["links"])
    wheels = [j for j in m["joints"] if j["type"] == "continuous" and "wheel" in j["name"]]
    if not wheels:
        return
    per = M * (accel + 0.3 * G) * r / len(wheels) * 2.0
    for j in wheels:
        j["limits"]["effort"] = nice_effort(per)
        j["limits"]["velocity"] = round(1.5 / r, 2)


def mecanum(length=0.45, width=0.38, wheel_radius=0.05, name="mecanum_robot") -> dict:
    L, W, r = length, width, wheel_radius
    ww = r * 0.8
    H = 0.08
    zc = r * 0.4 + H / 2 - r
    b = B(name, "floating", f"Omnidirectional mecanum platform {L:.2f} x {W:.2f} m")
    b.link("base_link", "aluminum_anodized_black")
    b.part("base_link", "enclosure", {"size": [L, W - 2 * ww - 0.02, H], "wall": 0.003, "corner_radius": 0.015}, (0, 0, zc), label="chassis")
    b.part("base_link", "plate", {"size": [L * 1.05, W * 0.9], "thickness": 0.005, "holes_x": 5, "holes_y": 4}, (0, 0, zc + H / 2 + 0.0025), material="aluminum_6061")
    b.part("base_link", "battery_pack", {"size": [L * 0.4, W * 0.3, H * 0.6]}, (0, 0, zc), material="battery", collision="none")
    for fx, sx in (("front", 1), ("rear", -1)):
        for side, sy in (("left", 1), ("right", -1)):
            n = f"{fx}_{side}_wheel"
            hand = "left" if sx * sy > 0 else "right"
            b.link(n, "rubber")
            b.part(n, "mecanum_wheel", {"radius": r, "width": ww, "rollers": 9, "hand": hand}, (0, 0, 0), (PI / 2, 0, 0), collision="primitive")
            b.part("base_link", "dc_motor", {"diameter": r * 0.65, "length": r * 0.9, "gearbox_length": r * 0.4},
                   (sx * (L / 2 - r), sy * (W / 2 - ww - 0.01 - r * 0.0), 0), (-sy * PI / 2, 0, 0), material="motor", collision="none")
            b.joint(f"{n}_joint", "continuous", "base_link", n, (sx * (L / 2 - r), sy * (W / 2 - ww / 2), 0), axis=(0, 1, 0), actuator="velocity")
    b.sensor("imu", "imu", "base_link", (0, 0, zc))
    m = b.done()
    _wheel_effort(m, r)
    return m


def tracked_rover(length=0.6, width=0.45, name="tracked_rover") -> dict:
    L, W = length, width
    r = clamp(L * 0.12, 0.04, 0.12)
    tw = clamp(W * 0.18, 0.04, 0.12)
    H = clamp(L * 0.25, 0.08, 0.3)
    b = B(name, "floating", f"Tracked rover {L:.2f} x {W:.2f} m")
    b.link("base_link", "aluminum_anodized_black")
    zc = H / 2 - r * 0.3
    b.part("base_link", "enclosure", {"size": [L, W - 2 * tw - 0.02, H], "wall": 0.003, "corner_radius": 0.02}, (0, 0, zc))
    for side, sy in (("left", 1), ("right", -1)):
        y = sy * (W / 2 - tw / 2)
        b.part("base_link", "track", {"length": L - 2 * r, "wheel_radius": r, "width": tw, "thickness": r * 0.15}, (0, y, 0), material="rubber", collision="none")
        for k, x in enumerate(np.linspace(-(L / 2 - r), L / 2 - r, 4)):
            n = f"{side}_wheel_{k}"
            b.link(n, "aluminum_6061")
            b.part(n, "wheel", {"radius": r, "width": tw * 0.8, "spokes": 5, "tread": False}, (0, 0, 0), (PI / 2, 0, 0))
            b.joint(f"{n}_joint", "continuous", "base_link", n, (float(x), y, 0), axis=(0, 1, 0), actuator="velocity")
    b.part("base_link", "lidar", {"radius": 0.04, "height": 0.05}, (0, 0, zc + H / 2))
    b.sensor("lidar", "lidar", "base_link", (0, 0, zc + H / 2 + 0.035), samples=720, range=30, channels=16, vmin=-0.26, vmax=0.26)
    b.part("base_link", "camera", {}, (L / 2 - 0.0125, 0, zc + H / 2 - 0.02))
    b.sensor("front_camera", "camera", "base_link", (L / 2 + 0.001, 0, zc + H / 2 - 0.02))
    b.sensor("imu", "imu", "base_link", (0, 0, zc))
    m = b.done()
    _wheel_effort(m, r)
    return m


# --------------------------------------------------------------- legged

def quadruped(body_length=0.5, leg_length=0.4, name="quadruped_robot") -> dict:
    BL = clamp(body_length, 0.2, 1.5)
    BW = BL * 0.45
    BH = BL * 0.22
    lt, lc = leg_length * 0.5, leg_length * 0.5
    d = clamp(BL * 0.16, 0.04, 0.14)
    b = B(name, "floating", f"Quadruped, body {BL:.2f} m, legs {leg_length:.2f} m")
    b.link("trunk", "aluminum_anodized_black")
    b.part("trunk", "enclosure", {"size": [BL, BW, BH], "wall": 0.003, "corner_radius": BH * 0.3}, (0, 0, 0), label="body shell")
    b.part("trunk", "battery_pack", {"size": [BL * 0.5, BW * 0.5, BH * 0.5]}, (0, 0, 0), material="battery", collision="none")
    b.part("trunk", "camera", {"size": [0.025, 0.09, 0.025]}, (BL / 2 + 0.0125, 0, 0), label="front depth camera")
    b.sensor("front_camera", "depth_camera", "trunk", (BL / 2 + 0.026, 0, 0))
    b.sensor("imu", "imu", "trunk", (0, 0, 0))
    total_est = BL * BW * BH * 700 + 4 * (3 * d * d * 25 + leg_length * 2.5)
    knee_t = nice_effort(total_est * G / 2 * lc * 0.9 * 1.8)
    hip_t = nice_effort(knee_t * 0.8)
    for fx, sx in (("front", 1), ("rear", -1)):
        for side, sy in (("left", 1), ("right", -1)):
            pre = f"{fx[0]}{side[0]}"
            hip = f"{pre}_hip"
            b.link(hip, "aluminum_6061")
            b.part(hip, "actuator_module", {"diameter": d, "length": d * 0.6}, (0, 0, 0), (0, PI / 2, 0), material="motor")
            b.part(hip, "actuator_module", {"diameter": d, "length": d * 0.6}, (0, sy * d * 0.7, 0), (PI / 2, 0, 0), material="motor")
            b.joint(f"{pre}_hip_abduction", "revolute", "trunk", hip, (sx * (BL / 2 - d * 0.6), sy * BW / 2, 0), axis=(1, 0, 0),
                    lower=-0.8, upper=0.8, effort=hip_t, velocity=20)
            thigh = f"{pre}_thigh"
            b.link(thigh, "aluminum_anodized_red")
            b.part(thigh, "capsule", {"radius": d * 0.22, "length": lt + d * 0.3}, (0, 0, -lt / 2))
            b.joint(f"{pre}_hip_pitch", "revolute", hip, thigh, (0, sy * d * 1.1, 0), axis=(0, 1, 0), lower=-1.6, upper=1.6, effort=hip_t, velocity=20)
            calf = f"{pre}_calf"
            b.link(calf, "carbon_fiber")
            b.part(calf, "capsule", {"radius": d * 0.15, "length": lc}, (0, 0, -lc / 2))
            b.part(calf, "sphere", {"radius": d * 0.24}, (0, 0, -lc), material="rubber", friction=1.2, label="foot")
            b.joint(f"{pre}_knee", "revolute", thigh, calf, (0, 0, -lt), axis=(0, 1, 0), lower=-2.7, upper=-0.0 if sx > 0 else 0.0,
                    effort=knee_t, velocity=20)
            # bend knees forward on front legs, backward on rear legs for a crouched stance range
            jk = b.m["joints"][-1]
            jk["limits"]["lower"], jk["limits"]["upper"] = (-2.7, 0.0) if sx > 0 else (0.0, 2.7)
    b.sensor("foot_contact_fl", "contact", "fl_calf", (0, 0, -lc))
    return b.done()


def hexapod(radius=0.15, leg_length=0.25, name="hexapod_robot") -> dict:
    Rb = clamp(radius, 0.06, 0.5)
    coxa, femur, tibia = leg_length * 0.2, leg_length * 0.35, leg_length * 0.45
    b = B(name, "floating", f"Hexapod, body radius {Rb:.2f} m")
    b.link("body", "pla_orange")
    hexpts = [[Rb * math.cos(a), Rb * math.sin(a)] for a in np.linspace(0, 2 * PI, 6, endpoint=False)]
    b.part("body", "extrude_profile", {"points": hexpts, "height": 0.006}, (0, 0, 0.025))
    b.part("body", "extrude_profile", {"points": hexpts, "height": 0.006}, (0, 0, -0.025))
    b.part("body", "pcb", {"size": [0.085, 0.056]}, (0, 0, 0.03), material="fr4_pcb", collision="none")
    b.part("body", "battery_pack", {"size": [0.1, 0.035, 0.03]}, (0, 0, 0), material="battery", collision="none")
    for a in np.linspace(0, 2 * PI, 6, endpoint=False):
        b.part("body", "cylinder", {"radius": 0.004, "length": 0.05}, (0.6 * Rb * math.cos(a), 0.6 * Rb * math.sin(a), 0), label="standoff", collision="none")
    b.sensor("imu", "imu", "body", (0, 0, 0))
    for k, a in enumerate(np.linspace(0, 2 * PI, 6, endpoint=False) + PI / 6):
        n = f"leg{k}"
        b.part("body", "servo", {"model": "standard"}, (Rb * 0.85 * math.cos(a), Rb * 0.85 * math.sin(a), 0.017), (0, 0, a + PI), material="motor", collision="none")
        b.link(f"{n}_coxa", "pla")
        b.part(f"{n}_coxa", "u_bracket", {"inner_width": 0.022, "depth": 0.025, "height": 0.03}, (coxa / 2, 0, -0.012), (0, 0, PI / 2))
        b.part(f"{n}_coxa", "servo", {"model": "standard"}, (coxa, 0.012, 0), (PI / 2, 0, 0), material="motor", collision="none")
        b.joint(f"{n}_coxa_joint", "revolute", "body", f"{n}_coxa", (Rb * math.cos(a), Rb * math.sin(a), 0.017), (0, 0, float(a)),
                axis=(0, 0, 1), lower=-0.8, upper=0.8, effort=2.0, velocity=6)
        b.link(f"{n}_femur", "pla")
        b.part(f"{n}_femur", "link_bar", {"length": femur + 0.02, "width": 0.022, "thickness": 0.004}, (femur / 2, 0.02, 0), (PI / 2, 0, 0))
        b.part(f"{n}_femur", "servo", {"model": "standard"}, (femur, 0.0, 0), (PI / 2, 0, 0), material="motor", collision="none")
        b.joint(f"{n}_femur_joint", "revolute", f"{n}_coxa", f"{n}_femur", (coxa, 0, 0), axis=(0, -1, 0), lower=-1.4, upper=1.4, effort=2.5, velocity=6)
        b.link(f"{n}_tibia", "pla")
        b.part(f"{n}_tibia", "link_bar", {"length": tibia + 0.005, "width": 0.018, "thickness": 0.004}, (0, 0.02, -tibia / 2 + 0.0075), (PI / 2, PI / 2, 0))
        b.part(f"{n}_tibia", "foot_pad", {"radius": 0.01, "height": 0.015}, (0, 0.02, -tibia + 0.005), (PI, 0, 0), material="rubber", friction=1.2)
        b.joint(f"{n}_tibia_joint", "revolute", f"{n}_femur", f"{n}_tibia", (femur, 0, 0), axis=(0, -1, 0), lower=-1.6, upper=1.2, effort=2.5, velocity=6)
    return b.done()


def humanoid(height=1.2, name="humanoid_robot") -> dict:
    Hh = clamp(height, 0.4, 2.0)
    s = Hh / 1.2
    thigh, shin, foot_h = 0.26 * s, 0.26 * s, 0.05 * s
    torso_h, torso_w, torso_d = 0.36 * s, 0.3 * s, 0.16 * s
    ua, fa = 0.22 * s, 0.22 * s
    hip_w = 0.09 * s
    d = 0.07 * s
    b = B(name, "floating", f"Humanoid robot ~{Hh:.2f} m tall")
    b.link("pelvis", "aluminum_anodized_black")
    b.part("pelvis", "rounded_box", {"size": [torso_d * 0.9, torso_w * 0.85, 0.1 * s], "radius": 0.02 * s}, (0, 0, 0))
    b.link("torso", "polycarbonate")
    b.part("torso", "enclosure", {"size": [torso_d, torso_w, torso_h], "wall": 0.004 * s, "corner_radius": 0.04 * s}, (0, 0, torso_h / 2 + 0.02 * s))
    b.part("torso", "battery_pack", {"size": [torso_d * 0.5, torso_w * 0.6, torso_h * 0.4]}, (0, 0, torso_h * 0.4), material="battery", collision="none")
    b.part("torso", "actuator_module", {"diameter": 0.1 * s, "length": 0.026 * s}, (0, 0, 0.011 * s), material="motor", collision="none", label="waist motor")
    b.joint("waist_yaw", "revolute", "pelvis", "torso", (0, 0, 0.05 * s), axis=(0, 0, 1), lower=-1.0, upper=1.0, effort=nice_effort(60 * s ** 3), velocity=4)
    b.link("head", "polycarbonate")
    b.part("head", "rounded_box", {"size": [0.14 * s, 0.13 * s, 0.14 * s], "radius": 0.05 * s}, (0, 0, 0.09 * s))
    b.part("head", "camera", {"size": [0.025, 0.09, 0.025]}, (0.07 * s, 0, 0.1 * s))
    b.part("head", "cylinder", {"radius": 0.028 * s, "length": 0.036 * s}, (0, 0, 0.006 * s), material="aluminum_6061", collision="none", label="neck")
    b.joint("neck_yaw", "revolute", "torso", "head", (0, 0, torso_h + 0.03 * s), axis=(0, 0, 1), lower=-1.4, upper=1.4, effort=nice_effort(5 * s ** 3), velocity=4)
    b.sensor("head_camera", "depth_camera", "head", (0.083 * s + 0.013, 0, 0.1 * s))
    b.sensor("imu", "imu", "pelvis", (0, 0, 0))
    for side, sy in (("left", 1), ("right", -1)):
        p = side[0]
        # arm: shoulder pitch, shoulder roll, elbow
        b.link(f"{p}_shoulder", "aluminum_6061")
        b.part(f"{p}_shoulder", "actuator_module", {"diameter": d, "length": d * 0.6}, (0, sy * d * 0.3, 0), (PI / 2, 0, 0), material="motor")
        b.joint(f"{p}_shoulder_pitch", "revolute", "torso", f"{p}_shoulder", (0, sy * torso_w / 2, torso_h - 0.04 * s), axis=(0, 1, 0),
                lower=-PI, upper=PI / 2, effort=nice_effort(25 * s ** 3), velocity=5)
        b.link(f"{p}_upper_arm", "aluminum_anodized_blue")
        b.part(f"{p}_upper_arm", "capsule", {"radius": d * 0.42, "length": ua}, (0, 0, -ua / 2))
        b.part(f"{p}_upper_arm", "sphere", {"radius": d * 0.42}, (0, 0, 0), collision="none", label="shoulder ball")
        b.joint(f"{p}_shoulder_roll", "revolute", f"{p}_shoulder", f"{p}_upper_arm", (0, sy * d * 0.75, 0), axis=(1, 0, 0),
                lower=-0.2 if sy > 0 else -2.5, upper=2.5 if sy > 0 else 0.2, effort=nice_effort(20 * s ** 3), velocity=5)
        b.link(f"{p}_forearm", "aluminum_anodized_blue")
        b.part(f"{p}_forearm", "capsule", {"radius": d * 0.36, "length": fa}, (0, 0, -fa / 2))
        b.part(f"{p}_forearm", "sphere", {"radius": d * 0.45}, (0, 0, -fa), label="hand")
        b.part(f"{p}_forearm", "cylinder", {"radius": d * 0.36, "length": d * 0.7}, (0, 0, 0), (PI / 2, 0, 0), material="motor", collision="none", label="elbow motor")
        b.joint(f"{p}_elbow", "revolute", f"{p}_upper_arm", f"{p}_forearm", (0, 0, -ua), axis=(0, 1, 0), lower=-2.4, upper=0.0, effort=nice_effort(12 * s ** 3), velocity=6)
        # leg: hip yaw, roll, pitch, knee, ankle pitch, ankle roll
        b.link(f"{p}_hip_yaw_link", "aluminum_6061")
        b.part(f"{p}_hip_yaw_link", "actuator_module", {"diameter": d * 1.1, "length": d * 0.5}, (0, 0, -d * 0.3), material="motor")
        b.joint(f"{p}_hip_yaw", "revolute", "pelvis", f"{p}_hip_yaw_link", (0, sy * hip_w, -0.05 * s), axis=(0, 0, 1), lower=-0.6, upper=0.6,
                effort=nice_effort(40 * s ** 3), velocity=6)
        b.link(f"{p}_hip_roll_link", "aluminum_6061")
        b.part(f"{p}_hip_roll_link", "actuator_module", {"diameter": d * 1.1, "length": d * 0.6}, (0, 0, 0), (0, PI / 2, 0), material="motor")
        b.joint(f"{p}_hip_roll", "revolute", f"{p}_hip_yaw_link", f"{p}_hip_roll_link", (0, 0, -d * 0.9), axis=(1, 0, 0), lower=-0.5, upper=0.5,
                effort=nice_effort(80 * s ** 3), velocity=6)
        b.link(f"{p}_thigh", "aluminum_anodized_black")
        b.part(f"{p}_thigh", "capsule", {"radius": d * 0.5, "length": thigh}, (0, 0, -thigh / 2))
        b.joint(f"{p}_hip_pitch", "revolute", f"{p}_hip_roll_link", f"{p}_thigh", (0, 0, 0), axis=(0, 1, 0), lower=-2.0, upper=1.0,
                effort=nice_effort(100 * s ** 3), velocity=6)
        b.link(f"{p}_shin", "aluminum_anodized_black")
        b.part(f"{p}_shin", "capsule", {"radius": d * 0.42, "length": shin}, (0, 0, -shin / 2))
        b.part(f"{p}_shin", "cylinder", {"radius": d * 0.45, "length": d * 0.9}, (0, 0, 0), (PI / 2, 0, 0), material="motor", collision="none", label="knee motor")
        b.joint(f"{p}_knee", "revolute", f"{p}_thigh", f"{p}_shin", (0, 0, -thigh), axis=(0, 1, 0), lower=0.0, upper=2.4,
                effort=nice_effort(120 * s ** 3), velocity=8)
        b.link(f"{p}_ankle", "aluminum_6061")
        b.part(f"{p}_ankle", "cylinder", {"radius": d * 0.35, "length": d * 0.8}, (0, 0, 0), (PI / 2, 0, 0))
        b.joint(f"{p}_ankle_pitch", "revolute", f"{p}_shin", f"{p}_ankle", (0, 0, -shin), axis=(0, 1, 0), lower=-1.0, upper=1.0,
                effort=nice_effort(60 * s ** 3), velocity=8)
        b.link(f"{p}_foot", "aluminum_anodized_black")
        b.part(f"{p}_foot", "rounded_box", {"size": [0.22 * s, 0.1 * s, foot_h], "radius": 0.01 * s}, (0.03 * s, 0, -foot_h / 2 - d * 0.35), friction=1.0)
        b.joint(f"{p}_ankle_roll", "revolute", f"{p}_ankle", f"{p}_foot", (0, 0, 0), axis=(1, 0, 0), lower=-0.5, upper=0.5,
                effort=nice_effort(40 * s ** 3), velocity=8)
        b.sensor(f"{p}_foot_ft", "force_torque", f"{p}_foot", (0.03 * s, 0, -d * 0.35))
    return b.done()


# --------------------------------------------------------------- aerial

def quadcopter(arm_span=0.45, prop_diameter=0.254, name="quadcopter") -> dict:
    S = clamp(arm_span, 0.15, 1.5)
    P = clamp(prop_diameter, 0.05, 0.8)
    mot_d = clamp(P * 0.12, 0.012, 0.08)
    b = B(name, "floating", f"Quadcopter, {S:.2f} m motor-to-motor, {P * 39.37:.0f}\" props")
    b.link("base_link", "carbon_fiber")
    b.part("base_link", "rounded_box", {"size": [S * 0.35, S * 0.3, 0.004], "radius": 0.01}, (0, 0, 0.01), label="bottom plate")
    b.part("base_link", "rounded_box", {"size": [S * 0.3, S * 0.25, 0.003], "radius": 0.01}, (0, 0, 0.05), label="top plate")
    for k in range(4):
        a = PI / 4 + k * PI / 2
        b.part("base_link", "cylinder", {"radius": 0.003, "length": 0.037}, (0.12 * S * math.cos(a), 0.12 * S * math.sin(a), 0.03), material="aluminum_anodized_red", collision="none")
    b.part("base_link", "battery_pack", {"size": [S * 0.3, S * 0.09, 0.03]}, (0, 0, 0.0665), material="battery")
    b.part("base_link", "pcb", {"size": [0.036, 0.036], "thickness": 0.0016}, (0, 0, 0.025), material="fr4_pcb", collision="none", label="flight controller")
    b.part("base_link", "camera", {"size": [0.02, 0.035, 0.02], "lenses": 1, "lens_radius": 0.006}, (S * 0.17, 0, 0.022))
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        a = math.atan2(sy, sx)
        L = S / 2
        b.part("base_link", "rounded_box", {"size": [L, 0.022, 0.006], "radius": 0.004}, (L / 2 * math.cos(a), L / 2 * math.sin(a), 0.02), (0, 0, a), label=f"arm {k}")
        mx, my = L * math.cos(a), L * math.sin(a)
        b.part("base_link", "bldc_outrunner", {"diameter": mot_d * 2, "height": mot_d * 1.5}, (mx, my, 0.023), material="motor", mass=0.03 + mot_d * 2)
        b.part("base_link", "cylinder", {"radius": 0.006, "length": 0.08}, (mx * 0.9, my * 0.9, -0.02), material="tpu", collision="auto", label="landing leg")
        n = f"prop{k}"
        b.link(n, "nylon")
        b.part(n, "propeller", {"diameter": P, "blades": 2, "chord": P * 0.11, "pitch_deg": 14 if k % 2 == 0 else -14}, (0, 0, 0), collision="none", mass=0.012)
        b.joint(f"{n}_joint", "continuous", "base_link", n, (mx, my, 0.023 + mot_d * 1.5 + 0.006), axis=(0, 0, 1 if k % 2 == 0 else -1),
                effort=0.2, velocity=900, actuator="velocity")
    b.sensor("imu", "imu", "base_link", (0, 0, 0.026))
    b.sensor("fpv_camera", "camera", "base_link", (S * 0.17 + 0.011, 0, 0.022))
    return b.done()


def pan_tilt(name="pan_tilt_camera") -> dict:
    b = B(name, "fixed", "Pan-tilt camera head")
    b.link("base_link", "pla")
    b.part("base_link", "rounded_box", {"size": [0.08, 0.08, 0.02], "radius": 0.008}, (0, 0, 0.01))
    b.part("base_link", "servo", {"model": "standard"}, (0, 0, 0.057), material="motor")
    b.link("pan_link", "pla")
    b.part("pan_link", "u_bracket", {"inner_width": 0.06, "depth": 0.03, "height": 0.05, "thickness": 0.003}, (0, 0, 0.008))
    b.part("pan_link", "servo", {"model": "standard"}, (0.0315, 0, 0.043), (0, -PI / 2, 0), material="motor")
    b.joint("pan", "revolute", "base_link", "pan_link", (0, 0, 0.057), axis=(0, 0, 1), lower=-PI, upper=PI, effort=1.0, velocity=5)
    b.link("tilt_link", "pla")
    b.part("tilt_link", "plate", {"size": [0.055, 0.04], "thickness": 0.004, "holes_x": 0}, (0, 0, 0.015))
    b.part("tilt_link", "box", {"size": [0.003, 0.02, 0.026]}, (0.023, 0, 0.005), label="drive tab")
    b.part("tilt_link", "box", {"size": [0.003, 0.02, 0.026]}, (-0.026, 0, 0.005), label="pivot tab")
    b.part("tilt_link", "cylinder", {"radius": 0.003, "length": 0.008}, (-0.029, 0, 0), (0, PI / 2, 0), collision="none", label="pivot pin")
    b.part("tilt_link", "camera", {}, (0, 0, 0.0295), material="electronics")
    b.joint("tilt", "revolute", "pan_link", "tilt_link", (0, 0, 0.043), axis=(1, 0, 0), lower=-1.2, upper=1.2, effort=1.0, velocity=5)
    b.sensor("camera", "depth_camera", "tilt_link", (0.0135, 0, 0.0295))
    return size_actuators(b.done(), safety=2.0)


def gripper(stroke=0.06, name="parallel_gripper") -> dict:
    b = B(name, "fixed", f"Parallel-jaw gripper, {stroke * 1000:.0f} mm stroke")
    b.link("mount", "aluminum_6061")
    b.part("mount", "cylinder", {"radius": 0.04, "length": 0.012}, (0, 0, 0.006))
    add_parallel_gripper(b, "mount", (0, 0, 0.012), size=max(stroke * 1.6, 0.05), stroke=stroke)
    return b.done()


# --------------------------------------------------------------- registry

TEMPLATES = {
    "arm": {"label": "Industrial arm", "fn": arm, "params": {"dof": 6, "reach": 0.8, "payload": 2.0, "gripper": True}},
    "servo_arm": {"label": "Desktop servo arm", "fn": servo_arm, "params": {"dof": 5, "reach": 0.3, "gripper": True}},
    "scara": {"label": "SCARA", "fn": scara, "params": {"reach": 0.5, "stroke": 0.2}},
    "gantry": {"label": "Cartesian gantry", "fn": gantry, "params": {"size": [0.6, 0.5, 0.3]}},
    "diff_drive": {"label": "Differential-drive robot", "fn": diff_drive,
                   "params": {"length": 0.35, "width": 0.3, "wheel_radius": 0.05, "lidar": True, "camera": True}},
    "mecanum": {"label": "Mecanum platform", "fn": mecanum, "params": {"length": 0.45, "width": 0.38, "wheel_radius": 0.05}},
    "tracked_rover": {"label": "Tracked rover", "fn": tracked_rover, "params": {"length": 0.6, "width": 0.45}},
    "quadruped": {"label": "Quadruped", "fn": quadruped, "params": {"body_length": 0.5, "leg_length": 0.4}},
    "hexapod": {"label": "Hexapod", "fn": hexapod, "params": {"radius": 0.15, "leg_length": 0.25}},
    "humanoid": {"label": "Humanoid", "fn": humanoid, "params": {"height": 1.2}},
    "quadcopter": {"label": "Quadcopter drone", "fn": quadcopter, "params": {"arm_span": 0.45, "prop_diameter": 0.254}},
    "pan_tilt": {"label": "Pan-tilt camera", "fn": pan_tilt, "params": {}},
    "gripper": {"label": "Parallel gripper", "fn": gripper, "params": {"stroke": 0.06}},
}


def make(kind: str, **params) -> dict:
    t = TEMPLATES[kind]
    p = dict(t["params"])
    p.update({k: v for k, v in params.items() if k in t["params"] or k == "name"})
    return t["fn"](**p)
