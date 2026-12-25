"""Make the template robots move in MuJoCo: walking, squatting, reaching, driving.

    python examples/motions.py quadruped            # trot forward for 6 s, print how far it got
    python examples/motions.py hexapod --out f.json # also save the motion (joint values and base pose per frame)
    python examples/motions.py arm                  # reach between a few poses

The robot is the unchanged template, simulated with contacts, gravity and its own motor limits. The legged motions
have no balance feedback: feet follow fixed paths, turned into joint targets with inverse kinematics.
"""
from __future__ import annotations

import argparse
import json
import math
import tempfile
from pathlib import Path

import mujoco
import numpy as np

from roboforge import exporters, templates
from roboforge.spec import normalize


def ramp(t: float, seconds: float = 0.8) -> float:
    """0 to 1 smoothly, so the robot does not jerk into motion."""
    u = min(max(t / seconds, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def foot_path(phase: float, step: float, lift: float, stance: float = 0.5) -> tuple[float, float]:
    """(forward offset, height) of a foot: slides back on the ground, then swings forward through the air."""
    phase %= 1.0
    if phase < stance:
        return step * (0.5 - phase / stance), 0.0
    u = (phase - stance) / (1 - stance)
    return step * (-0.5 + ramp(u, 1.0)), lift * math.sin(math.pi * u)


def quadruped(model: dict):
    joints = {j["name"]: j for j in model["joints"]}
    leg = abs(joints["fl_knee"]["origin"]["xyz"][2])  # thigh and shin have the same length
    height, period = 1.72 * leg, 0.5

    def targets(t: float) -> dict[str, float]:
        q = {}
        for name, offset in (("fl", 0.0), ("rr", 0.0), ("fr", 0.5), ("rl", 0.5)):
            x, z = foot_path(t / period + offset, 0.55 * leg * ramp(t), 0.3 * leg * ramp(t))
            z -= height
            bend = math.acos(min(max((x * x + z * z) / (2 * leg * leg) - 1, -1), 1))
            knee = -bend if name[0] == "f" else bend  # front knees point back, rear knees forward
            q[f"{name}_knee"] = knee
            q[f"{name}_hip_pitch"] = math.atan2(-x, -z) - knee / 2
        return q
    return targets


def hexapod(model: dict):
    joints = {j["name"]: j for j in model["joints"]}
    coxa = joints["leg0_femur_joint"]["origin"]["xyz"][0]
    femur = joints["leg0_tibia_joint"]["origin"]["xyz"][0]
    tibia = _tibia_length(model)
    reach, height, period = coxa + 1.1 * femur, 0.8 * tibia, 0.9

    def targets(t: float) -> dict[str, float]:
        q = {}
        for i in range(6):
            yaw = joints[f"leg{i}_coxa_joint"]["origin"]["rpy"][2]
            dx, dz = foot_path(t / period + 0.5 * (i % 2), 0.6 * femur * ramp(t), 0.35 * femur * ramp(t))  # three legs at a time
            # body-forward motion seen from the leg's own frame
            x, y = reach + dx * math.cos(yaw), -dx * math.sin(yaw)
            r, z = math.hypot(x, y) - coxa, dz - height
            d2 = r * r + z * z
            inner = math.acos(min(max((d2 - femur**2 - tibia**2) / (2 * femur * tibia), -1), 1))
            q[f"leg{i}_coxa_joint"] = math.atan2(y, x)
            q[f"leg{i}_tibia_joint"] = math.pi / 2 - inner  # the lower leg points straight down at zero
            q[f"leg{i}_femur_joint"] = math.atan2(z, r) + math.atan2(tibia * math.sin(inner), femur + tibia * math.cos(inner))
        return q
    return targets


def _tibia_length(model: dict) -> float:
    """Distance from the knee down to the foot."""
    from roboforge.geometry import link_mesh
    link = next(l for l in model["links"] if l["name"] == next(j["child"] for j in model["joints"] if j["name"] == "leg0_tibia_joint"))
    return float(-np.min(link_mesh(link)[0][:, 2]))


def humanoid(model: dict):
    def targets(t: float) -> dict[str, float]:
        a = 0.55 * (1 - math.cos(2 * math.pi * t / 3)) / 2  # one squat every 3 s
        q = {}
        for s in "lr":
            q.update({f"{s}_hip_pitch": -a, f"{s}_knee": 2 * a, f"{s}_ankle_pitch": -a,
                      f"{s}_shoulder_pitch": -2.4 * a, f"{s}_elbow": -0.3 - 0.5 * a})
        return q
    return targets


def poses(*keys: tuple[float, dict[str, float]]):
    """Move smoothly through (time, joint targets), then start again. The last key must repeat the first."""
    def make(model: dict):
        names = {n for _, q in keys for n in q}

        def targets(t: float) -> dict[str, float]:
            t %= keys[-1][0]
            i = next(i for i in range(len(keys) - 1) if t <= keys[i + 1][0])
            (t0, a), (t1, b) = keys[i], keys[i + 1]
            u = ramp(t - t0, t1 - t0)
            return {n: a.get(n, 0.0) + u * (b.get(n, 0.0) - a.get(n, 0.0)) for n in names}
        return targets
    return make


def pick_and_place(left: dict, right: dict, up: dict, grip: dict):
    """Down on the left, close, across, down on the right, open, back. `up` holds the joints that lift."""
    return poses((0.0, left | up), (0.8, left), (1.1, left | grip), (1.9, left | up | grip), (3.1, right | up | grip),
                 (3.9, right | grip), (4.2, right), (5.0, right | up), (6.0, left | up))


def drive(model: dict):
    """Drive an S-curve: the two wheels swap which one is faster."""
    def targets(t: float) -> dict[str, float]:
        turn = 2.5 * math.sin(2 * math.pi * t / 6)
        return {"left_wheel_joint": (7 - turn) * ramp(t), "right_wheel_joint": (7 + turn) * ramp(t)}
    return targets


MOTIONS = {
    "arm": pick_and_place({"joint1": 0.7, "joint2": 0.75, "joint3": 1.25, "joint5": 1.14, "finger_left_joint": 0.02},
                          {"joint1": -0.7, "joint2": 0.75, "joint3": 1.25, "joint5": 1.14, "finger_left_joint": 0.02},
                          {"joint2": 0.35, "joint3": 1.2, "joint5": 1.59}, {"finger_left_joint": 0.004}),
    "servo_arm": pick_and_place({"base_yaw": 0.8, "shoulder": 0.65, "elbow": 1.35, "wrist_pitch": 0.9, "finger_left_joint": 0.009},
                                {"base_yaw": -0.8, "shoulder": 0.65, "elbow": 1.35, "wrist_pitch": 0.9, "finger_left_joint": 0.009},
                                {"shoulder": 0.2, "elbow": 1.3, "wrist_pitch": 1.2}, {"finger_left_joint": 0.001}),
    "scara": pick_and_place({"joint1": -1.1, "joint2": 1.2, "joint3": -0.17}, {"joint1": 0.2, "joint2": 0.9, "joint3": -0.17},
                            {"joint3": -0.02}, {}),
    "gantry": pick_and_place({"axis_x": -0.2, "axis_y": -0.16, "axis_z": -0.22}, {"axis_x": 0.2, "axis_y": 0.16, "axis_z": -0.22},
                             {"axis_z": -0.03}, {}),
    "diff_drive": drive, "quadruped": quadruped, "hexapod": hexapod, "humanoid": humanoid}


def simulate(kind: str, seconds: float = 6.0, fps: int = 30) -> dict:
    model = normalize(templates.make(kind))
    targets = MOTIONS[kind](model)
    with tempfile.TemporaryDirectory() as tmp:
        root = exporters.write_package(model, tmp, {"mjcf"})
        m = mujoco.MjModel.from_xml_path(str(next(Path(root).glob("mjcf/*.xml"))))
    d = mujoco.MjData(m)
    names = [j["name"] for j in model["joints"] if j["type"] != "fixed"]
    adr = {n: m.joint(n).qposadr[0] for n in names}
    first = targets(0.0)
    for n, v in first.items():
        d.qpos[adr[n]] = v
    floating = model["base"] == "floating"
    if floating:  # stand on the floor in the starting pose
        d.qpos[2] += 1.0
        mujoco.mj_forward(m, d)
        d.qpos[2] -= _lowest_point(m, d) - 0.001
    frames = []
    for f in range(int(seconds * fps) + 1):
        frames.append({"t": round(d.time, 4), "q": {n: round(float(d.qpos[a]), 5) for n, a in adr.items()},
                       "base": [round(float(v), 5) for v in d.qpos[:7]] if floating else None})
        while d.time < (f + 1) / fps - m.opt.timestep / 2:
            for n, v in targets(d.time).items():
                lo, hi = m.actuator(n + "_act").ctrlrange
                d.ctrl[m.actuator(n + "_act").id] = min(max(v, lo), hi) if hi > lo else v
            mujoco.mj_step(m, d)
    if not floating:
        return {"kind": kind, "fps": fps, "frames": frames}
    w, x, y, z = d.qpos[3:7]
    tilt = math.degrees(math.acos(min(max(1 - 2 * (x * x + y * y), -1), 1)))
    return {"kind": kind, "fps": fps, "frames": frames, "distance": float(d.qpos[0] - frames[0]["base"][0]),
            "sideways": float(d.qpos[1]), "tilt_deg": tilt}


def _lowest_point(m, d) -> float:
    low = math.inf
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE or not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        half = m.geom_aabb[g][3:]
        rot = d.geom_xmat[g].reshape(3, 3)
        centre = d.geom_xpos[g] + rot @ m.geom_aabb[g][:3]
        low = min(low, centre[2] - float(np.abs(rot[2]) @ half))
    return low


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("robot", choices=MOTIONS)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--out", help="save the motion as JSON")
    a = ap.parse_args()
    r = simulate(a.robot, a.seconds)
    if "distance" not in r:
        print(f"{a.robot}: simulated {a.seconds:g} s, {len(r['frames'])} frames")
    else:
        print(f"{a.robot}: moved {r['distance']:.2f} m forward and {r['sideways']:.2f} m sideways in {a.seconds:g} s, final tilt {r['tilt_deg']:.1f} deg")
    if a.out:
        Path(a.out).write_text(json.dumps(r), encoding="utf-8")


if __name__ == "__main__":
    main()
