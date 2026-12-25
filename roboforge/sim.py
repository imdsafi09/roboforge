"""Physics checks and simulation playback with MuJoCo."""
from __future__ import annotations

import math
import tempfile
from pathlib import Path
from typing import Any

import numpy as np

from .exporters import to_mjcf
from .geometry import build_part, write_stl
from .spec import forward_kinematics, tree


def _load(model: dict):
    import mujoco
    tmp = Path(tempfile.mkdtemp(prefix="roboforge_sim_"))
    (tmp / "meshes").mkdir()
    for link in model["links"]:
        for p in link["parts"]:
            geo = build_part(p)
            write_stl(tmp / "meshes" / f'{p["id"]}.stl', geo["vertices"], geo["triangles"])
    xml = to_mjcf(model, meshdir="meshes")
    path = tmp / "model.xml"
    path.write_text(xml, encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    return mujoco, m, d


def _moving_joints(model: dict) -> list[dict]:
    return [j for j in model["joints"] if j["type"] != "fixed"]


def check(model: dict, samples: int = 200, seed: int = 0) -> dict[str, Any]:
    """Run static and dynamic checks. Returns a report the UI can show."""
    report: dict[str, Any] = {"ok": True, "items": [], "torques": [], "collisions": []}

    def item(level, title, detail=""):
        report["items"].append({"level": level, "title": title, "detail": detail})
        if level == "error":
            report["ok"] = False

    try:
        mujoco, m, d = _load(model)
    except Exception as exc:
        item("error", "MuJoCo could not load the model", str(exc))
        return report
    item("ok", "Model compiles in MuJoCo", f"{m.nbody - 1} bodies, {m.njnt} joints, {m.nu} actuators, {m.ngeom} geoms")
    total_mass = float(sum(m.body_mass))
    report["total_mass"] = total_mass

    joints = [j for j in _moving_joints(model) if not j.get("mimic")]
    rng = np.random.default_rng(seed)
    floating = model["base"] == "floating"

    # ---- static holding torque over random poses (fixed base) or at rest pose (floating: per-leg view is not meaningful)
    worst = {j["name"]: 0.0 for j in joints}
    if not floating and joints:
        # pure gravity load: random poses may intersect the floor or the robot itself, so ignore contacts
        saved_flags = m.opt.disableflags
        m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        for k in range(samples):
            mujoco.mj_resetData(m, d)
            for j in _moving_joints(model):
                jid = m.joint(j["name"]).id
                adr = m.jnt_qposadr[jid]
                if k == 0:
                    v = 0.0
                elif j["type"] == "continuous":
                    v = rng.uniform(-math.pi, math.pi)
                else:
                    v = rng.uniform(j["limits"]["lower"], j["limits"]["upper"])
                d.qpos[adr] = v
            # enforce mimic equalities approximately
            for j in model["joints"]:
                if j.get("mimic"):
                    src = m.jnt_qposadr[m.joint(j["mimic"]["joint"]).id]
                    d.qpos[m.jnt_qposadr[m.joint(j["name"]).id]] = d.qpos[src] * j["mimic"]["multiplier"] + j["mimic"]["offset"]
            d.qvel[:] = 0
            d.qacc[:] = 0
            mujoco.mj_inverse(m, d)
            for j in joints:
                dof = m.jnt_dofadr[m.joint(j["name"]).id]
                worst[j["name"]] = max(worst[j["name"]], abs(float(d.qfrc_inverse[dof])))
        m.opt.disableflags = saved_flags
        for j in joints:
            eff = j["limits"]["effort"]
            need = worst[j["name"]]
            ratio = need / eff if eff > 0 else float("inf")
            report["torques"].append({"joint": j["name"], "required": need, "rated": eff, "ratio": ratio,
                                      "unit": "N" if j["type"] == "prismatic" else "N·m"})
        over = [t for t in report["torques"] if t["ratio"] > 1.0]
        tight = [t for t in report["torques"] if 0.7 < t["ratio"] <= 1.0]
        if over:
            item("error", f"{len(over)} joint(s) cannot hold the arm against gravity",
                 ", ".join(f'{t["joint"]} needs {t["required"]:.2f} {t["unit"]} > rated {t["rated"]:.2f}' for t in over))
        elif tight:
            item("warning", f"{len(tight)} joint(s) use over 70% of rated torque just to hold position",
                 ", ".join(f'{t["joint"]} {t["ratio"] * 100:.0f}%' for t in tight))
        else:
            item("ok", "All joints can hold any pose against gravity", f"worst case over {samples} random poses")

    # ---- self collision at the rest pose
    mujoco.mj_resetData(m, d)
    mujoco.mj_forward(m, d)
    floor_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    pairs = set()
    for c in d.contact[: d.ncon]:
        if floor_id in (c.geom1, c.geom2):
            continue
        if c.dist < -1e-4:
            b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
            pairs.add((min(b1, b2), max(b1, b2), round(float(-c.dist) * 1000, 2)))
    report["collisions"] = [{"a": a, "b": b, "depth_mm": dep} for a, b, dep in sorted(pairs)]
    if pairs:
        item("warning", f"{len(pairs)} self-collision pair(s) at the zero pose",
             "; ".join(f"{a} ↔ {b} ({dep} mm)" for a, b, dep in sorted(pairs)[:8]) +
             ". Adjust geometry, set collision to 'none' on cosmetic parts, or accept if intended.")
    else:
        item("ok", "No self-collisions at the zero pose")

    # ---- dynamic stability: hold zero pose for 3 s
    traj = simulate(model, duration=3.0, mode="hold", fps=20, _loaded=(mujoco, m, d))
    report["stability"] = traj.get("stats", {})
    st = traj.get("stats", {})
    if traj.get("error"):
        item("error", "Simulation diverged", traj["error"])
    else:
        if floating:
            if st.get("tilt_deg", 0) > 30:
                item("warning", "Robot tips over when standing still", f'final tilt {st["tilt_deg"]:.0f}°, height {st.get("final_height", 0):.3f} m')
            else:
                item("ok", "Robot stays upright for 3 s", f'tilt {st.get("tilt_deg", 0):.1f}°, base drift {st.get("drift", 0) * 1000:.0f} mm')
        if st.get("max_tracking_error", 0) > 0.2:
            item("warning", "Joints sag noticeably under load", f'max tracking error {math.degrees(st["max_tracking_error"]):.1f}° '
                 '(increase effort/kp or lighten distal links)')
        elif joints:
            item("ok", "Position control holds the pose", f'max tracking error {math.degrees(st.get("max_tracking_error", 0)):.2f}°')
    # mass sanity
    light = [b for b in range(1, m.nbody) if m.body_mass[b] < 1e-3]
    if light:
        item("warning", f"{len(light)} link(s) lighter than 1 g", "Very light links make simulators unstable.")
    return report


def simulate(model: dict, duration: float = 4.0, mode: str = "hold", fps: int = 30,
             q0: dict[str, float] | None = None, _loaded=None) -> dict[str, Any]:
    """Run MuJoCo and return frames {t, q{joint: value}, base [x y z qw qx qy qz]} for playback."""
    try:
        mujoco, m, d = _loaded or _load(model)
    except Exception as exc:
        return {"error": f"MuJoCo could not load the model: {exc}", "frames": []}
    mujoco.mj_resetData(m, d)
    q0 = q0 or {}
    mov = _moving_joints(model)
    adr = {j["name"]: m.jnt_qposadr[m.joint(j["name"]).id] for j in mov}
    act = {}
    for j in mov:
        try:
            act[j["name"]] = m.actuator(j["name"] + "_act").id
        except KeyError:
            pass
    for name, a in adr.items():
        d.qpos[a] = float(q0.get(name, 0.0))
    mujoco.mj_forward(m, d)
    floating = model["base"] == "floating"
    root_q = m.jnt_qposadr[0] if floating and m.njnt and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE else None
    start_pos = d.qpos[root_q:root_q + 3].copy() if root_q is not None else None
    frames = []
    steps_per_frame = max(int(round(1.0 / (fps * m.opt.timestep))), 1)
    nframes = int(duration * fps)
    max_err = 0.0
    phase = {j["name"]: i * 0.7 for i, j in enumerate(mov)}
    for f in range(nframes + 1):
        t = d.time
        for j in mov:
            if j["name"] not in act:
                continue
            a = act[j["name"]]
            kind = j["actuator"]["kind"] if j.get("actuator") else "position"
            base = float(q0.get(j["name"], 0.0))
            if mode == "sweep":
                if kind == "position" and j["type"] != "continuous":
                    lo, hi = j["limits"]["lower"], j["limits"]["upper"]
                    mid, amp = (lo + hi) / 2, (hi - lo) / 2 * 0.8
                    target = mid + amp * math.sin(2 * math.pi * 0.25 * t + phase[j["name"]])
                elif kind == "velocity" or j["type"] == "continuous":
                    target = j["limits"]["velocity"] * 0.5
                else:
                    target = 0.0
            else:
                target = 0.0 if kind in ("velocity", "motor") else base
            lo, hi = m.actuator_ctrlrange[a]
            if m.actuator_ctrllimited[a]:
                target = min(max(target, lo), hi)
            d.ctrl[a] = target
        rec = {"t": round(float(t), 4), "q": {n: round(float(d.qpos[a]), 5) for n, a in adr.items()}}
        if root_q is not None:
            rec["base"] = [round(float(v), 5) for v in d.qpos[root_q:root_q + 7]]
        frames.append(rec)
        if mode == "hold":
            for j in mov:
                if j.get("actuator") and j["actuator"]["kind"] == "position" and not j.get("mimic") and j["type"] != "continuous":
                    max_err = max(max_err, abs(float(d.qpos[adr[j["name"]]]) - float(q0.get(j["name"], 0.0))))
        if f == nframes:
            break
        for _ in range(steps_per_frame):
            mujoco.mj_step(m, d)
        if not np.all(np.isfinite(d.qpos)):
            return {"error": f"simulation became unstable at t={d.time:.2f}s", "frames": frames}
    stats: dict[str, float] = {"max_tracking_error": max_err}
    if root_q is not None:
        pos = d.qpos[root_q:root_q + 3]
        w, x, y, z = d.qpos[root_q + 3:root_q + 7]
        up_z = 1 - 2 * (x * x + y * y)
        stats.update({"tilt_deg": math.degrees(math.acos(max(-1, min(1, up_z)))),
                      "final_height": float(pos[2]), "drift": float(np.linalg.norm(pos[:2] - start_pos[:2]))})
    return {"frames": frames, "fps": fps, "stats": stats, "floating": floating}


def workspace(model: dict, samples: int = 3000, seed: int = 1) -> dict[str, Any]:
    """Sample reachable positions of every leaf link (end effectors)."""
    t = tree(model)
    leaves = [l["name"] for l in model["links"] if not t["children"].get(l["name"])]
    mov = [j for j in model["joints"] if j["type"] != "fixed" and not j.get("mimic")]
    if not mov:
        return {"points": {}, "leaves": leaves}
    rng = np.random.default_rng(seed)
    # pick the tip as the far end of the leaf link geometry along its own z/x
    pts: dict[str, list] = {n: [] for n in leaves}
    for _ in range(samples):
        q = {}
        for j in mov:
            lo, hi = (-math.pi, math.pi) if j["type"] == "continuous" else (j["limits"]["lower"], j["limits"]["upper"])
            q[j["name"]] = rng.uniform(lo, hi)
        for j in model["joints"]:
            if j.get("mimic"):
                q[j["name"]] = q.get(j["mimic"]["joint"], 0) * j["mimic"]["multiplier"] + j["mimic"]["offset"]
        P = forward_kinematics(model, q)
        for n in leaves:
            pts[n].append(P[n][:3, 3].round(4).tolist())
    out = {}
    root_pose = np.zeros(3)
    for n, arr in pts.items():
        A = np.array(arr)
        reach = float(np.linalg.norm(A - root_pose, axis=1).max())
        out[n] = {"points": arr, "max_reach": reach, "bbox": [A.min(0).tolist(), A.max(0).tolist()]}
    return {"points": out, "leaves": leaves}
