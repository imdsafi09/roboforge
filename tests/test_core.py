"""Core checks: CAD mass properties vs analytic values, exporters, physics, templates."""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from roboforge import exporters, sim, templates
from roboforge.geometry import build_part, link_inertial
from roboforge.parts import CATALOG, defaults_for
from roboforge.spec import forward_kinematics, normalize, validate


def one_link(part, material="steel"):
    return normalize({"name": "t", "links": [{"name": "base", "material": material, "parts": [part]}]})


def test_box_mass_and_inertia_match_analytic():
    a, b, c = 0.2, 0.1, 0.05
    m = one_link({"type": "box", "params": {"size": [a, b, c]}, "origin": {"xyz": [0.1, 0, 0]}})
    inert = link_inertial(m, m["links"][0])
    mass = 7850 * a * b * c
    assert inert["mass"] == pytest.approx(mass, rel=1e-6)
    assert inert["com"] == pytest.approx([0.1, 0, 0], abs=1e-9)
    ixx, iyy, izz = mass / 12 * (b * b + c * c), mass / 12 * (a * a + c * c), mass / 12 * (a * a + b * b)
    assert inert["inertia"][:3] == pytest.approx([ixx, iyy, izz], rel=1e-6)
    assert inert["inertia"][3:] == pytest.approx([0, 0, 0], abs=1e-12)


def test_cylinder_inertia():
    r, h = 0.03, 0.2
    m = one_link({"type": "cylinder", "params": {"radius": r, "length": h}}, "aluminum_6061")
    inert = link_inertial(m, m["links"][0])
    mass = 2700 * math.pi * r * r * h
    assert inert["mass"] == pytest.approx(mass, rel=1e-4)
    assert inert["inertia"][2] == pytest.approx(mass * r * r / 2, rel=1e-3)
    assert inert["inertia"][0] == pytest.approx(mass * (3 * r * r + h * h) / 12, rel=1e-3)


def test_product_of_inertia_sign_matches_urdf_convention():
    # Two point-like boxes on the +x+y / -x-y diagonal -> Ixy = -sum(m x y) < 0
    p = {"type": "box", "params": {"size": [0.01, 0.01, 0.01]}}
    m = normalize({"name": "t", "links": [{"name": "base", "material": "steel", "parts": [
        dict(p, id="a", origin={"xyz": [0.1, 0.1, 0]}), dict(p, id="b", origin={"xyz": [-0.1, -0.1, 0]})]}]})
    ixy = link_inertial(m, m["links"][0])["inertia"][3]
    mass = 7850 * 1e-6
    assert ixy == pytest.approx(-2 * mass * 0.01, rel=1e-3)


@pytest.mark.parametrize("ptype", sorted(CATALOG))
def test_every_catalog_part_builds_a_solid(ptype):
    geo = build_part({"type": ptype, "params": defaults_for(ptype)})
    assert geo["volume"] > 0
    assert len(geo["triangles"]) > 0


@pytest.mark.parametrize("kind", sorted(templates.TEMPLATES))
def test_templates_are_valid_and_export(kind, tmp_path):
    m = templates.make(kind)
    errors = [i for i in validate(m) if i["level"] == "error"]
    assert not errors, errors
    urdf = exporters.to_urdf(m, lambda k, p: f"meshes/{p}.stl")
    ET.fromstring(urdf)
    ET.fromstring(exporters.to_sdf(m, lambda k, p: f"meshes/{p}.stl"))
    ET.fromstring(exporters.to_mjcf(m))


@pytest.mark.parametrize("kind", ["arm", "diff_drive", "quadruped", "quadcopter", "servo_arm"])
def test_templates_load_and_simulate_in_mujoco(kind):
    m = templates.make(kind)
    rep = sim.check(m, samples=40)
    assert any(i["title"].startswith("Model compiles") for i in rep["items"]), rep
    out = sim.simulate(m, duration=0.5, mode="sweep", fps=20)
    assert not out.get("error"), out.get("error")
    assert len(out["frames"]) == 11


def test_sized_arm_can_hold_itself():
    m = templates.make("arm", reach=0.7, payload=1.0)
    rep = sim.check(m, samples=60)
    assert all(t["ratio"] <= 1.0 for t in rep["torques"]), rep["torques"]


def test_mjcf_matches_our_forward_kinematics():
    import mujoco
    m = templates.make("arm", dof=6, gripper=False)
    _, mm, d = sim._load(m)
    q = {"joint1": 0.4, "joint2": -0.7, "joint3": 1.1, "joint4": 0.3, "joint5": -0.5, "joint6": 0.9}
    for n, v in q.items():
        d.qpos[mm.jnt_qposadr[mm.joint(n).id]] = v
    mujoco.mj_kinematics(mm, d)
    P = forward_kinematics(m, q)
    for link in ("forearm_link", "flange_link"):
        assert d.xpos[mm.body(link).id] == pytest.approx(P[link][:3, 3], abs=1e-6)


def test_package_writer(tmp_path):
    m = templates.make("pan_tilt")
    root = exporters.write_package(m, tmp_path, {"urdf", "sdf", "mjcf", "stl"})
    assert (root / "urdf" / "pan_tilt_camera.urdf").exists()
    assert (root / "gazebo" / "pan_tilt_camera" / "model.sdf").exists()
    assert (root / "mjcf" / "pan_tilt_camera.xml").exists()
    assert list((root / "meshes" / "visual").glob("*.stl"))


def test_validate_catches_loops_and_orphans():
    m = normalize({"name": "bad", "links": [{"name": "a"}, {"name": "b"}, {"name": "c"}],
                   "joints": [{"name": "j1", "parent": "a", "child": "b"}, {"name": "j2", "parent": "c", "child": "b"}]})
    msgs = " ".join(i["message"] for i in validate(m))
    assert "2 parent joints" in msgs


def test_offline_parser():
    from roboforge.ai import parse_description
    assert parse_description("a 4 dof desktop servo arm")[0] == "servo_arm"
    assert parse_description("quadruped robot dog 60 cm body")[1]["body_length"] == pytest.approx(0.6)
    k, p = parse_description("6-axis arm with 1.2 m reach and 5 kg payload")
    assert k == "arm" and p["reach"] == pytest.approx(1.2) and p["payload"] == 5 and p["dof"] == 6
