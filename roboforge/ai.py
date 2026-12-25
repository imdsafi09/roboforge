"""Photo / text -> robot model, using Claude (vision + reasoning) with an offline fallback."""
from __future__ import annotations

import base64
import functools
import json
import math
import re
from typing import Any, Iterator

from . import config
from . import templates
from .parts import OPS_DOC, catalog_public
from .spec import MATERIALS, SENSOR_TYPES, normalize, validate

MODEL_ID = "claude-opus-5-5"

_SPEC_DOC = """MODEL FORMAT (JSON, SI units: metres, kilograms, radians)
{
  "name": "snake_case_name",
  "description": "one sentence",
  "base": "fixed" (arms, grippers, gantries bolted down) | "floating" (mobile, legged, aerial),
  "links": [ {"name": "base_link", "material": "<material key>",
              "parts": [ {"id": "unique_id", "type": "<catalog type>", "params": {...},
                          "origin": {"xyz": [x,y,z], "rpy": [roll,pitch,yaw]},
                          "material": optional override, "collision": "auto"|"primitive"|"box"|"mesh"|"none",
                          "mass": optional kg override (use for purchased parts with known weight),
                          "friction": optional (e.g. 0.02 for casters, 1.2 for rubber feet),
                          "label": optional human name, "ops": optional list of CAD operations} ] } ],
  "joints": [ {"name": "...", "type": "revolute"|"continuous"|"prismatic"|"fixed",
               "parent": "<link>", "child": "<link>",
               "origin": {"xyz": [...], "rpy": [...]},     # child frame pose in the parent link frame at q=0
               "axis": [x,y,z],                             # in the child/joint frame
               "limits": {"lower": rad|m, "upper": rad|m, "effort": N·m|N, "velocity": rad/s|m/s},
               "dynamics": {"damping": 0.05, "friction": 0.0},
               "actuator": {"kind": "position"|"velocity"|"motor"} or null (passive / mimic),
               "mimic": null | {"joint": "<other joint>", "multiplier": 1.0, "offset": 0.0}} ],
  "sensors": [ {"name": "...", "type": one of SENSOR_TYPES, "link": "<link>", "origin": {...},
                "params": {"width":640,"height":480,"hfov":1.5,"samples":360,"range":12,"rate":30}} ]
}
FRAME RULES (URDF semantics):
* Each link has its own frame. A child link's frame coincides with its parent joint frame at q=0.
* Part origins are expressed in their link frame. Joint origins are expressed in the parent link frame.
* Z is up in the world. For mobile robots +X is forward. Cameras and lidars look along their +X.
* Exactly one root link; every other link has exactly one parent joint (a tree, no loops).
* Build the zero pose as the natural rest pose (arm straight up or as drawn; legged robot standing).
"""

_GUIDE = """DESIGN GUIDANCE
* Be an expert mechanical/robotics engineer. Produce a model a real team could build and simulate.
* Use realistic dimensions, materials and masses. Use catalog purchased parts (servo, stepper, actuator_module,
  bldc_outrunner, bearing, lidar, camera, battery_pack, pcb) where a real robot would use them.
* Every moving joint needs a motor or actuator part placed at the joint, and an effort limit that can carry the
  load with ~2x margin (estimate gravity torque = mass x 9.81 x lever arm of everything outboard).
* Rotational catalog parts have their axis along local +Z; rotate with rpy (e.g. [1.5708,0,0] lays +Z onto -Y,
  [0,1.5708,0] lays +Z onto +X). Read each part's description for where its origin sits.
* Parts within a link may overlap slightly to look connected. Set collision "none" on small cosmetic parts
  (fasteners, cables, internal electronics) and on parts fully inside another part.
* Wheels: continuous joints with "velocity" actuators. Grippers: prismatic fingers with the second finger mimicking
  the first. Propellers: continuous joints, velocity actuators, collision "none".
* Legged robots: floating base; feet as spheres or foot_pad with friction ~1.0; the zero pose must stand on z=0
  (lowest foot point touches the ground plane after the exporter lifts the robot).
* Give links and joints meaningful snake_case names. Add sensors the real robot would have (imu, cameras, lidar).
* Aim for good visual fidelity: typically 10-150 parts. Use ops (fillet, holes, cut) for professional detail.
* Never invent part types or params outside the catalog. Unknown params are ignored.
"""


def _catalog_text() -> str:
    lines = []
    for e in catalog_public():
        ps = ", ".join(f'{p["name"]}={json.dumps(p["default"])}' + (f' ({"|".join(p["options"])})' if p.get("options") else "")
                       for p in e["params"])
        lines.append(f'- {e["type"]} [{e["category"]}]: {e["description"]} params: {ps}')
    return "PART CATALOG (lengths in metres)\n" + "\n".join(lines)


@functools.lru_cache(maxsize=1)
def system_prompt() -> str:
    """Deterministic (cache-friendly) system prompt."""
    mats = ", ".join(f"{k} ({v['density']} kg/m3)" for k, v in MATERIALS.items())
    example = templates.pan_tilt()
    for l in example["links"]:
        for p in l["parts"]:
            if p.get("material") is None:
                p.pop("material", None)
    return "\n\n".join([
        "You are RoboForge, the design engine of a professional robot CAD tool. You turn photos, sketches and "
        "descriptions of robots or robot parts into complete, simulation-ready parametric models.",
        _SPEC_DOC,
        "SENSOR_TYPES: " + ", ".join(SENSOR_TYPES),
        "MATERIALS: " + mats,
        _catalog_text(),
        OPS_DOC,
        _GUIDE,
        "EXAMPLE (a small pan-tilt head):\n" + json.dumps(example, separators=(",", ":")),
        "OUTPUT: first a short design note (3-8 bullet lines: what you identified, key dimensions and assumptions), "
        "then ONE fenced ```json block containing the complete model. Nothing after the JSON block.",
    ])


def _image_block(data_url_or_b64: str, media_type: str | None = None) -> dict:
    m = re.match(r"data:(image/[a-zA-Z+]+);base64,(.*)", data_url_or_b64, re.S)
    if m:
        media_type, data = m.group(1), m.group(2)
    else:
        data = data_url_or_b64
    media_type = media_type or "image/png"
    if media_type == "image/jpg":
        media_type = "image/jpeg"
    return {"type": "image", "source": {"type": "base64", "media_type": media_type, "data": data}}


def extract_json(text: str) -> dict:
    blocks = re.findall(r"```(?:json)?\s*(\{.*?\})\s*```", text, re.S)
    cand = blocks[-1] if blocks else text[text.find("{"): text.rfind("}") + 1]
    return json.loads(cand)


def _notes(text: str) -> str:
    i = text.find("```")
    return text[:i].strip() if i >= 0 else ""


def _user_content(prompt: str, images: list[str], current: dict | None) -> list[dict]:
    content: list[dict] = [_image_block(img) for img in images or []]
    if current is not None:
        content.append({"type": "text", "text": "CURRENT MODEL:\n```json\n" + json.dumps(current, separators=(",", ":")) + "\n```"})
        content.append({"type": "text", "text": "Modify the current model as follows and return the COMPLETE updated model "
                        "(keep ids of unchanged parts):\n" + (prompt or "Improve the design.")})
    else:
        lead = "Create a complete robot model"
        if images:
            lead += (" from the attached image(s). Identify the robot type, count its joints and parts, estimate real-world "
                     "dimensions from visual cues (standard parts, people, tables) and reproduce its geometry as closely as the catalog allows")
        content.append({"type": "text", "text": lead + ".\n" + (f"Requirements: {prompt}" if prompt else "")})
    return content


def _stream(client, system: str, messages: list[dict], effort: str) -> Iterator[dict]:
    """Yield progress events and finally {'type':'message','text':...}."""
    import anthropic
    kwargs = dict(model=MODEL_ID, max_tokens=64000, system=[{"type": "text", "text": system, "cache_control": {"type": "ephemeral"}}],
                  messages=messages, thinking={"type": "adaptive", "display": "summarized"}, output_config={"effort": effort})
    try:
        ctx = client.beta.messages.stream(betas=["server-side-fallback-2026-07-01"], fallbacks="default", **kwargs)
    except TypeError:
        ctx = client.messages.stream(**kwargs)
    chars = 0
    with ctx as stream:
        for event in stream:
            et = getattr(event, "type", "")
            if et == "thinking":
                yield {"type": "thinking", "text": getattr(event, "thinking", "")}
            elif et == "text":
                chars += len(getattr(event, "text", ""))
                if chars % 400 < len(getattr(event, "text", "")):
                    yield {"type": "progress", "chars": chars}
        msg = stream.get_final_message()
    if msg.stop_reason == "refusal":
        raise RuntimeError("Claude declined this request.")
    if msg.stop_reason == "max_tokens":
        raise RuntimeError("The model was too large to finish in one response. Try a simpler robot or split it into parts.")
    text = "".join(b.text for b in msg.content if getattr(b, "type", "") == "text")
    yield {"type": "message", "text": text, "usage": {"input": msg.usage.input_tokens, "output": msg.usage.output_tokens}}


def generate(prompt: str = "", images: list[str] | None = None, current: dict | None = None,
             effort: str = "high") -> Iterator[dict]:
    """Event stream: status/thinking/progress ... then done {model, notes, issues} or error."""
    try:
        import anthropic
        client = anthropic.Anthropic(**config.client_kwargs())
    except Exception as exc:
        yield {"type": "error", "message": f"Claude SDK unavailable ({exc}). Using the offline generator instead.", "offline": True}
        yield from offline(prompt, current, images)
        return
    system = system_prompt()
    messages = [{"role": "user", "content": _user_content(prompt, images or [], current)}]
    yield {"type": "status", "message": "Analysing " + ("image" if images else "request") + " and designing the robot…"}
    try:
        text = ""
        for ev in _stream(client, system, messages, effort):
            if ev["type"] == "message":
                text = ev["text"]
            else:
                yield ev
        notes = _notes(text)
        model, issues = _parse_and_check(text)
        errors = [i for i in issues if i["level"] == "error"]
        if errors:
            yield {"type": "status", "message": f"Fixing {len(errors)} problem(s) in the generated model…"}
            messages += [{"role": "assistant", "content": text},
                         {"role": "user", "content": "The model has these validation errors. Return the complete corrected model "
                          "as one ```json block:\n" + "\n".join(f'- {e["where"]}: {e["message"]}' for e in errors)}]
            for ev in _stream(client, system, messages, "medium"):
                if ev["type"] == "message":
                    text = ev["text"]
                else:
                    yield ev
            model, issues = _parse_and_check(text)
        yield {"type": "done", "model": model, "notes": notes, "issues": issues, "source": "claude"}
    except Exception as exc:
        msg = str(exc)
        name = exc.__class__.__name__
        if name in ("AuthenticationError", "PermissionDeniedError") or "credentials" in msg.lower() or "api_key" in msg.lower():
            msg = ("No working Claude credentials. In a terminal run `roboforge set-key` (API key) "
                   "or `ant auth login` (Claude Console sign-in), then restart RoboForge. Falling back to the offline generator.")
            yield {"type": "error", "message": msg, "offline": True}
            yield from offline(prompt, current, images)
            return
        yield {"type": "error", "message": f"{name}: {msg}"}


def _parse_and_check(text: str) -> tuple[dict, list[dict]]:
    try:
        raw = extract_json(text)
    except Exception as exc:
        raise RuntimeError(f"Could not read the model JSON from the response ({exc}).")
    model = normalize(raw)
    return model, validate(model)


# ----------------------------------------------------------------- offline

_NUM = r"(\d+(?:\.\d+)?)\s*(mm|cm|m|meters?|metres?|in|inch(?:es)?|\")?"


def _len(text: str, keys: list[str], default: float) -> float:
    for k in keys:
        m = re.search(_NUM + r"\s*" + k, text) or re.search(k + r"[^\d,.;]{0,20}?" + _NUM, text)
        if m:
            v = float(m.group(1))
            unit = (m.group(2) or "").lower()
            if unit.startswith("mm"):
                v /= 1000
            elif unit.startswith("cm"):
                v /= 100
            elif unit in ("in", "inch", "inches", '"'):
                v *= 0.0254
            elif unit == "" and v > 5:
                v /= 1000 if v > 50 else 100
            return v
    return default


def parse_description(text: str) -> tuple[str, dict]:
    t = (text or "").lower()
    dof_m = re.search(r"(\d+)\s*-?\s*(?:dof|axis|axes|degrees? of freedom)", t)
    dof = int(dof_m.group(1)) if dof_m else None
    kg = re.search(r"(\d+(?:\.\d+)?)\s*kg", t)
    if any(w in t for w in ("drone", "quadcopter", "quadrotor", "uav", "multirotor")):
        return "quadcopter", {"arm_span": _len(t, ["span", "size", "wheelbase", "frame"], 0.45), "prop_diameter": _len(t, ["prop", "propeller"], 0.254)}
    if any(w in t for w in ("humanoid", "biped", "android")):
        return "humanoid", {"height": _len(t, ["tall", "height"], 1.2)}
    if any(w in t for w in ("quadruped", "robot dog", "dog", "four-legged", "four legged", "spot")):
        return "quadruped", {"body_length": _len(t, ["body", "long", "length"], 0.5), "leg_length": _len(t, ["leg"], 0.4)}
    if any(w in t for w in ("hexapod", "six-legged", "six legged", "spider")):
        return "hexapod", {"radius": _len(t, ["radius", "body"], 0.15), "leg_length": _len(t, ["leg"], 0.25)}
    if any(w in t for w in ("mecanum", "omni", "holonomic")):
        return "mecanum", {"length": _len(t, ["long", "length"], 0.45), "width": _len(t, ["wide", "width"], 0.38), "wheel_radius": _len(t, ["wheel radius", "wheel"], 0.05)}
    if any(w in t for w in ("track", "tank", "crawler", "tread")):
        return "tracked_rover", {"length": _len(t, ["long", "length"], 0.6), "width": _len(t, ["wide", "width"], 0.45)}
    if any(w in t for w in ("mobile", "rover", "differential", "diff drive", "wheeled", "turtlebot", "agv", "amr", "car")):
        return "diff_drive", {"length": _len(t, ["long", "length"], 0.35), "width": _len(t, ["wide", "width"], 0.3),
                              "wheel_radius": _len(t, ["wheel radius", "wheel"], 0.05), "lidar": "no lidar" not in t, "camera": "no camera" not in t}
    if "scara" in t:
        return "scara", {"reach": _len(t, ["reach"], 0.5), "stroke": _len(t, ["stroke"], 0.2)}
    if any(w in t for w in ("gantry", "cartesian", "cnc", "3d printer", "xyz")):
        return "gantry", {"size": [_len(t, ["x"], 0.6), _len(t, ["y"], 0.5), _len(t, ["z"], 0.3)]}
    if any(w in t for w in ("pan-tilt", "pan tilt", "gimbal")):
        return "pan_tilt", {}
    if "gripper" in t and "arm" not in t:
        return "gripper", {"stroke": _len(t, ["stroke", "opening"], 0.06)}
    reach = _len(t, ["reach", "long", "length"], 0.8)
    if any(w in t for w in ("servo", "desktop", "hobby", "small arm", "mini")) or reach < 0.4:
        return "servo_arm", {"dof": min(dof or 5, 6), "reach": min(reach, 0.4), "gripper": "no gripper" not in t}
    return "arm", {"dof": dof or 6, "reach": reach, "payload": float(kg.group(1)) if kg else 2.0, "gripper": "no gripper" not in t}


def offline(prompt: str, current: dict | None = None, images: list[str] | None = None) -> Iterator[dict]:
    if current is not None:
        yield {"type": "error", "message": "Editing an existing model needs Claude. Run `roboforge set-key` or `ant auth login`, then restart."}
        return
    if images:
        # the offline parser only reads text: never pretend a photo was used
        if not (prompt or "").strip():
            yield {"type": "error", "message": "Reading photos needs Claude. Run `roboforge set-key` or `ant auth login` and restart, or describe the robot in words."}
            return
        yield {"type": "status", "message": "Offline: the photo is ignored, only your text is used."}
    kind, params = parse_description(prompt)
    yield {"type": "status", "message": f"Offline generator: building a {templates.TEMPLATES[kind]['label']} template…"}
    name = re.sub(r"[^a-z0-9]+", "_", (prompt or kind).lower())[:32].strip("_") or kind
    model = templates.make(kind, name=name, **params)
    notes = f"Offline template '{kind}' with " + ", ".join(f"{k}={v}" for k, v in params.items())
    yield {"type": "done", "model": model, "notes": notes, "issues": validate(model), "source": "offline"}
