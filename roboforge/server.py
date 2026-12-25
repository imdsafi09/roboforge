"""FastAPI backend for the RoboForge Studio web editor."""
from __future__ import annotations

import base64
import json
import tempfile
import threading
from pathlib import Path
from typing import Any

import numpy as np
from fastapi import Body, FastAPI, HTTPException
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from . import __version__, ai, config, exporters, sim, templates
from .geometry import build_part, collision_shapes, model_summary
from .parts import catalog_public, defaults_for
from .spec import MATERIALS, SENSOR_TYPES, SpecError, normalize, validate

WEB = Path(__file__).parent / "web"
app = FastAPI(title="RoboForge Studio", version=__version__)
app.mount("/static", StaticFiles(directory=WEB), name="static")


@app.middleware("http")
async def _no_cache_ui(request, call_next):
    """Always revalidate the editor's own files so updates show up without a hard refresh."""
    resp = await call_next(request)
    if request.url.path == "/" or request.url.path.startswith("/static/"):
        resp.headers["Cache-Control"] = "no-cache"
    return resp

_ai_state: dict[str, Any] = {"checked": False, "available": None, "detail": ""}


def _check_ai() -> None:
    try:
        import anthropic
        client = anthropic.Anthropic(**config.client_kwargs())
        client.models.retrieve(ai.MODEL_ID)
        _ai_state.update(available=True, detail=f"Claude ({ai.MODEL_ID}) connected")
    except Exception as exc:  # no credentials, offline, etc.
        _ai_state.update(available=False, detail=f"{exc.__class__.__name__}: {str(exc)[:200]}")
    _ai_state["checked"] = True


threading.Thread(target=_check_ai, daemon=True).start()


def _model(payload: dict) -> dict:
    try:
        return normalize(payload.get("model", payload))
    except SpecError as exc:
        raise HTTPException(400, str(exc))


def _b64(a: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


@app.get("/", response_class=HTMLResponse)
def index() -> str:
    html = (WEB / "index.html").read_text(encoding="utf-8")
    # cache-bust the editor assets with their modification times
    for name in ("app.js", "style.css"):
        v = int((WEB / name).stat().st_mtime)
        html = html.replace(f"/static/{name}", f"/static/{name}?v={v}")
    return html


@app.get("/api/catalog")
def catalog() -> dict:
    return {"version": __version__, "parts": catalog_public(), "materials": MATERIALS, "sensor_types": list(SENSOR_TYPES),
            "templates": {k: {"label": v["label"], "params": v["params"]} for k, v in templates.TEMPLATES.items()},
            "defaults": {e["type"]: defaults_for(e["type"]) for e in catalog_public()}}


@app.get("/favicon.ico", include_in_schema=False)
def favicon() -> FileResponse:
    return FileResponse(WEB / "icon.ico", media_type="image/x-icon")


@app.get("/api/status")
def status() -> dict:
    return {"version": __version__, "ai": _ai_state}


@app.post("/api/status/recheck")
def recheck() -> dict:
    _check_ai()
    return {"ai": _ai_state}


@app.post("/api/build")
def build(payload: dict = Body(...)) -> dict:
    """Normalize + validate a model and return meshes for parts the client does not have yet."""
    model = _model(payload)
    have = set(payload.get("have") or [])
    issues = validate(model)
    meshes: dict[str, Any] = {}
    part_keys: dict[str, str] = {}
    part_warn: list[dict] = []
    for link in model["links"]:
        for p in link["parts"]:
            try:
                geo = build_part(p)
            except Exception as exc:
                issues.append({"level": "error", "where": f'{link["name"]}/{p["id"]}', "message": f"Geometry failed: {exc}"})
                continue
            part_keys[p["id"]] = geo["key"]
            for w in geo["warnings"]:
                part_warn.append({"level": "warning", "where": f'{link["name"]}/{p["id"]}', "message": w})
            if geo["key"] not in have and geo["key"] not in meshes:
                meshes[geo["key"]] = {"v": _b64(geo["vertices"].astype(np.float32)), "i": _b64(geo["triangles"].astype(np.uint32)),
                                      "bbox": geo["bbox"]}
    issues += part_warn
    summary = None
    collisions: dict[str, Any] = {}
    if not any(i["level"] == "error" for i in issues):
        try:
            summary = model_summary(model)
            collisions = {l["name"]: collision_shapes(l) for l in model["links"]}
        except Exception as exc:
            issues.append({"level": "error", "where": "model", "message": f"Mass properties failed: {exc}"})
    return {"model": model, "issues": issues, "meshes": meshes, "part_keys": part_keys, "summary": summary,
            "collisions": collisions}


@app.post("/api/template")
def template(payload: dict = Body(...)) -> dict:
    kind = payload.get("kind")
    if kind not in templates.TEMPLATES:
        raise HTTPException(404, f"unknown template {kind}")
    return {"model": templates.make(kind, **(payload.get("params") or {}))}


@app.post("/api/ai/generate")
def ai_generate(payload: dict = Body(...)) -> StreamingResponse:
    prompt = payload.get("prompt") or ""
    images = payload.get("images") or []
    current = payload.get("current")
    effort = payload.get("effort") or "high"
    offline_only = bool(payload.get("offline"))

    def events():
        gen = ai.offline(prompt, current, images) if offline_only else ai.generate(prompt, images, current, effort)
        try:
            for ev in gen:
                yield "data: " + json.dumps(ev) + "\n\n"
        except Exception as exc:
            yield "data: " + json.dumps({"type": "error", "message": f"{exc.__class__.__name__}: {exc}"}) + "\n\n"

    return StreamingResponse(events(), media_type="text/event-stream", headers={"Cache-Control": "no-cache"})


@app.post("/api/check")
def check(payload: dict = Body(...)) -> dict:
    return sim.check(_model(payload))


@app.post("/api/simulate")
def simulate(payload: dict = Body(...)) -> dict:
    model = _model(payload)
    return sim.simulate(model, duration=float(payload.get("duration", 4.0)), mode=payload.get("mode", "hold"),
                        fps=int(payload.get("fps", 30)), q0=payload.get("q") or {})


@app.post("/api/workspace")
def workspace(payload: dict = Body(...)) -> dict:
    return sim.workspace(_model(payload), samples=int(payload.get("samples", 2500)))


@app.post("/api/size_actuators")
def size_actuators(payload: dict = Body(...)) -> dict:
    model = _model(payload)
    if model["base"] != "fixed":
        raise HTTPException(400, "Automatic sizing works for fixed-base robots (arms, gantries). Size mobile/legged robots from the physics check.")
    return {"model": templates.size_actuators(model, payload=float(payload.get("payload", 0.0)), safety=float(payload.get("safety", 2.0)))}


@app.post("/api/export/text/{fmt}")
def export_text(fmt: str, payload: dict = Body(...)) -> Response:
    model = _model(payload)
    pkg = f'{model["name"]}_description'
    if fmt == "urdf":
        txt = exporters.to_urdf(model, lambda k, p: f"package://{pkg}/meshes/{'visual' if k == 'visual' else 'collision'}/{p}.stl")
    elif fmt == "sdf":
        txt = exporters.to_sdf(model, lambda k, p: f"meshes/{'visual' if k == 'visual' else 'collision'}/{p}.stl")
    elif fmt == "mjcf":
        txt = exporters.to_mjcf(model)
    elif fmt == "json":
        txt = json.dumps(model, indent=2)
    else:
        raise HTTPException(404, "format must be urdf, sdf, mjcf or json")
    return Response(txt, media_type="text/plain")


@app.post("/api/export/package")
def export_package(payload: dict = Body(...)) -> FileResponse:
    model = _model(payload)
    errors = [i for i in validate(model) if i["level"] == "error"]
    if errors:
        raise HTTPException(400, "Fix model errors before exporting: " + "; ".join(e["message"] for e in errors[:5]))
    formats = set(payload.get("formats") or ["urdf", "sdf", "mjcf", "step", "glb", "stl"])
    out = Path(tempfile.mkdtemp(prefix="roboforge_export_"))
    root = exporters.write_package(model, out, formats)
    z = exporters.zip_dir(root)
    return FileResponse(z, filename=z.name, media_type="application/zip")


@app.post("/api/export/file/{fmt}")
def export_file(fmt: str, payload: dict = Body(...)) -> FileResponse:
    model = _model(payload)
    out = Path(tempfile.mkdtemp(prefix="roboforge_file_"))
    if fmt == "step":
        path = out / f'{model["name"]}.step'
        exporters.to_step(model, str(path))
        mt = "application/step"
    elif fmt == "glb":
        path = out / f'{model["name"]}.glb'
        exporters.to_glb(model, str(path), payload.get("q"))
        mt = "model/gltf-binary"
    elif fmt == "stl":
        path = out / f'{model["name"]}.stl'
        exporters.to_stl_assembly(model, str(path))
        mt = "model/stl"
    else:
        raise HTTPException(404, "format must be step, glb or stl")
    return FileResponse(path, filename=path.name, media_type=mt)


@app.post("/api/part/step")
def part_step(payload: dict = Body(...)) -> FileResponse:
    """Export one part as a STEP file in millimetres (for machining / printing)."""
    import cadquery as cq
    part = payload.get("part") or {}
    geo = build_part({"type": part.get("type", "box"), "params": part.get("params") or {}, "ops": part.get("ops") or []})
    out = Path(tempfile.mkdtemp(prefix="roboforge_part_")) / f'{part.get("id", "part")}.step'
    cq.exporters.export(cq.Workplane().add(geo["shape"]), str(out))
    return FileResponse(out, filename=out.name, media_type="application/step")


def _port_state(host: str, port: int) -> str:
    """'free', 'roboforge' (an editor is already serving there) or 'busy' (something else)."""
    import socket
    import urllib.request
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.bind((host, port))
        return "free"
    except OSError:
        pass
    probe = "127.0.0.1" if host in ("0.0.0.0", "") else host
    try:
        with urllib.request.urlopen(f"http://{probe}:{port}/api/status", timeout=2) as r:
            data = json.loads(r.read())
        return "roboforge" if isinstance(data, dict) and "ai" in data and "version" in data else "busy"
    except Exception:
        return "busy"


def run(host: str = "127.0.0.1", port: int = 8765, open_browser: bool = True) -> None:
    """Start the editor. If one is already running, just open it; if the port is taken, use the next free one."""
    import uvicorn
    import webbrowser
    browse = "127.0.0.1" if host in ("0.0.0.0", "") else host
    for p in range(port, port + 20):
        state = _port_state(host, p)
        if state == "roboforge":
            print(f"RoboForge Studio is already running at http://{browse}:{p}")
            if open_browser:
                webbrowser.open(f"http://{browse}:{p}")
            return
        if state == "free":
            port = p
            break
    else:
        raise SystemExit(f"No free port between {port} and {port + 19}; pass --port")
    url = f"http://{browse}:{port}"
    print(f"RoboForge Studio {__version__} at {url}  (close this window or press Ctrl+C to stop)")
    if open_browser:
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()
    uvicorn.run(app, host=host, port=port, log_level="warning")
