"""Command line: roboforge serve | template | generate | export | check."""
from __future__ import annotations

import argparse
import base64
import json
import mimetypes
import sys
from pathlib import Path


def _load(path: str) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):  # Windows code pages cannot print every character
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(prog="roboforge", description="RoboForge Studio: AI robot CAD with simulation export")
    from . import __version__
    ap.add_argument("--version", action="version", version=f"roboforge {__version__}")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("serve", help="start the web editor")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8765)
    s.add_argument("--no-browser", action="store_true")

    t = sub.add_parser("template", help="generate a robot from a built-in template")
    t.add_argument("kind")
    t.add_argument("-o", "--out", required=True)
    t.add_argument("--param", action="append", default=[], help="key=value (value parsed as JSON)")

    g = sub.add_parser("generate", help="photo/description -> model (Claude, falls back offline)")
    g.add_argument("prompt", nargs="?", default="")
    g.add_argument("--image", action="append", default=[])
    g.add_argument("--edit", help="existing model JSON to modify")
    g.add_argument("--offline", action="store_true")
    g.add_argument("-o", "--out", required=True)

    e = sub.add_parser("export", help="write a ROS 2 package with URDF/SDF/MJCF/STEP")
    e.add_argument("model")
    e.add_argument("-o", "--out", default=".")
    e.add_argument("--zip", action="store_true")
    e.add_argument("--formats", default="urdf,sdf,mjcf,step,glb,stl")

    c = sub.add_parser("check", help="validate and run the MuJoCo physics check")
    c.add_argument("model")

    k = sub.add_parser("set-key", help="store a Claude API key for the AI features (asks for it, input hidden)")
    k.add_argument("--clear", action="store_true", help="remove the stored key")

    a = ap.parse_args(argv)
    if a.cmd == "set-key":
        import getpass
        from . import config
        cfg = config.load()
        if a.clear:
            cfg.pop("anthropic_api_key", None)
            print("Removed the stored key from", config.save(cfg))
            return 0
        key = getpass.getpass("Paste your Claude API key (input hidden): ").strip()
        if not key:
            print("No key entered; nothing changed.")
            return 1
        cfg["anthropic_api_key"] = key
        print("Saved to", config.save(cfg), "- restart RoboForge Studio to use it.")
        return 0
    if a.cmd == "serve":
        from .server import run
        run(a.host, a.port, not a.no_browser)
        return 0
    if a.cmd == "template":
        from .templates import TEMPLATES, make
        if a.kind not in TEMPLATES:
            print("templates:", ", ".join(TEMPLATES), file=sys.stderr)
            return 2
        params = {}
        for kv in a.param:
            k, v = kv.split("=", 1)
            try:
                params[k] = json.loads(v)
            except json.JSONDecodeError:
                params[k] = v
        Path(a.out).write_text(json.dumps(make(a.kind, **params), indent=2), encoding="utf-8")
        print(f"wrote {a.out}")
        return 0
    if a.cmd == "generate":
        from . import ai
        imgs = []
        for p in a.image:
            mt = mimetypes.guess_type(p)[0] or "image/png"
            imgs.append(f"data:{mt};base64," + base64.b64encode(Path(p).read_bytes()).decode())
        current = _load(a.edit) if a.edit else None
        gen = ai.offline(a.prompt, current, imgs) if a.offline else ai.generate(a.prompt, imgs, current)
        for ev in gen:
            if ev["type"] in ("status", "error"):
                print(f'[{ev["type"]}] {ev["message"]}', file=sys.stderr)
            elif ev["type"] == "done":
                Path(a.out).write_text(json.dumps(ev["model"], indent=2), encoding="utf-8")
                if ev.get("notes"):
                    print(ev["notes"])
                for i in ev["issues"]:
                    print(f'  {i["level"]}: {i["where"]}: {i["message"]}')
                print(f"wrote {a.out}")
                return 0
        return 1
    if a.cmd == "export":
        from .exporters import write_package, zip_dir
        from .spec import normalize, validate
        model = normalize(_load(a.model))
        errs = [i for i in validate(model) if i["level"] == "error"]
        for i in errs:
            print(f'error: {i["where"]}: {i["message"]}', file=sys.stderr)
        if errs:
            return 1
        root = write_package(model, a.out, set(a.formats.split(",")))
        print(f"wrote {root}")
        if a.zip:
            print(f"wrote {zip_dir(root)}")
        return 0
    if a.cmd == "check":
        from .sim import check
        from .spec import normalize, validate
        model = normalize(_load(a.model))
        for i in validate(model):
            print(f'{i["level"]}: {i["where"]}: {i["message"]}')
        rep = check(model)
        for it in rep["items"]:
            print(f'[{it["level"]}] {it["title"]}' + (f' - {it["detail"]}' if it["detail"] else ""))
        for t_ in rep["torques"]:
            print(f'  {t_["joint"]:<24} need {t_["required"]:8.3f}  rated {t_["rated"]:8.3f}  ({t_["ratio"] * 100:5.1f}%)')
        return 0 if rep["ok"] else 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
