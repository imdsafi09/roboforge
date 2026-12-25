"""Every file the editor page loads must be there: a missing one gives a blank 3D view, not an error."""
import json
import re
from pathlib import Path

import roboforge

WEB = Path(roboforge.__file__).parent / "web"


def local(url):
    assert url.startswith("/static/"), f"{url} is not bundled with the app"
    return WEB / url[len("/static/"):]


def test_everything_the_page_loads_is_bundled():
    html = (WEB / "index.html").read_text(encoding="utf-8")
    imports = json.loads(re.search(r'<script type="importmap">(.*?)</script>', html, re.S).group(1))["imports"]
    urls = re.findall(r'<(?:script|link)[^>]+(?:src|href)="([^"]+)"', html)
    assert any("app.js" in u for u in urls)
    files = {local(u) for u in urls}
    for name in re.findall(r'^import .*? from "([^"]+)"', (WEB / "app.js").read_text(encoding="utf-8"), re.M):
        key = max((k for k in imports if name == k or (k.endswith("/") and name.startswith(k))), key=len)
        files.add(local(imports[key] + name[len(key):]))
    assert len(files) >= 6
    for f in files:
        assert f.is_file() and f.stat().st_size > 100, f"missing: {f}"


def test_server_serves_the_viewer():
    from fastapi.testclient import TestClient
    from roboforge.server import app
    r = TestClient(app).get("/static/vendor/three/build/three.module.js")
    assert r.status_code == 200 and "WebGLRenderer" in r.text
