"""Build dist/awesim.html: the whole game in one file to share.

Inlines the kite data, the physics, the game and three.js (vendor/, as data:
URL modules in the import map), so the file runs by double-click from disk,
offline, in any current browser, and can be hosted as a single static page.

    python build_single.py
"""
import base64
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
WEB = HERE / "web"
THREE = HERE / "vendor" / "three-0.170.0"
OUT = HERE / "dist" / "awesim.html"


def inline_js(path: Path) -> str:
    # a literal "</script" would end the inline element
    return path.read_text(encoding="utf-8").replace("</script", "<\\/script")


def data_url(path: Path) -> str:
    return "data:text/javascript;base64," + base64.b64encode(path.read_bytes()).decode("ascii")


def main() -> None:
    html = (WEB / "index.html").read_text(encoding="utf-8")

    def sub(pattern: str, repl: str) -> None:
        nonlocal html
        html, n = re.subn(pattern, lambda _m: repl, html, flags=re.S)
        if n != 1:
            raise SystemExit(f"index.html: expected one match for {pattern!r}, got {n}")

    for k in ("v3", "ap2", "megawes"):            # the kites' data (web/kites/)
        sub(f'<script src="kites/{k}.js"></script>', f"<script>\n{inline_js(WEB / 'kites' / (k + '.js'))}\n</script>")
    sub(r'<script src="physics.js"></script>', f"<script>\n{inline_js(WEB / 'physics.js')}\n</script>")
    sub(r'<script src="autopilot.js"></script>', f"<script>\n{inline_js(WEB / 'autopilot.js')}\n</script>")
    importmap = ('<script type="importmap">\n{ "imports": {\n'
                 f'    "three": "{data_url(THREE / "three.module.js")}",\n'
                 f'    "three/addons/controls/OrbitControls.js": "{data_url(THREE / "OrbitControls.js")}"\n'
                 '} }\n</script>')
    sub(r'<script type="importmap">.*?</script>', importmap)
    sub(r'<script type="module" src="game.js"></script>', f'<script type="module">\n{inline_js(WEB / "game.js")}\n</script>')
    html = html.replace("<head>", "<head>\n<!-- AWESim, single-file build (build_single.py). AWESim: MIT licence, (c) 2026 Oriol Cayon, Delft University of Technology (LICENSE). three.js r170: MIT licence, (c) three.js authors. -->", 1)

    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(html, encoding="utf-8")
    print(f"wrote {OUT} ({OUT.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
