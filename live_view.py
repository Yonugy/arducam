#!/usr/bin/env python3
"""
live_view.py - see what the camera sees, and measure from the same page.

  python live_view.py             on the kit, uses the real camera
  python live_view.py --simulate  on any computer, uses a made-up camera

Then open http://localhost:8000 in a browser on the same machine.

To open the page on a laptop while the program runs on the kit, connect with
  ssh -L 8000:localhost:8000 pi@<kit address>
and open http://localhost:8000 on the laptop.

The picture is the grey infrared picture of the depth sensor, not colour. It is
the exact view the measurement uses. Press Ctrl + C in the terminal to stop.
"""
import argparse
import json
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

import box_measure as bm

SCALE = 1.5                                  # picture size compared with 640 x 480
FLIPS = [None, 0, -1, 1]                     # normal, upside down, turned round, mirrored


class FakeCamera:
    """Stands in for the real camera so the page can be tried anywhere."""
    scenes = [(None, None, 0), ("box", (300, 200, 150), 20), ("cylinder", (150, 150, 200), 0),
              ("box", (200, 150, 100), 50), ("box", (90, 60, 40), 10)]

    def __init__(self):
        self.rng, self.clean = np.random.default_rng(0), []
        for shape, size, angle in self.scenes:
            d, _, self.lens = bm.simulate(shape, size, angle, frames=1, noise=0, depth_error=6)
            self.clean.append(d[0])
        self.scene = 0

    def read(self):
        time.sleep(1 / 7)
        flat, d = self.clean[0], self.clean[self.scene]
        paint = np.where(flat - d > 5, 0.85, 0.4)
        grey = paint * (850 / d) ** 2 * 900 + self.rng.normal(0, 12, d.shape)
        conf = np.full(d.shape, 120, np.float32)
        conf[self.rng.random(d.shape) < 0.005] = 0
        return (d + self.rng.normal(0, 4, d.shape)).astype(np.float32), conf, grey.astype(np.float32)

    def close(self):
        pass


class Live:
    def __init__(self, camera, folder):
        self.camera, self.folder = camera, folder
        self.frames, self.count = deque(maxlen=bm.FRAMES), 0
        self.new = threading.Condition()
        self.busy = threading.Lock()
        self.error, self.running, self.flip = "", True, 0
        self.found, self.note, self.fps, self.levels = None, "", 0.0, None
        self.setup, self.mask = bm.load_setup(folder)
        self.threads = [threading.Thread(target=t, daemon=True) for t in (self._grab, self._watch)]
        for t in self.threads:
            t.start()

    # ---- background work
    def _grab(self):
        last = time.time()
        try:
            while self.running:
                got = self.camera.read()
                now = time.time()
                self.fps = 0.9 * self.fps + 0.1 / max(now - last, 1e-3) if self.fps else 1 / max(now - last, 1e-3)
                last = now
                with self.new:
                    self.count += 1
                    self.frames.append((self.count, *got))
                    self.new.notify_all()
        except Exception as e:
            self.error = str(e) or repr(e)
            with self.new:
                self.new.notify_all()

    def _watch(self):
        """Keeps a quick, rough measurement going for the outline on the picture."""
        seen = 0
        while self.running:
            with self.new:
                self.new.wait_for(lambda: self.count > seen or self.error or not self.running, 2)
                recent, seen = list(self.frames)[-5:], self.count
            if self.error:
                return
            if (not recent or self.setup is None or self.busy.locked()
                    or self.setup["tilt_deg"] > bm.MAX_TILT):
                self.found = None
                time.sleep(0.05)
                continue
            try:
                r, _, corners, first = bm.do_measure(
                    np.stack([f[1] for f in recent]), np.stack([f[2] for f in recent]),
                    self.setup, self.mask, bm.load_json(os.path.join(self.folder, "calib.json")))
                self.found, self.note = (r, corners, first), " ".join(r["warnings"])
            except (bm.SurfaceLost, bm.NoReading) as e:
                self.found, self.note = None, str(e)
            except bm.Problem:
                self.found, self.note = None, "Nothing to measure yet. Place an object in the middle."
            except Exception as e:
                self.found, self.note = None, f"Could not measure this view ({e})."

    def fresh(self, n):
        """Waits for n frames taken after this moment, so nothing old is measured."""
        with self.new:
            goal = self.count + n + 1
            self.new.wait_for(lambda: self.count >= goal or self.error, 60)
            if self.error:
                raise bm.Problem("Camera problem: " + self.error)
            if self.count < goal:
                raise bm.Problem("The camera is too slow or stopped sending pictures.")
            got = list(self.frames)[-n:]
        return np.stack([f[1] for f in got]), np.stack([f[2] for f in got])

    # ---- buttons on the page
    def do(self, action, size):
        if action == "flip":
            self.flip = (self.flip + 1) % len(FLIPS)
            return {}
        if action == "swap" and isinstance(self.camera, FakeCamera):
            self.camera.scene = (self.camera.scene + 1) % len(self.camera.scenes)
            return {}
        if action == "forget":
            path = os.path.join(self.folder, "calib.json")
            if os.path.exists(path):
                os.remove(path)
            return dict(title="Calibration forgotten", lines=["Calibrate again before you trust the sizes."])
        if not self.busy.acquire(blocking=False):
            raise bm.Problem("Still working on the last button. Wait a moment.")
        try:
            if action == "setup":
                depth, conf = self.fresh(bm.FRAMES)
                self.setup, self.mask = bm.run_setup(depth, conf, self.camera.lens, self.folder)
                s = self.setup
                return dict(title="Surface learned",
                            lines=[f"Camera height: {s['camera_height_mm']:.0f} mm",
                                   f"Camera tilt: {s['tilt_deg']:.1f} degrees",
                                   f"Flatness seen: {s['flatness_mm']:.1f} mm"],
                            warnings=bm.setup_warnings(s))
            if self.setup is None:
                raise bm.Problem("Learn the empty surface first.")
            if self.setup["tilt_deg"] > bm.MAX_TILT:
                raise bm.Problem(bm.setup_problem(self.setup))
            if action == "calibrate":
                if not size:
                    raise bm.Problem("Type the real length, width and height first.")
                depth, conf = self.fresh(bm.FRAMES)
                r, calib = bm.run_calibrate(depth, conf, self.setup, self.mask, size, self.folder)
                return dict(title="Calibrated", warnings=r["warnings"],
                            lines=["Measured before correction: {length:.0f} x {width:.0f} x {height:.0f} mm".format(**r),
                                   f"Boxes used so far: {len(calib['samples'])}"])
            if action == "measure":
                depth, conf = self.fresh(bm.FRAMES)
                r = bm.run_measure(depth, conf, self.setup, self.mask, self.folder, size)
                lines = [f"Volume: {r['volume_l']:.2f} litres"]
                if not r["box_like"]:
                    lines.append("Not a box, so this is the size of the box around it.")
                if "error" in r:
                    lines.append("Error: length {:+.1f}, width {:+.1f}, height {:+.1f} mm. Added to results.csv.".format(*r["error"]))
                if not os.path.exists(os.path.join(self.folder, "calib.json")):
                    lines.append("Not calibrated yet, so expect a bigger error.")
                return dict(title="{length:.0f} x {width:.0f} x {height:.0f} mm".format(**r), lines=lines,
                            warnings=r["warnings"], picture=True)
            raise bm.Problem("Unknown button.")
        finally:
            self.busy.release()

    def state(self):
        f, calib = self.found, bm.load_json(os.path.join(self.folder, "calib.json"))
        return dict(error=self.error, fps=round(self.fps, 1), ready=self.setup is not None,
                    boxes=len(calib["samples"]) if calib else 0, note=self.note if self.setup else "",
                    fix=bm.setup_problem(self.setup) if self.setup else "",
                    size="{length:.0f} x {width:.0f} x {height:.0f} mm".format(**f[0]) if f else "",
                    simulated=isinstance(self.camera, FakeCamera))

    # ---- pictures
    def picture(self, view):
        with self.new:
            self.new.wait_for(lambda: self.frames or self.error, 5)
            if not self.frames:
                return None
            _, depth, conf, grey = self.frames[-1]
        bad = ~np.isfinite(depth) | (conf < bm.MIN_CONFIDENCE) | (depth < bm.NEAR_MIN * 0.75) | (depth > bm.NEAR_MAX * 1.1)
        setup = self.setup
        if view == "grey":
            g = np.sqrt(np.clip(np.nan_to_num(grey), 0, None))
            lo, hi = np.percentile(g[::4, ::4], [1, 99.5]) * np.array([0.5, 1.0])
            if self.levels:                       # change brightness slowly, so it does not flicker
                lo, hi = (0.85 * a + 0.15 * b for a, b in zip(self.levels, (lo, hi)))
            self.levels = (lo, hi)
            img = cv2.cvtColor((np.clip((g - lo) / max(hi - lo, 1e-3), 0, 1) * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
            img[bad] = (img[bad] * 0.4 + np.array([40, 40, 200]) * 0.6).astype(np.uint8)
        else:
            if setup and list(depth.shape) == setup["shape"]:
                up = bm.to_points(depth, setup["lens"], setup["radial"]) @ np.array(setup["normal"]) + setup["offset"]
                level = np.clip(np.nan_to_num(up) / bm.MAX_OBJECT, 0, 1)
            else:
                level = 1 - np.clip((np.nan_to_num(depth) - bm.NEAR_MIN) / (bm.NEAR_MAX - bm.NEAR_MIN), 0, 1)
            img = cv2.applyColorMap((level * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
            img[bad] = (60, 60, 60)
        h, w = depth.shape
        code = FLIPS[self.flip]
        if code is not None:
            img = cv2.flip(img, code)
        img = cv2.resize(img, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_LINEAR)

        def place(p):
            x, y = p
            if code in (1, -1):
                x = w - 1 - x
            if code in (0, -1):
                y = h - 1 - y
            return np.array([(x + .5) * SCALE, (y + .5) * SCALE])

        def text(s, p, size=0.8):
            (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, size, 2)
            q = (int(np.clip(p[0] - tw / 2, 5, img.shape[1] - tw - 5)), int(np.clip(p[1] + th / 2, th + 5, img.shape[0] - 8)))
            cv2.putText(img, s, q, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(img, s, q, cv2.FONT_HERSHEY_SIMPLEX, size, (255, 255, 255), 2, cv2.LINE_AA)

        found = self.found
        if found:
            r, corners, first = found
            c = np.array([place(p) for p in corners])
            cv2.polylines(img, [c.round().astype(np.int32)], True, (90, 230, 90), 3, cv2.LINE_AA)
            mid = c.mean(0)
            a, b = (r["length"], r["width"]) if first else (r["width"], r["length"])
            for i, size in ((0, a), (1, b)):
                e = (c[i] + c[i + 1]) / 2
                away = (e - mid) / max(1.0, np.linalg.norm(e - mid))
                text(f"{size:.0f}", e + away * np.array([38, 24]))
            text(f"H {r['height']:.0f}", mid)
        else:
            m = np.array([img.shape[1] / 2, img.shape[0] / 2])
            for d in (np.array([18, 0]), np.array([0, 18])):
                cv2.line(img, tuple(int(v) for v in m - d), tuple(int(v) for v in m + d), (90, 230, 90), 2, cv2.LINE_AA)
            patch = np.where(bad, np.nan, depth)[h // 2 - 8:h // 2 + 8, w // 2 - 8:w // 2 + 8]
            if np.isfinite(patch).any():
                text(f"{np.nanmedian(patch):.0f} mm away", m + (0, 42))
        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 82])[1].tobytes()


PAGE = """<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>B0548 live view</title><style>
:root{--bg:#f4f5f3;--card:#fff;--ink:#1c211e;--soft:#5d6660;--line:#d6dad6;--go:#1f6b45;--goink:#fff;--warn:#8a4b00;--bad:#a52a22}
@media(prefers-color-scheme:dark){:root{--bg:#141715;--card:#1d211f;--ink:#e8ece9;--soft:#9da7a1;--line:#343b37;--go:#5fc48f;--goink:#0d1a13;--warn:#eab464;--bad:#f08a80}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.45 system-ui,sans-serif}
main{max-width:1240px;margin:auto;padding:16px}h1{font-size:1.1rem;margin:0}
header{display:flex;flex-wrap:wrap;gap:4px 16px;align-items:baseline;margin-bottom:12px}#top{color:var(--soft)}
.views{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,420px),1fr));gap:12px}
figure{margin:0}figure img{display:block;width:100%;aspect-ratio:4/3;background:#222;border-radius:6px}
figcaption{color:var(--soft);font-size:.875rem;margin-top:4px}
#now{min-height:1.5em;margin:12px 0;font-size:1.1rem;font-weight:600}#now.warn{font-weight:400;font-size:1rem;color:var(--warn)}
#now.bad{color:var(--bad)}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:end}.row+.row{margin-top:12px}
button{font:inherit;min-height:44px;padding:0 16px;border-radius:6px;border:1px solid var(--line);background:var(--card);color:var(--ink);cursor:pointer}
button.go{background:var(--go);border-color:var(--go);color:var(--goink);font-weight:600}button:disabled{opacity:.5;cursor:default}
button:focus-visible,input:focus-visible{outline:3px solid var(--go);outline-offset:2px}
label{font-size:.875rem;color:var(--soft)}input{display:block;font:inherit;width:6.5rem;height:44px;padding:0 10px;border-radius:6px;border:1px solid var(--line);background:var(--card);color:var(--ink)}
#out{margin-top:16px;padding:16px;background:var(--card);border:1px solid var(--line);border-radius:6px;display:flex;flex-wrap:wrap;gap:16px}
#out[hidden]{display:none}#out h2{margin:0 0 4px;font-size:1.4rem}#out p{margin:0}#out .w{color:var(--warn)}#out img{width:min(100%,320px);border-radius:4px}#say{flex:1 1 280px}
</style></head><body><main>
<header><h1>B0548 live view</h1><span id="top">Connecting</span></header>
<div class="views">
<figure><img id="grey" alt="Live grey picture from the depth camera"><figcaption>What the camera sees. Red areas cannot be measured.</figcaption></figure>
<figure><img id="depth" alt="Live height picture"><figcaption id="cap"></figcaption></figure></div>
<p id="now" role="status"></p>
<div class="row"><button data-a="setup">1. Learn empty surface</button><button data-a="calibrate">2. Calibrate</button>
<button class="go" data-a="measure">3. Measure</button><button data-a="flip">Flip picture</button><button data-a="forget">Forget calibration</button>
<button data-a="swap" id="swap" hidden>Swap simulated object</button></div>
<div class="row"><label>Real length (mm)<input id="l" type="number" min="1" inputmode="decimal"></label>
<label>Real width (mm)<input id="w" type="number" min="1" inputmode="decimal"></label>
<label>Real height (mm)<input id="h" type="number" min="1" inputmode="decimal"></label>
<label style="flex:1 1 260px;align-self:center">Needed for Calibrate. Optional for Measure, where it logs the error to results.csv.</label></div>
<section id="out" aria-live="polite" hidden><div id="say"></div><img id="pic" alt="Picture of the last measurement" hidden></section>
</main><script>
const $=i=>document.getElementById(i);let busy=false;
function loop(id){const im=$(id),next=t=>setTimeout(()=>{im.src='/'+id+'.jpg?'+Date.now()},t);im.onload=()=>next(110);im.onerror=()=>next(1500);next(0)}
loop('grey');loop('depth');
async function tick(){try{const s=await(await fetch('/state')).json(),n=$('now');
$('swap').hidden=!s.simulated;
$('top').textContent=(s.simulated?'Simulated camera, ':'')+s.fps+' frames per second, '+(s.boxes?'calibrated with '+s.boxes+(s.boxes>1?' boxes':' box'):'not calibrated');
$('cap').textContent=s.ready?'Height above the surface. Yellow is 300 mm, dark purple is the surface.':'Distance. Yellow is near, dark purple is far.';
n.className='';if(s.error){n.className='bad';n.textContent='Camera problem: '+s.error}
else if(busy)n.textContent='Working, keep everything still';
else if(!s.ready){n.className='warn';n.textContent='Clear the surface, then press Learn empty surface.'}
else if(s.fix){n.className='bad';n.textContent=s.fix}
else if(s.size)n.textContent='Rough size now: '+s.size+(s.note?'. Check: '+s.note:'');else{n.className='warn';n.textContent=s.note}
}catch(e){$('now').className='bad';$('now').textContent='Lost contact with the program. Is it still running?'}setTimeout(tick,500)}tick();
function show(r){const d=$('say');d.replaceChildren();const add=(t,x,c)=>{const e=document.createElement(t);e.textContent=x;if(c)e.className=c;d.append(e)};
add('h2',r.title);(r.lines||[]).forEach(x=>add('p',x));(r.warnings||[]).forEach(x=>add('p','Check: '+x,'w'));
$('pic').hidden=!r.picture;if(r.picture)$('pic').src='/result.png?'+Date.now();$('out').hidden=false}
document.querySelectorAll('button').forEach(b=>b.onclick=async()=>{const a=b.dataset.a,v=['l','w','h'].map(i=>parseFloat($(i).value)),some=v.some(x=>x>0),all=v.every(x=>x>0);
if((a=='calibrate'||a=='measure')&&some&&!all)return show({title:'Size not complete',lines:['Fill in all three numbers, or clear them.']});
const slow=['setup','calibrate','measure'].includes(a);if(slow){busy=true;document.querySelectorAll('button').forEach(x=>x.disabled=true)}
try{const r=await(await fetch('/do',{method:'POST',headers:{'X-Live-View':'1'},body:JSON.stringify({action:a,size:all?v:null})})).json();if(r.title)show(r)}
catch(e){show({title:'No answer',lines:['The program did not reply. Check the terminal.']})}
busy=false;document.querySelectorAll('button').forEach(x=>x.disabled=false)});
</script></body></html>"""


def make_handler(live, local_only):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def send(self, body, kind, code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            # Stops other web pages in the same browser from reaching this program.
            host = self.headers.get("Host", "").rsplit(":", 1)[0]
            return not local_only or host in ("localhost", "127.0.0.1")

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if not self.allowed():
                    return self.send(b"Open this page as http://localhost", "text/plain", 403)
                if path == "/":
                    return self.send(PAGE.encode(), "text/html; charset=utf-8")
                if path == "/state":
                    return self.send(json.dumps(live.state()).encode(), "application/json")
                if path in ("/grey.jpg", "/depth.jpg"):
                    img = live.picture(path[1:-4])
                    if img:
                        return self.send(img, "image/jpeg")
                if path == "/result.png" and os.path.exists(os.path.join(live.folder, "result.png")):
                    with open(os.path.join(live.folder, "result.png"), "rb") as fh:
                        return self.send(fh.read(), "image/png")
                self.send(b"Not here", "text/plain", 404)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def do_POST(self):
            body = self.rfile.read(min(int(self.headers.get("Content-Length") or 0), 2000))
            if not self.allowed() or self.headers.get("X-Live-View") != "1" or self.path != "/do":
                return self.send(b"Not allowed", "text/plain", 403)
            try:
                data = json.loads(body)
                size = data.get("size")
                if size is not None:
                    size = [float(v) for v in size]
                    if len(size) != 3 or not all(0 < v < 2000 for v in size):
                        raise bm.Problem("The size must be three numbers in mm.")
                out = live.do(data.get("action"), size)
            except bm.Problem as e:
                out = dict(title="Could not do that", lines=[str(e)])
            except Exception as e:
                out = dict(title="Something went wrong", lines=[repr(e)])
            try:
                self.send(json.dumps(out).encode(), "application/json")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
    return Handler


def main():
    ap = argparse.ArgumentParser(description="Live view and measuring page for the Arducam B0548.")
    ap.add_argument("--simulate", action="store_true", help="made-up camera, works on any computer")
    ap.add_argument("--device", type=int, default=0, help="camera number")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1",
                    help="0.0.0.0 lets everyone on the network open the page, with no password")
    ap.add_argument("--folder", default=None, help="where to keep the files")
    args = ap.parse_args()
    folder = args.folder or ("simulated" if args.simulate else ".")
    os.makedirs(folder, exist_ok=True)

    print("Starting the camera ...", flush=True)
    camera = FakeCamera() if args.simulate else bm.Camera(args.device)
    live = None
    try:
        live = Live(camera, folder)
        local = args.host in ("127.0.0.1", "localhost")
        try:
            server = ThreadingHTTPServer((args.host, args.port), make_handler(live, local))
        except OSError as e:
            raise bm.Problem(f"Port {args.port} is not free ({e}). Try --port 8001")
        server.daemon_threads = True
        print(f"Live view is ready. Open http://localhost:{args.port} in a browser.")
        if not local:
            print("Warning: anyone on this network can open the page and see the camera.")
        print("Press Ctrl + C to stop.", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("\nStopped.")
        server.server_close()
    finally:
        if live:
            live.running = False
            live.threads[0].join(5)
        camera.close()


if __name__ == "__main__":
    try:
        main()
    except bm.Problem as e:
        sys.exit(f"\n{e}")
