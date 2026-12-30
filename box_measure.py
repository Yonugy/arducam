#!/usr/bin/env python3
"""
box_measure.py - proof of concept: measure one object with the Arducam B0548.

The camera looks down at a flat, matte surface. The program finds the
surface, finds whatever stands on it, then prints length, width, height, volume.
Built for objects up to 300 mm on each side. It uses the depth sensor only.

To see what the camera sees, use live_view.py instead. It can do all the steps below.

ORDER TO RUN
  python3 box_measure.py demo                          no camera needed, simulated
  python3 box_measure.py setup                         surface must be EMPTY
  python3 box_measure.py calibrate --size 200 150 100  a box you measured by ruler
  python3 box_measure.py measure                       any object
  python3 box_measure.py measure --truth 200 150 100   also logs the error to CSV

FILES IT WRITES (next to where you run it)
  setup.json / setup_mask.npy   where the surface is
  calib.json                    correction learned from your known boxes
  result.png                    picture of the last measurement
  last_capture.npz              raw data of the last capture
  results.csv                   log of every --truth measurement

IF PYTHON CANNOT OPEN THE CAMERA
  Save frames with Arducam's own point cloud demo (press r in its preview window;
  it writes depth_640_480_f32_*.raw), then add: --raw <folder with those files>
"""
import argparse
import csv
import glob
import json
import os
import re
import sys
import time

import cv2
import numpy as np

# ---- settings you may want to change -------------------------------------
FRAMES = 30            # frames combined per measurement (about 4 to 5 s at 7 fps)
MIN_CONFIDENCE = 30    # same default as Arducam's example
MAX_TILT = 50.0        # degrees from straight down, more than this cannot see the top well
MIN_HEIGHT = 10.0      # mm, anything lower than this counts as surface
MAX_OBJECT = 300.0     # mm, size this proof of concept is meant for
NEAR_MIN, NEAR_MAX = 200.0, 1250.0   # mm, near mode limits from Arducam
FOV_H = 64.0           # degrees, only used if the camera gives no lens values
CELL = 3.0             # mm, grid used for the footprint
# ---------------------------------------------------------------------------


class Problem(Exception):
    """Something the user can fix. Shown as plain text."""


class SurfaceLost(Problem):
    """The learned surface is no longer where it was, so no size can be trusted."""


class NoReading(Problem):
    """Something is in view but the camera gets no distance from it."""


# ======================= getting depth frames ==============================
def default_lens(w, h):
    f = w / (2 * np.tan(np.radians(FOV_H / 2)))
    return [float(f), float(f), w / 2.0, h / 2.0]


class Camera:
    """The B0548 depth sensor. read() gives depth (mm), confidence and a grey picture."""

    def __init__(self, device=0):
        if not sys.platform.startswith("linux"):
            raise Problem("The camera is wired to the Pi inside the kit, so run this on the kit, "
                          "not on this computer.\nOnly the demo and simulate options work here.")
        try:
            import ArducamDepthCamera as ac
        except ImportError as e:
            raise Problem(f"Cannot load Arducam's Python package ({e}).\n"
                          "Install it in a virtual environment:\n"
                          "  python3 -m pip install -r requirements.txt")
        self.ac, self.started, self.lens = ac, False, None
        self.cam = cam = ac.ArducamCamera()
        ret = cam.open(ac.Connection.CSI, device)
        if ret != 0:
            raise Problem(f"Camera did not open (code {ret}). Close other camera programs, "
                          "or try --device 1, 2 ...")
        try:
            if cam.getCameraInfo().device_type == ac.DeviceType.VGA:
                # Near mode: single frequency, 0.2 to 1.25 m. Must be set before start.
                if cam.setControl(ac.Control.MODE, int(ac.TofWorkMode.SINGLE_FREQ)) != 0:
                    print("Warning: could not switch to near mode.")
            else:
                print("Warning: this does not look like the VGA depth sensor of the B0548.")
                cam.setControl(ac.Control.RANGE, 2000)
            ret = cam.start(ac.FrameType.DEPTH)
            if ret != 0:
                raise Problem(f"Camera did not start (code {ret}).")
            self.started = True
            for _ in range(5):                       # the first frames are not steady yet
                self.read()
        except BaseException:
            self.close()
            raise

    def read(self):
        ac = self.ac
        for _ in range(10):
            frame = self.cam.requestFrame(2000)
            if frame is not None and isinstance(frame, ac.DepthData):
                break
        else:
            raise Problem("The camera opened but is not sending depth frames.")
        depth = np.array(frame.depth_data, np.float32, copy=True)
        conf = np.array(frame.confidence_data, np.float32, copy=True)
        try:
            grey = np.array(frame.amplitude_data, np.float32, copy=True)
            if grey.shape != depth.shape:
                grey = conf
        except Exception:                            # not every sensor sends this picture
            grey = conf
        self.cam.releaseFrame(frame)
        if self.lens is None:
            self.lens = self._read_lens(*depth.shape)
        return depth, conf, grey

    def _read_lens(self, h, w):
        c = self.ac.Control
        lens = [self.cam.getControl(k) / 100.0 for k in (
            c.INTRINSIC_FX, c.INTRINSIC_FY, c.INTRINSIC_CX, c.INTRINSIC_CY)]
        if (0.4 * w < lens[0] < 2 * w and 0.4 * w < lens[1] < 2 * w
                and 0.3 * w < lens[2] < 0.7 * w and 0.3 * h < lens[3] < 0.7 * h):
            return lens
        print(f"Warning: lens values from the camera look wrong {lens}. "
              "Using values worked out from the 64 degree view instead.")
        return default_lens(w, h)

    def close(self):
        if self.started:
            self.cam.stop()
            self.started = False
        self.cam.close()


def frames_from_camera(count, device):
    cam = Camera(device)
    try:
        got = [cam.read() for _ in range(count)]
        return np.stack([g[0] for g in got]), np.stack([g[1] for g in got]), cam.lens
    finally:
        cam.close()


def frames_from_raw(folder):
    depth = []
    for path in sorted(glob.glob(os.path.join(folder, "depth_*_f32_*.raw"))):
        m = re.search(r"depth_(\d+)_(\d+)_f32_", os.path.basename(path))
        if m:
            w, h = int(m.group(1)), int(m.group(2))
            data = np.fromfile(path, np.float32)
            if data.size == w * h:
                depth.append(data.reshape(h, w))
    if not depth:
        raise Problem(f"No depth_<width>_<height>_f32_*.raw files found in {folder}")
    if len({d.shape for d in depth}) > 1:
        raise Problem("The raw files have different sizes. Keep one size per folder.")
    h, w = depth[0].shape
    print(f"Loaded {len(depth)} raw frames. Lens values are estimated.")
    return np.stack(depth), None, default_lens(w, h)


def get_frames(args):
    if args.raw:
        got = frames_from_raw(args.raw)
    elif args.npz:
        d = np.load(args.npz)
        got = d["depth"], (d["conf"] if d["conf"].size else None), d["lens"].tolist()
    else:
        print(f"Capturing {args.frames} frames, keep everything still ...")
        got = frames_from_camera(args.frames, args.device)
    depth, conf, lens = got
    np.savez_compressed(args.file("last_capture.npz"), depth=depth,
                        conf=conf if conf is not None else np.empty(0), lens=lens)
    return got


def combine(depth, conf):
    """Middle value of every pixel over all frames. Bad pixels become NaN."""
    d = depth.astype(np.float32).copy()
    bad = ~np.isfinite(d) | (d < NEAR_MIN * 0.75) | (d > NEAR_MAX * 1.1)
    if conf is not None:
        bad |= conf < MIN_CONFIDENCE
    d[bad] = np.inf
    n, good = len(d), (~bad).sum(0)
    d.sort(axis=0)
    lo = np.take_along_axis(d, np.maximum((good - 1) // 2, 0)[None], 0)[0]
    hi = np.take_along_axis(d, np.minimum(good // 2, n - 1)[None], 0)[0]
    out = np.full(lo.shape, np.nan, np.float32)
    enough = good >= max(1, n // 2)
    out[enough] = (lo[enough] + hi[enough]) / 2
    return out


# ======================= geometry ==========================================
def to_points(depth, lens, radial):
    fx, fy, cx, cy = lens
    v, u = np.mgrid[0:depth.shape[0], 0:depth.shape[1]].astype(np.float32)
    x, y = (u - cx) / fx, (v - cy) / fy
    z = depth / np.sqrt(1 + x * x + y * y) if radial else depth
    return np.dstack([x * z, y * z, z])


def fit_plane(points):
    p = points[np.isfinite(points).all(-1)]
    if len(p) < 5000:
        raise Problem("Too few valid depth pixels. Check the lens cover, the distance "
                      "(200 to 1250 mm) and that the surface is matte.")
    rng = np.random.default_rng(0)
    s = p[rng.choice(len(p), min(20000, len(p)), replace=False)].astype(np.float64)
    best, best_n = None, -1
    for _ in range(300):
        a, b, c = s[rng.choice(len(s), 3, replace=False)]
        n = np.cross(b - a, c - a)
        size = np.linalg.norm(n)
        if size < 1e-3:
            continue
        n /= size
        inl = np.abs((s - a) @ n) < 12
        if inl.sum() > best_n:
            best, best_n = inl, inl.sum()
    for _ in range(4):
        q = s[best]
        centre = q.mean(0)
        n = np.linalg.svd(q - centre, full_matrices=False)[2][2]
        dist = np.abs((s - centre) @ n)
        best = dist < max(5.0, 3 * np.sqrt(np.mean(dist[best] ** 2)))
    if n[2] > 0:
        n = -n                       # make it point from the surface to the camera
    rms = float(np.sqrt(np.mean(((s[best] - centre) @ n) ** 2)))
    return n, float(-n @ centre), rms, float(best.mean())


def table_axes(n):
    ex = np.array([1.0, 0, 0]) - n[0] * n
    ex /= np.linalg.norm(ex)
    return ex, np.cross(n, ex)


# ======================= step 1: setup =====================================
def do_setup(depth, conf, lens):
    d = combine(depth, conf)
    # Some depth cameras report straight-line distance, others report distance along
    # the camera axis. A flat surface only looks flat with the right one, so test both.
    fits = [(fit_plane(to_points(d, lens, r)), r) for r in (False, True)]
    fits.sort(key=lambda f: f[0][2] / max(f[0][3], 0.05))
    (n, off, rms, share), radial = fits[0]
    pts = to_points(d, lens, radial)
    height = pts @ n + off
    # Anything standing in the middle of the view means the surface was not empty.
    r, c = d.shape[0] // 5, d.shape[1] // 5
    raised = np.where(np.isfinite(height), height > 15, False)[r:-r, c:-c].astype(np.uint8)
    blobs = cv2.connectedComponentsWithStats(raised)[2][1:, cv2.CC_STAT_AREA]
    mask = (np.abs(height) < 25).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    count, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count > 1:
        mask = (lab == 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])).astype(np.uint8)
    tilt = float(np.degrees(np.arccos(min(1.0, -n[2]))))
    info = dict(normal=n.tolist(), offset=off, radial=bool(radial), lens=list(map(float, lens)),
                shape=list(d.shape), flatness_mm=rms, tilt_deg=tilt, camera_height_mm=off,
                surface_share=float(mask.mean()),
                something_there=bool(len(blobs) and blobs.max() > 150))
    return info, mask


def report_setup(s):
    print(f"\nCamera height above surface : {s['camera_height_mm']:.0f} mm")
    print(f"Camera tilt                 : {s['tilt_deg']:.1f} degrees")
    print(f"Surface flatness seen       : {s['flatness_mm']:.1f} mm")
    print(f"View filled by the surface  : {s['surface_share'] * 100:.0f} %")
    print(f"Depth type found            : "
          f"{'straight-line' if s['radial'] else 'along camera axis'}")
    for w in setup_warnings(s):
        print("Warning:", w)


def setup_problem(s):
    """The one thing that must be fixed before any measurement makes sense, or ''."""
    if s["tilt_deg"] > MAX_TILT:
        return (f"The camera is looking sideways ({s['tilt_deg']:.0f} degrees from straight down). "
                "Put it above the surface, looking down, clear the surface and learn it again.")
    if s.get("something_there"):
        return ("Something was on the surface when it was learned. "
                "Clear the surface and learn it again.")
    return ""


def setup_warnings(s):
    out = [setup_problem(s)] if setup_problem(s) else []
    away = s["camera_height_mm"] / max(0.05, np.cos(np.radians(s["tilt_deg"])))
    if s["tilt_deg"] <= MAX_TILT:
        biggest = min(MAX_OBJECT, 0.45 * away, away - 250)    # must fit in view and not be too close
        if biggest < 30:
            out.append(f"The surface is only {away:.0f} mm away. Move the camera to at least 400 mm.")
        elif away > 1000:
            out.append(f"The surface is {away:.0f} mm away. Bring the camera closer than 1000 mm.")
        elif biggest < MAX_OBJECT:
            out.append(f"The surface is {away:.0f} mm away, so keep objects under "
                       f"{biggest // 10 * 10:.0f} mm on every side.")
    if s["flatness_mm"] > 6:
        out.append("The surface does not look flat. Check for shine, clutter or a "
                   "surface that is too dark.")
    if s["surface_share"] < 0.7:
        out.append("The surface fills only part of the view. Keep objects in the middle.")
    return out


# ======================= step 2: measure ===================================
HOLE_TEXT = ("Something is in view but the camera gets no reading from it. It is closer than "
             "200 mm to the camera, or very dark or shiny. Move the camera further away.")


def strip_size(a, b, step=6.0):
    """Typical size along b, looked at in thin strips along a (steady for boxes)."""
    lo, hi = np.percentile(a, [10, 90])
    k = ((a - lo) / step).astype(int)
    keep = (a >= lo) & (a <= hi)
    sizes = []
    for i in range(int((hi - lo) / step) + 1):
        c = b[keep & (k == i)]
        if len(c) >= 5:
            sizes.append(c.max() - c.min())
    return float(np.median(sizes)) if sizes else float(b.max() - b.min())


def do_measure(depth, conf, setup, mask, calib=None):
    d = combine(depth, conf)
    if list(d.shape) != setup["shape"]:
        raise Problem("Image size changed since setup. Run setup again.")
    lens, n = setup["lens"], np.array(setup["normal"])
    pts = to_points(d, lens, setup["radial"])
    height = (pts @ n + setup["offset"]).astype(np.float32)
    warnings = []

    # Most of the view must still be the empty surface. If not, every number is meaningless.
    seen = np.isfinite(height) & (mask > 0)
    if (np.abs(height[seen]) < 25).sum() < 0.2 * max(1, seen.sum()):
        raise SurfaceLost("The camera cannot see the surface it learned. It was moved, or something "
                          "fills the view. Place the camera about 850 mm above the surface, clear "
                          "the surface and learn it again.")

    # Surface drift check: the empty part should still sit at height 0.
    around = height[(mask > 0) & (np.abs(height) < 20)]
    if len(around) > 2000:
        drift = float(np.median(around))
        if abs(drift) > 4:
            warnings.append(f"The surface moved by {drift:.0f} mm since setup. Run setup again.")
        height -= drift

    # 1. Pixels that stand above the surface
    obj = np.isfinite(height) & (height > MIN_HEIGHT) & (mask > 0)
    obj = cv2.morphologyEx(obj.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, lab, stats, _ = cv2.connectedComponentsWithStats(obj)
    if count < 2 or stats[1:, cv2.CC_STAT_AREA].max() < 80:
        if (~np.isfinite(height) & (mask > 0)).sum() > 3000:
            raise NoReading(HOLE_TEXT)
        raise Problem("No object found. Place it in the middle of the view. It must be "
                      f"taller than {MIN_HEIGHT:.0f} mm and not shiny, clear or very black.")
    areas = stats[1:, cv2.CC_STAT_AREA]
    pick = 1 + int(np.argmax(areas))
    if (np.sort(areas)[:-1] > 0.15 * areas.max()).any():
        warnings.append("More than one object in view. Only the biggest was measured.")
    obj = lab == pick
    border = cv2.erode(mask, np.ones((7, 7), np.uint8), borderType=cv2.BORDER_CONSTANT,
                       borderValue=0) == 0
    if (obj & border).sum() > 10:
        warnings.append("The object touches the edge of the usable view. Move it to the middle.")

    # A big new hole in the readings is usually the object itself, held too close.
    hole = (~np.isfinite(height) & (mask > 0)).astype(np.uint8)
    hole = cv2.morphologyEx(hole, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    holes = cv2.connectedComponentsWithStats(hole)[2][1:, cv2.CC_STAT_AREA]
    if len(holes) and holes.max() > max(1500, obj.sum()):
        raise NoReading(HOLE_TEXT)

    # 2. Drop false "flying" pixels that float between the object edge and the surface.
    #    A real pixel has several neighbours at almost the same height.
    hh = np.where(np.isfinite(height), height, -1e6).astype(np.float32)
    padded = cv2.copyMakeBorder(hh, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=-1e6)
    same = np.zeros(hh.shape, np.uint8)
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            if (dy, dx) != (1, 1):
                nb = padded[dy:dy + hh.shape[0], dx:dx + hh.shape[1]]
                same += (np.abs(nb - hh) < 6)
    good = obj & (same >= 4)
    if good.sum() < 60:
        raise Problem("The object is too small or too noisy to measure.")

    # 3. Look at the points from exactly above, on a flat grid
    ex, ey = table_axes(n)
    P = pts[good]
    x, y, h = P @ ex, P @ ey, height[good]
    x0, y0 = x.min() - 5 * CELL, y.min() - 5 * CELL
    gx, gy = ((x - x0) / CELL).astype(int), ((y - y0) / CELL).astype(int)
    gw, gh = gx.max() + 6, gy.max() + 6
    idx = gy * gw + gx
    num = np.bincount(idx, minlength=gw * gh).reshape(gh, gw)
    tot = np.bincount(idx, h, minlength=gw * gh).reshape(gh, gw)
    foot = cv2.morphologyEx((num > 0).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    foot = cv2.morphologyEx(foot, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    c2, lab2, st2, _ = cv2.connectedComponentsWithStats(foot)
    if c2 < 2:
        raise Problem("The object is too small to measure.")
    foot = (lab2 == 1 + np.argmax(st2[1:, cv2.CC_STAT_AREA])).astype(np.uint8)
    inside = foot[gy, gx] > 0
    x, y, h, z = x[inside], y[inside], h[inside], P[inside][:, 2]

    # 4. Height. Flat top: use the middle of the flat area. Otherwise: near the highest point.
    cells = (num > 0) & (foot > 0)
    cell_h = tot[cells] / num[cells]
    top = float(np.percentile(cell_h, 95))
    flat = cell_h[np.abs(cell_h - top) < 8]
    flat_top = len(flat) > 0.4 * len(cell_h)
    H = float(np.median(flat)) if flat_top else float(np.percentile(cell_h, 99.5))
    mean_h = float(cell_h.mean())

    # 5. Length and width: turn the footprint until the box around it is smallest
    xy = np.column_stack([x, y]).astype(np.float32)
    start = cv2.minAreaRect(cv2.convexHull(xy))[2]
    best = None
    for ang in np.arange(start - 6, start + 6.01, 0.25):
        t = np.radians(ang)
        a, b = x * np.cos(t) + y * np.sin(t), -x * np.sin(t) + y * np.cos(t)
        pa, pb = np.percentile(a, [0.5, 99.5]), np.percentile(b, [0.5, 99.5])
        area = np.ptp(pa) * np.ptp(pb)
        if best is None or area < best[0]:
            best = (area, t, a, b)
    _, t, a, b = best
    pixel = float(np.median(z)) / ((lens[0] + lens[1]) / 2)     # mm covered by one pixel
    contour = max(cv2.findContours(foot, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
                  key=cv2.contourArea)
    foot_area = cv2.contourArea(contour) * CELL ** 2
    ra, rb = np.ptp(np.percentile(a, [0.1, 99.9])), np.ptp(np.percentile(b, [0.1, 99.9]))
    boxy = foot_area / (ra * rb) > 0.9
    if boxy:
        A, B = strip_size(b, a), strip_size(a, b)
    else:
        A, B = float(ra), float(rb)
    # The outermost good pixel sits a little inside the real edge on each side.
    A, B = A + 1.5 * pixel, B + 1.5 * pixel

    cal = calib or {}
    lg, lo = cal.get("side", [1.0, 0.0])
    hg, ho = cal.get("height", [1.0, 0.0])
    A, B = A * lg + lo, B * lg + lo
    H, mean_h = H * hg + ho, mean_h * hg + ho
    fill = 1.0 if boxy else foot_area * lg ** 2 / (A * B)
    vol = A * B * fill * mean_h / 1e6                            # litres
    if max(A, B, H) > MAX_OBJECT * 1.05:
        warnings.append(f"Bigger than the {MAX_OBJECT:.0f} mm this setup is meant for.")
    if setup["camera_height_mm"] - H < NEAR_MIN + 50:
        warnings.append("The top is too close to the camera. Raise the camera and redo setup.")

    # corners of the box, for the picture
    ca, cb = (a.max() + a.min()) / 2, (b.max() + b.min()) / 2
    corners = []
    for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        q, r = ca + sa * A / 2, cb + sb * B / 2
        X, Y = q * np.cos(t) - r * np.sin(t), q * np.sin(t) + r * np.cos(t)
        p = X * ex + Y * ey + (H - setup["offset"]) * n
        corners.append((p[0] / p[2] * lens[0] + lens[2], p[1] / p[2] * lens[1] + lens[3]))
    L, W = max(A, B), min(A, B)
    return dict(length=L, width=W, height=H, volume_l=vol, box_like=bool(boxy),
                flat_top=bool(flat_top), pixel_mm=pixel, warnings=warnings), \
        height, corners, bool(A >= B)


def report(r):
    print(f"\nLength : {r['length']:.0f} mm\nWidth  : {r['width']:.0f} mm\n"
          f"Height : {r['height']:.0f} mm\nVolume : {r['volume_l']:.2f} litres")
    print(f"Shape  : {'box-like' if r['box_like'] else 'not a box (size is the box around it)'}")
    if "error" in r:
        print("Error  : length {:+.1f}, width {:+.1f}, height {:+.1f} mm".format(*r["error"]))
    for w in r["warnings"]:
        print("Warning:", w)


def draw(path, r, height, corners, first_is_length, label=""):
    top = max(60.0, r["height"] * 1.15)
    img = (np.clip(np.nan_to_num(height, nan=0.0) / top, 0, 1) * 235 + 20).astype(np.uint8)
    img = cv2.applyColorMap(img, cv2.COLORMAP_VIRIDIS)
    img[~np.isfinite(height)] = (60, 60, 60)
    img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    c = np.array(corners) * 2 + 1
    cv2.polylines(img, [c.round().astype(np.int32)], True, (255, 255, 255), 3, cv2.LINE_AA)

    def text(s, p, scale=0.9):
        (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        q = (int(np.clip(p[0] - tw / 2, 5, img.shape[1] - tw - 5)),
             int(np.clip(p[1] + th / 2, th + 5, img.shape[0] - 8)))
        cv2.putText(img, s, q, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 6, cv2.LINE_AA)
        cv2.putText(img, s, q, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 2, cv2.LINE_AA)
    mid = c.mean(0)
    for i, size in ((0, r["length"] if first_is_length else r["width"]),
                    (1, r["width"] if first_is_length else r["length"])):
        e = (c[i] + c[i + 1]) / 2
        away = (e - mid) / max(1.0, np.linalg.norm(e - mid))
        text(f"{size:.0f} mm", e + away * np.array([70, 32]))
    text(f"H {r['height']:.0f} mm", mid - (0, 20))
    text(f"{r['volume_l']:.2f} L", mid + (0, 24))
    if label:
        text(label, (img.shape[1] / 2, 28), 0.8)
    cv2.imwrite(path, img)


# ======================= step 3: calibrate =================================
def fit_calibration(samples):
    """1 or 2 boxes: correct the scale. 3 or more different sizes: scale and offset."""
    def line(m, t):
        m, t = np.array(m, float), np.array(t, float)
        if len(samples) >= 3 and np.ptp(m) > 60:
            g, o = np.polyfit(m, t, 1)
            if 0.9 < g < 1.1 and abs(o) < 15:
                return [float(g), float(o)]
        return [float((m @ t) / (m @ m)), 0.0]
    side_m = [v for s in samples for v in s["measured"][:2]]
    side_t = [v for s in samples for v in s["true"][:2]]
    return dict(samples=samples, side=line(side_m, side_t),
                height=line([s["measured"][2] for s in samples], [s["true"][2] for s in samples]))


# ======================= simulated camera, for the demo ====================
def simulate(shape, size, angle=20.0, centre=(15, -10), cam_h=850.0, tilt=2.0, frames=FRAMES,
             noise=4.0, depth_error=0.0, seed=0, w=640, h=480):
    """Made-up depth frames. shape: None, 'box' or 'cylinder'. All in mm."""
    rng = np.random.default_rng(seed)
    lens = default_lens(w, h)
    ss = 3
    v, u = np.mgrid[0:h * ss, 0:w * ss].astype(np.float32)
    rx, ry = ((u + .5) / ss - .5 - lens[2]) / lens[0], ((v + .5) / ss - .5 - lens[3]) / lens[1]
    t = np.radians(tilt)
    # world: x right, y down the image, z up from the surface; the camera is at (0, 0, cam_h)
    dx, dy = rx, ry * np.cos(t) - np.sin(t)
    dz = -(np.cos(t) + ry * np.sin(t))
    dist = cam_h / -dz                                          # distance along camera axis
    if shape:
        a = np.radians(angle)
        ox, oy = -centre[0], -centre[1]
        px, py = ox * np.cos(a) + oy * np.sin(a), -ox * np.sin(a) + oy * np.cos(a)
        qx, qy = dx * np.cos(a) + dy * np.sin(a), -dx * np.sin(a) + dy * np.cos(a)
        t0, t1 = (size[2] - cam_h) / dz, cam_h / -dz
        if shape == "box":
            for p, q, half in ((px, qx, size[0] / 2), (py, qy, size[1] / 2)):
                q = np.where(np.abs(q) < 1e-9, 1e-9, q)
                e0, e1 = (-half - p) / q, (half - p) / q
                t0, t1 = np.maximum(t0, np.minimum(e0, e1)), np.minimum(t1, np.maximum(e0, e1))
            hit = t0 < t1
        else:
            r = size[0] / 2
            A, B, C = qx * qx + qy * qy, 2 * (px * qx + py * qy), px * px + py * py - r * r
            disc = B * B - 4 * A * C
            root = np.sqrt(np.maximum(disc, 0))
            t0 = np.maximum(t0, (-B - root) / (2 * A + 1e-12))
            t1 = np.minimum(t1, (-B + root) / (2 * A + 1e-12))
            hit = (disc > 0) & (t0 < t1)
        dist = np.where(hit, t0, dist)
    clean = dist.reshape(h, ss, w, ss).mean((1, 3)) + depth_error   # mixing makes flying pixels
    depth = (clean + rng.normal(0, noise, (frames, h, w))).astype(np.float32)
    conf = np.full(depth.shape, 120, np.float32)
    conf[rng.random(depth.shape) < 0.01] = 0
    return depth, conf, lens


def do_demo(args):
    print("Simulated camera, 850 mm above the surface. This checks the maths, not your camera.\n")
    err = 8.0                                     # pretend the camera reads 8 mm too far
    setup, mask = do_setup(*simulate(None, None, depth_error=err, seed=1))
    report_setup(setup)
    r = do_measure(*simulate("box", (200, 150, 100), depth_error=err, seed=2)[:2], setup, mask)[0]
    calib = fit_calibration([dict(measured=[r["length"], r["width"], r["height"]],
                                  true=[200, 150, 100])])
    print("\nobject                 true (mm)        measured (mm)      litres")
    tests = [("box", (300, 300, 300), 30), ("box", (300, 200, 150), 10), ("box", (120, 80, 60), 55),
             ("cylinder", (150, 150, 200), 0), ("box", (50, 40, 30), 15)]
    for i, (shape, size, ang) in enumerate(tests):
        r, hm, c, f = do_measure(*simulate(shape, size, ang, depth_error=err, seed=5 + i)[:2],
                                 setup, mask, calib)
        print(f"{shape:9s} {size[0]:4d} x {size[1]:3d} x {size[2]:3d}"
              f"   {r['length']:7.0f} x {r['width']:3.0f} x {r['height']:3.0f}   {r['volume_l']:8.2f}"
              + ("   " + "; ".join(r["warnings"]) if r["warnings"] else ""))
        if i == 1:
            draw(args.file("demo_result.png"), r, hm, c, f, "SIMULATED DATA")
    print("\nPicture saved: demo_result.png")


# ======================= files, shared with live_view.py ===================
def load_json(path):
    if not os.path.exists(path):
        return None
    with open(path) as fh:
        return json.load(fh)


def save_json(path, data):
    with open(path, "w") as fh:
        json.dump(data, fh, indent=1)


def load_setup(folder):
    setup, mask = load_json(os.path.join(folder, "setup.json")), os.path.join(folder, "setup_mask.npy")
    if not setup or not os.path.exists(mask):
        return None, None
    return setup, np.load(mask)


def run_setup(depth, conf, lens, folder):
    setup, mask = do_setup(depth, conf, lens)
    np.save(os.path.join(folder, "setup_mask.npy"), mask)
    save_json(os.path.join(folder, "setup.json"), setup)
    return setup, mask


def true_size(size):
    return sorted(size[:2], reverse=True) + [size[2]]


def run_calibrate(depth, conf, setup, mask, size, folder, reset=False):
    true, path = true_size(size), os.path.join(folder, "calib.json")
    r = do_measure(depth, conf, setup, mask)[0]              # measured without correction
    got = [r["length"], r["width"], r["height"]]
    if any(abs(g - t) > max(15, 0.15 * t) for g, t in zip(got, true)):
        raise Problem("Measured {:.0f} x {:.0f} x {:.0f} mm. ".format(*got)
                      + "That is too far from the size you typed, so nothing was saved. "
                      "Check the numbers, the setup and the object.")
    old = None if reset else load_json(path)
    calib = fit_calibration((old["samples"] if old else []) + [dict(measured=got, true=true)])
    save_json(path, calib)
    return r, calib


def run_measure(depth, conf, setup, mask, folder, size=None):
    r, height, corners, first = do_measure(depth, conf, setup, mask,
                                           load_json(os.path.join(folder, "calib.json")))
    draw(os.path.join(folder, "result.png"), r, height, corners, first)
    if size:
        truth, got = true_size(size), [r["length"], r["width"], r["height"]]
        r["error"] = [g - t for g, t in zip(got, truth)]
        path = os.path.join(folder, "results.csv")
        new = not os.path.exists(path)
        with open(path, "a", newline="") as fh:
            wr = csv.writer(fh)
            if new:
                wr.writerow(["time", "true_L", "true_W", "true_H", "L", "W", "H",
                             "err_L", "err_W", "err_H", "litres"])
            wr.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), *truth, *(f"{g:.1f}" for g in got),
                         *(f"{e:.1f}" for e in r["error"]), f"{r['volume_l']:.3f}"])
    return r


# ======================= command line ======================================
def main():
    ap = argparse.ArgumentParser(description="Measure one object with the Arducam B0548.")
    ap.add_argument("command", choices=["demo", "setup", "calibrate", "measure"])
    ap.add_argument("--size", nargs=3, type=float, metavar=("L", "W", "H"),
                    help="calibrate: real size in mm")
    ap.add_argument("--truth", nargs=3, type=float, metavar=("L", "W", "H"),
                    help="measure: real size in mm, logs the error")
    ap.add_argument("--reset", action="store_true", help="calibrate: forget earlier boxes")
    ap.add_argument("--frames", type=int, default=FRAMES)
    ap.add_argument("--device", type=int, default=0, help="camera number")
    ap.add_argument("--raw", help="folder with depth_*_f32_*.raw files instead of the camera")
    ap.add_argument("--npz", help="use a saved last_capture.npz instead of the camera")
    ap.add_argument("--folder", default=".", help="where to keep the files")
    args = ap.parse_args()
    args.file = lambda name: os.path.join(args.folder, name)
    os.makedirs(args.folder, exist_ok=True)

    if args.command == "demo":
        return do_demo(args)
    if args.command == "setup":
        setup, _ = run_setup(*get_frames(args), args.folder)
        report_setup(setup)
        if os.path.exists(args.file("calib.json")):
            print("Note: if the camera moved, calibrate again with --reset.")
        return print("\nSetup saved. Do not move the camera now.")

    setup, mask = load_setup(args.folder)
    if not setup:
        raise Problem("Run setup first, with the surface empty.")

    if args.command == "calibrate":
        if not args.size:
            raise Problem("Add the real size, for example: calibrate --size 200 150 100")
        depth, conf, _ = get_frames(args)
        r, calib = run_calibrate(depth, conf, setup, mask, args.size, args.folder, args.reset)
        print("Measured before correction: {length:.1f} x {width:.1f} x {height:.1f} mm".format(**r))
        for w in r["warnings"]:
            print("Warning:", w)
        return print(f"Saved. Calibration now uses {len(calib['samples'])} box(es).")

    if not os.path.exists(args.file("calib.json")):
        print("Note: not calibrated yet, so expect a bigger error.")
    depth, conf, _ = get_frames(args)
    r = run_measure(depth, conf, setup, mask, args.folder, args.truth)
    report(r)
    print("Picture saved: result.png")
    if args.truth:
        print("Logged to results.csv")


if __name__ == "__main__":
    try:
        main()
    except Problem as e:
        sys.exit(f"\n{e}")
