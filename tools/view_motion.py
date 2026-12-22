# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Saruzoru

import struct
import sys

import numpy as np
from PIL import Image, ImageDraw

class Rec:
    def __init__(self, path):
        d = open(path, "rb").read()
        assert d[:4] == b"DCV2"
        nv, nt, cols, rows, nph, ncap = struct.unpack_from("<6I", d, 4)
        p = 28
        self.phases = []
        t0 = 0.0
        for _ in range(nph):
            name = d[p:p + 16].split(b"\0")[0].decode()
            dur = struct.unpack_from("<f", d, p + 16)[0]
            self.phases.append((name, t0, t0 + dur))
            t0 += dur
            p += 20
        self.tris = np.frombuffer(d, "<u4", nt * 3, p).reshape(nt, 3)
        p += nt * 12
        self.fw = np.frombuffer(d, "<f4", nv, p)
        p += nv * 4
        self.rest = np.frombuffer(d, "<f4", nv * 3, p).reshape(nv, 3)
        p += nv * 12
        ng = cols * rows
        fsz = 12 + 48 + nv * 12 + ng * 12 + 4 + ncap * 28
        nf = (len(d) - p) // fsz
        self.t = np.zeros(nf, np.float32)
        self.phase = np.zeros(nf, np.int32)
        self.speed = np.zeros(nf, np.float32)
        self.m = np.zeros((nf, 3, 4), np.float32)
        self.pos = np.zeros((nf, nv, 3), np.float32)
        self.grid = np.zeros((nf, ng, 3), np.float32)
        self.touch = np.zeros(nf, np.int32)
        self.caps = np.zeros((nf, ncap, 7), np.float32)
        for f in range(nf):
            self.t[f], self.phase[f], self.speed[f] = struct.unpack_from("<fif", d, p)
            p += 12
            self.m[f] = np.frombuffer(d, "<f4", 12, p).reshape(3, 4)
            p += 48
            self.pos[f] = np.frombuffer(d, "<f4", nv * 3, p).reshape(nv, 3)
            p += nv * 12
            self.grid[f] = np.frombuffer(d, "<f4", ng * 3, p).reshape(ng, 3)
            p += ng * 12
            self.touch[f] = struct.unpack_from("<I", d, p)[0]
            p += 4
            self.caps[f] = np.frombuffer(d, "<f4", ncap * 7, p).reshape(ncap, 7)
            p += ncap * 28
        self.cols, self.rows, self.nv, self.nf = cols, rows, nv, nf

    def body(self):

        r = self.m[:, :, :3]
        tr = self.m[:, :, 3]
        return np.einsum("fji,fvj->fvi", r, self.pos - tr[:, None, :])

    def rest_root(self, f):
        return self.rest @ self.m[f, :, :3].T + self.m[f, :, 3]

def view_matrix(view):

    if view == "back":
        yaw = 0.0
    elif view == "side":
        yaw = np.pi / 2
    else:
        yaw = np.radians(38.0)
    c, s = np.cos(yaw), np.sin(yaw)
    right = np.array([c, -s, 0.0])
    cam = np.array([-s, -c, 0.0])
    up = np.array([0.0, 0.0, 1.0])
    return np.stack([right, up, cam])

def draw_caps(dr, caps, centre, vm, ox, oy, scale, gear=False):
    for c in caps:
        if (c[6] >= 0) if gear else (c[6] <= 0):
            continue
        a = (c[0:3] - centre) @ vm.T
        b = (c[3:6] - centre) @ vm.T
        r = abs(c[6]) * scale
        col = (150, 120, 70) if gear else (52, 58, 74)
        dr.line([(ox + a[0] * scale, oy - a[1] * scale), (ox + b[0] * scale, oy - b[1] * scale)], fill=col, width=max(int(2 * r), 1))
        for q in (a, b):
            dr.ellipse([ox + q[0] * scale - r, oy - q[1] * scale - r, ox + q[0] * scale + r, oy - q[1] * scale + r], fill=col)

def draw_mesh(dr, pts, tris, vm, ox, oy, scale, fw=None, ghost=None):
    if ghost is not None:
        g = ghost @ vm.T
        for a, b, c in tris[::2]:
            dr.line([(ox + g[a, 0] * scale, oy - g[a, 1] * scale), (ox + g[b, 0] * scale, oy - g[b, 1] * scale)], fill=(70, 70, 78))
    q = pts @ vm.T
    v = pts[tris]
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    ln = np.linalg.norm(n, axis=1)
    ln[ln < 1e-9] = 1.0
    n = n / ln[:, None]
    light = np.array([0.35, -0.5, 0.8])
    light = light / np.linalg.norm(light)
    shade = 0.25 + 0.75 * np.abs(n @ light)
    depth = q[tris, 2].mean(axis=1)
    for ti in np.argsort(depth):
        a, b, c = tris[ti]
        poly = [(ox + q[i, 0] * scale, oy - q[i, 1] * scale) for i in (a, b, c)]
        s = shade[ti]
        if fw is not None:
            w = float(fw[[a, b, c]].mean())
            col = (int((60 + 150 * (1 - w)) * s), int((60 + 150 * w) * s), int(70 * s))
        else:
            col = (int(200 * s), int(60 * s), int(60 * s))
        dr.polygon(poly, fill=col)

def cmd_map(rec, out):
    W, H = 900, 520
    img = Image.new("RGB", (W, H), (24, 24, 28))
    dr = ImageDraw.Draw(img)
    c = rec.rest.mean(axis=0)
    for k, view in enumerate(("back", "side", "q")):
        draw_mesh(dr, rec.rest - c, rec.tris, view_matrix(view), 150 + 300 * k, 270, 4.0, fw=rec.fw)
        dr.text((60 + 300 * k, 10), view, fill=(230, 230, 230))
    free = (rec.fw >= 1).sum()
    part = ((rec.fw > 0) & (rec.fw < 1)).sum()
    dr.text((10, H - 40), f"green = moves ({free} vertices), yellow = part ({part}), red = stays on the body ({(rec.fw <= 0).sum()})", fill=(230, 230, 230))

    v = rec.rest[rec.tris]
    area = 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    w = rec.fw[rec.tris].mean(axis=1)
    dr.text((10, H - 20), f"moving share of the cape's area: {100 * (area * w).sum() / area.sum():.0f} %   z {rec.rest[:,2].min():.0f}..{rec.rest[:,2].max():.0f}  x {rec.rest[:,0].min():.0f}..{rec.rest[:,0].max():.0f}", fill=(230, 230, 230))
    img.save(out)

def cmd_strip(rec, out, t0, t1, step=0.1, view="q", per_row=12):
    times = np.arange(t0, t1 + 1e-6, step)
    pw, ph, scale = 190, 250, 1.6
    rows = int(np.ceil(len(times) / per_row))
    img = Image.new("RGB", (pw * per_row, ph * rows), (24, 24, 28))
    dr = ImageDraw.Draw(img)
    vm = view_matrix(view)
    c = rec.rest_root(0).mean(axis=0)
    for k, tt in enumerate(times):
        f = int(np.argmin(np.abs(rec.t - tt)))
        ox = (k % per_row) * pw + pw * (0.5 if view == "back" else 0.62)
        oy = (k // per_row) * ph + ph * 0.42
        cc = c.copy()
        draw_caps(dr, rec.caps[f], cc, vm, ox, oy, scale)
        draw_mesh(dr, rec.pos[f] - cc, rec.tris, vm, ox, oy, scale, ghost=rec.rest_root(f) - cc)
        if view != "side":
            draw_caps(dr, rec.caps[f], cc, vm, ox, oy, scale, gear=True)
        name = rec.phases[rec.phase[f]][0]
        dr.text(((k % per_row) * pw + 4, (k // per_row) * ph + 3), f"{rec.t[f]:.2f}s {name}", fill=(235, 235, 235))
    img.save(out)

def series(rec):
    b = rec.body()
    off = b - rec.rest[None]
    free = rec.fw >= 1
    z = rec.rest[:, 2]
    zf = z[free]
    drop = (zf.max() - z) / max(zf.max() - zf.min(), 1e-6)
    xc = rec.rest[free, 0].mean()
    half = (rec.rest[free, 0].max() - rec.rest[free, 0].min()) / 2
    hem = free & (drop > 0.88)
    mid = free & (drop > 0.45) & (drop < 0.6)
    left = hem & (rec.rest[:, 0] < xc - 0.5 * half)
    right = hem & (rec.rest[:, 0] > xc + 0.5 * half)
    s = {
        "hem out": -off[:, hem, 1].mean(axis=1),
        "mid out": -off[:, mid, 1].mean(axis=1),
        "hem side": off[:, hem, 0].mean(axis=1),
        "hem L out": -off[:, left, 1].mean(axis=1),
        "hem R out": -off[:, right, 1].mean(axis=1),
    }

    strip = free & (np.abs(rec.rest[:, 0] - xc) < 0.35 * half)
    d = drop[strip]
    A = np.stack([np.ones_like(d), d], axis=1)
    prof = -off[:, strip, 1]
    coef, *_ = np.linalg.lstsq(A, prof.T, rcond=None)
    resid = prof - (A @ coef).T
    s["bend"] = np.sqrt((resid ** 2).mean(axis=1))

    profx = off[:, strip, 0]
    coefx, *_ = np.linalg.lstsq(A, profx.T, rcond=None)
    s["side bend"] = np.sqrt(((profx - (A @ coefx).T) ** 2).mean(axis=1))

    s["twist"] = s["hem L out"] - s["hem R out"]
    return s

def cmd_plot(rec, out, t0=None, t1=None):
    s = series(rec)
    if t0 is not None:
        keep = (rec.t >= t0) & (rec.t <= t1)
        s = {k: v[keep] for k, v in s.items()}
        tt_all = rec.t[keep] - t0
    else:
        t0 = 0.0
        tt_all = rec.t
    W, H = 1700, 900
    img = Image.new("RGB", (W, H), (24, 24, 28))
    dr = ImageDraw.Draw(img)
    T = float(tt_all[-1])
    rowsdef = [(("hem out", (255, 90, 90)), ("mid out", (255, 190, 90))), (("hem side", (90, 200, 255)), ("twist", (200, 120, 255))), (("bend", (120, 255, 140)),)]
    rh = (H - 40) // len(rowsdef)
    for name, a, b in rec.phases:
        x = 50 + (W - 60) * (a - t0) / T
        if x < 50 or x > W:
            continue
        dr.line([(x, 20), (x, H - 20)], fill=(70, 70, 80))
        dr.text((x + 3, 4), name, fill=(200, 200, 200))
    for r, group in enumerate(rowsdef):
        y0 = 20 + r * rh
        vals = np.concatenate([s[k] for k, _ in group])
        lo, hi = float(vals.min()), float(vals.max())
        if hi - lo < 1e-3:
            hi = lo + 1
        pad = 0.05 * (hi - lo)
        lo -= pad
        hi += pad

        def Y(v):
            return y0 + rh - 8 - (v - lo) / (hi - lo) * (rh - 16)

        dr.line([(50, Y(0)), (W - 10, Y(0))], fill=(90, 90, 100))
        for tick in np.linspace(lo, hi, 5):
            dr.text((4, Y(tick) - 5), f"{tick:.0f}", fill=(170, 170, 170))
        for gi, (k, col) in enumerate(group):
            pts = [(50 + (W - 60) * float(tt) / T, Y(float(v))) for tt, v in zip(tt_all, s[k])]
            dr.line(pts, fill=col, width=1)
            dr.text((60 + gi * 140, y0 + 2), k, fill=col)
    img.save(out)

def cmd_stats(rec):
    s = series(rec)
    dt = np.gradient(rec.t)
    hv = np.gradient(s["hem out"]) / dt
    sv = np.gradient(s["hem side"]) / dt

    free = rec.fw >= 1
    acc = np.zeros(rec.nf, np.float32)
    acc[1:-1] = np.sqrt(((rec.pos[2:, free] - 2 * rec.pos[1:-1, free] + rec.pos[:-2, free]) ** 2).sum(axis=2).mean(axis=1))
    vmax = np.zeros(rec.nf, np.float32)
    vmax[1:] = np.sqrt(((rec.pos[1:, free] - rec.pos[:-1, free]) ** 2).sum(axis=2)).max(axis=1)
    print(f"{'phase':12s} {'hem out':>16s} {'mid out':>14s} {'hem side':>16s} {'bend':>11s} {'side bend':>11s} {'twist p-p':>9s} {'hem speed':>9s} {'turns':>5s} {'quiet after':>11s} {'jitter':>11s} {'max step':>8s}")
    for i, (name, a, b) in enumerate(rec.phases):
        m = (rec.t >= a) & (rec.t < b)
        late = (rec.t >= a + 1.0) & (rec.t < b)
        ho, mo, hs, be, tw = s["hem out"][m], s["mid out"][m], s["hem side"][m], s["bend"][m], s["twist"][m]
        sb = s["side bend"][m]
        spd = np.hypot(hv[m], sv[m])

        v = hv[m]
        strong = np.abs(v) > 4.0
        sg = np.sign(v[strong])
        turns = int((sg[1:] != sg[:-1]).sum()) if len(sg) > 1 else 0
        tt = rec.t[m]
        moving = np.where(spd > 3.0)[0]
        quiet = float(tt[moving[-1]] - a) if len(moving) else 0.0
        lp = s["hem out"][late]
        print(f"{name:12s} {ho.min():6.1f}..{ho.max():5.1f} ({lp.max()-lp.min():4.1f}) {mo.min():6.1f}..{mo.max():5.1f} {hs.min():6.1f}..{hs.max():5.1f} ({hs.max()-hs.min():4.1f}) "
              f"{be.mean():4.2f}/{be.max():5.2f} {sb.mean():5.2f}/{sb.max():5.2f} {tw.max()-tw.min():9.1f} {spd.mean():9.1f} {turns:5d} {quiet:11.2f} {acc[m].mean():5.2f}/{acc[m].max():5.2f} {vmax[m].max():8.1f}")
    print("hem out a..b (c): range over the phase, (range once the pace is steady). bend: mean/max rms of the centre strip's shape away from a straight swing.")
    print("side bend: the same for its sideways shape (0 = swings sideways as one stiff panel).")
    print("jitter: mean/max change of a vertex's travel between frames (units). max step: the furthest any vertex went in one frame.")
    print(f"vertices touching armour: mean {rec.touch.mean():.0f}, max {rec.touch.max()}")

    worst, wf, wc = 0.0, 0, 0
    deep = np.zeros(rec.nf, np.float32)
    for f in range(rec.nf):
        p = rec.pos[f, rec.fw > 0]
        for ci, c in enumerate(rec.caps[f]):
            if c[6] <= 0:
                continue
            a, b = c[0:3], c[3:6]
            ab = b - a
            l2 = float(ab @ ab)
            tt = np.clip(((p - a) @ ab) / l2, 0, 1) if l2 > 1e-9 else np.zeros(len(p))
            d = np.linalg.norm(p - (a + tt[:, None] * ab), axis=1)
            pen = float((c[6] - d).max())
            deep[f] = max(deep[f], pen)
            if pen > worst:
                worst, wf, wc = pen, f, ci

    gear = [c for c in rec.caps[0] if c[6] < 0]
    if gear:
        b = rec.body()
        inv = np.linalg.inv(np.vstack([rec.m[0], [0, 0, 0, 1]]))
        cov = np.zeros(rec.nv, bool)
        for c in gear:
            a3 = inv[:3, :3] @ c[0:3] + inv[:3, 3]
            b3 = inv[:3, :3] @ c[3:6] + inv[:3, 3]
            a2, b2 = a3[[0, 2]], b3[[0, 2]]
            ab = b2 - a2
            q = rec.rest[:, [0, 2]]
            tt = np.clip(((q - a2) @ ab) / float(ab @ ab), 0, 1)
            cov |= (np.linalg.norm(q - (a2 + tt[:, None] * ab), axis=1) < 0.6 * abs(c[6])) & (rec.fw >= 1)
        off = b[:, cov] - rec.rest[None, cov]
        side = np.sqrt(off[:, :, 0] ** 2 + off[:, :, 2] ** 2)
        print(f"under the bow and quiver ({cov.sum()} vertices): furthest sideways {side.max():.1f}, in/out {off[:, :, 1].min():.1f}..{off[:, :, 1].max():.1f} units from where they were made to lie")
        freehem = (rec.fw >= 1) & ~cov & (rec.rest[:, 2] < np.percentile(rec.rest[rec.fw >= 1, 2], 25))
        mv = np.linalg.norm(b[:, freehem] - rec.rest[None, freehem], axis=2)
        print(f"the hem below them still travels up to {mv.max():.1f} units (mean {mv.mean():.1f})")
    print(f"deepest a vertex gets into a limb: {worst:.1f} units (t={rec.t[wf]:.2f}s {rec.phases[rec.phase[wf]][0]}, limb {wc}); frames deeper than 1 unit: {(deep > 1.0).sum()} of {rec.nf}")

def main():
    rec = Rec(sys.argv[1])
    cmd = sys.argv[2]
    if cmd == "map":
        cmd_map(rec, sys.argv[3])
    elif cmd == "strip":
        step = float(sys.argv[6]) if len(sys.argv) > 6 else 0.1
        view = sys.argv[7] if len(sys.argv) > 7 else "q"
        cmd_strip(rec, sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), step, view)
    elif cmd == "plot":
        if len(sys.argv) > 5:
            cmd_plot(rec, sys.argv[3], float(sys.argv[4]), float(sys.argv[5]))
        else:
            cmd_plot(rec, sys.argv[3])
    elif cmd == "stats":
        cmd_stats(rec)

if __name__ == "__main__":
    main()
