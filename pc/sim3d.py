#!/usr/bin/env python3
"""padstream 3D module (stdlib only): orientation fusion, vibration extraction,
a software 3D renderer for a Tk canvas, and a built-in controller simulator.

Frames: sensor/body frame is x = right, y = forward (top edge), z = out of the face.
World frame is z-up. Accelerometer values are specific force in G (1.0 on z when flat).
"""
import math, random, threading, time, tkinter as tk
from collections import deque

TAU = 2 * math.pi


# ---------------------------------------------------------------- math ----
def qmul(a, b):
    aw, ax, ay, az = a; bw, bx, by, bz = b
    return (aw*bw - ax*bx - ay*by - az*bz,
            aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw)


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return tuple(c / n for c in q)


def qmat(q):
    """Rotation matrix (body -> world) as 3 row tuples."""
    w, x, y, z = q
    return ((1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)),
            (2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)),
            (2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)))


def mvec(m, v):
    return (m[0][0]*v[0] + m[0][1]*v[1] + m[0][2]*v[2],
            m[1][0]*v[0] + m[1][1]*v[1] + m[1][2]*v[2],
            m[2][0]*v[0] + m[2][1]*v[1] + m[2][2]*v[2])


def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])


def norm(v):
    return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])


# -------------------------------------------------------------- fusion ----
class Fusion:
    """Mahony-style complementary filter + vibration (high-pass accel) extractor."""

    def __init__(self, trail_len=90):
        self.kp = 2.0
        self.trail = deque(maxlen=trail_len)   # world-frame vibration vectors (G)
        self.reset()

    def reset(self):
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.lp = None                  # low-passed accel (body) = slow motion + gravity
        self.hp = (0.0, 0.0, 0.0)       # latest vibration vector (body)
        self.vib_world = (0.0, 0.0, 0.0)
        self.vib_mag = 0.0              # smoothed envelope (G)
        self.peak = 0.0
        self.trail.clear()

    def update(self, acc, gyr, dt):
        dt = min(max(dt, 0.001), 0.05)
        wx, wy, wz = (g * TAU for g in gyr)             # rev/s -> rad/s
        n = norm(acc)
        R = qmat(self.q)
        if 0.7 < n < 1.3:                               # trust gravity only when ~1 G
            a = (acc[0] / n, acc[1] / n, acc[2] / n)
            up_body = (R[2][0], R[2][1], R[2][2])       # world z expressed in body frame
            e = cross(a, up_body)
            wx += self.kp * e[0]; wy += self.kp * e[1]; wz += self.kp * e[2]
        dq = qmul(self.q, (0.0, wx, wy, wz))
        self.q = qnorm(tuple(c + 0.5 * d * dt for c, d in zip(self.q, dq)))
        R = qmat(self.q)

        if self.lp is None:
            self.lp = tuple(acc)
        k = 0.12
        self.lp = tuple(l + k * (a - l) for l, a in zip(self.lp, acc))
        self.hp = tuple(a - l for a, l in zip(acc, self.lp))
        self.vib_world = mvec(R, self.hp)
        m = norm(self.hp)
        self.vib_mag += (m - self.vib_mag) * (0.35 if m > self.vib_mag else 0.08)
        self.peak = max(m, self.peak * 0.985)
        self.trail.append(self.vib_world)

    def snapshot(self):
        return {"q": self.q, "vib": self.vib_world, "mag": self.vib_mag,
                "peak": self.peak, "trail": list(self.trail)}


# ----------------------------------------------------------- simulator ----
class Simulator(threading.Thread):
    """Generates padstream-format packets for pad 0 (no Switch needed)."""

    def __init__(self, sink, hz=60):
        super().__init__(daemon=True)
        self.sink = sink                 # callable(packet_dict)
        self.dt = 1.0 / hz
        self.running = True
        self.shake_until = 0.0
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.n = 0

    def shake(self, seconds=1.6):
        self.shake_until = time.time() + seconds

    def run(self):
        t0 = time.time()
        nxt = t0
        while self.running:
            now = time.time()
            t = now - t0
            # smooth tumbling motion (rev/s in body frame)
            gyr = [0.16 * math.sin(0.7 * t), 0.12 * math.sin(0.5 * t + 1.0), 0.08 * math.sin(0.3 * t + 2.0)]
            dq = qmul(self.q, (0.0, gyr[0] * TAU, gyr[1] * TAU, gyr[2] * TAU))
            self.q = qnorm(tuple(c + 0.5 * d * self.dt for c, d in zip(self.q, dq)))
            R = qmat(self.q)
            # specific force: gravity seen from the body frame (R^T * up)
            acc = [R[2][0], R[2][1], R[2][2]]

            shaking = now < self.shake_until or (t % 7.0) > 5.2
            amp = 1.4 if shaking else 0.012
            f = 13.0 + 2.0 * math.sin(t)
            axis = (math.sin(0.9 * t) , 0.6 * math.cos(1.3 * t), 0.35)
            osc = math.sin(TAU * f * t)
            for i in range(3):
                acc[i] += amp * axis[i] * osc + random.gauss(0, 0.004 + (0.05 if shaking else 0))
                gyr[i] += random.gauss(0, 0.002 + (0.04 if shaking else 0))

            ph = t * 1.6
            self.n += 1
            btn = (1 if (t % 2.0) < 0.3 else 0) | (2 if (t % 3.0) > 2.6 else 0)
            self.sink({
                "t": int(t * 1000), "pad": 0, "style": 1 << 1, "buttons": btn,
                "lx": int(32767 * 0.8 * math.cos(ph)), "ly": int(32767 * 0.8 * math.sin(ph)),
                "rx": int(32767 * 0.8 * math.cos(-ph * 0.7)), "ry": int(32767 * 0.8 * math.sin(-ph * 0.7)),
                "imu": [{"s": 5, "n": self.n, "dt": int(self.dt * 1e9),
                         "acc": [round(a, 4) for a in acc], "gyr": [round(g, 4) for g in gyr],
                         "ang": [0.0, 0.0, 0.0]}],
            })
            nxt += self.dt
            time.sleep(max(0.0, nxt - time.time()))

    def stop(self):
        self.running = False


# ------------------------------------------------------------ renderer ----
BG = "#12161c"
FLOOR_Z = -1.35
LIGHT = (0.30, -0.40, 0.86)
AXIS_COL = ("#e64b4b", "#3fb950", "#4b8be6")


def shade(hexcol, k):
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % (min(255, int(r * k)), min(255, int(g * k)), min(255, int(b * k)))


def mix(c1, c2, t):
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(int(x + (y - x) * t) for x, y in zip(a, b))


# (outward normal, corner signs) with counter-clockwise winding seen from outside
FACES = (
    ((0, 0, 1),  ((-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1))),
    ((0, 0, -1), ((-1, -1, -1), (-1, 1, -1), (1, 1, -1), (1, -1, -1))),
    ((1, 0, 0),  ((1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1))),
    ((-1, 0, 0), ((-1, -1, -1), (-1, -1, 1), (-1, 1, 1), (-1, 1, -1))),
    ((0, 1, 0),  ((-1, 1, -1), (-1, 1, 1), (1, 1, 1), (1, 1, -1))),
    ((0, -1, 0), ((-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1))),
)


class Scene3D(tk.Canvas):
    """Orbitable 3D scene: controller model (live orientation + vibration shake)
    next to a 3D vibration-vector trail cube. Drag to orbit, wheel to zoom."""

    CTRL_POS = (-2.0, 0.0, 0.0)
    CUBE_POS = (2.4, 0.0, 0.0)
    CUBE_HALF = 1.2
    CUBE_RANGE_G = 2.0

    def __init__(self, master, **kw):
        super().__init__(master, bg=BG, highlightthickness=0, **kw)
        self.yaw, self.pitch, self.dist = 0.5, 0.42, 9.5
        self._drag = None
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._motion)
        self.bind("<MouseWheel>", lambda e: self._zoom(-e.delta / 120))
        self.bind("<Button-4>", lambda e: self._zoom(-1))
        self.bind("<Button-5>", lambda e: self._zoom(1))
        self.bind("<Double-Button-1>", lambda e: self.reset_view())

    # --- camera
    def reset_view(self):
        self.yaw, self.pitch, self.dist = 0.5, 0.42, 9.5

    def _press(self, e):
        self._drag = (e.x, e.y, self.yaw, self.pitch)

    def _motion(self, e):
        if self._drag:
            x0, y0, yaw0, pitch0 = self._drag
            self.yaw = yaw0 - (e.x - x0) * 0.01
            self.pitch = max(-1.4, min(1.4, pitch0 + (e.y - y0) * 0.01))

    def _zoom(self, steps):
        self.dist = max(4.0, min(22.0, self.dist * (1.0 + 0.08 * steps)))

    def view(self, p):
        """world point -> (x_cam, depth, z_cam)"""
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        x1 = cy * p[0] - sy * p[1]
        y1 = sy * p[0] + cy * p[1]
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        y2 = cp * y1 - sp * p[2]
        z2 = sp * y1 + cp * p[2]
        return x1, y2, z2

    def proj(self, p):
        x, y, z = self.view(p)
        d = max(0.5, self.dist + y)
        s = self.f / d
        return self.cx + x * s, self.cy - z * s

    # --- primitives
    def line(self, a, b, col, w=1, **kw):
        x0, y0 = self.proj(a); x1, y1 = self.proj(b)
        self.create_line(x0, y0, x1, y1, fill=col, width=w, **kw)

    def arrow(self, a, b, col, w=3):
        self.line(a, b, col, w, arrow=tk.LAST, arrowshape=(10, 12, 4))

    def label(self, p, text, col="#9aa4b2"):
        x, y = self.proj(p)
        self.create_text(x, y, text=text, fill=col, font=("Segoe UI", 9))

    # --- main draw
    def render(self, snap, pad, style):
        self.delete("all")
        w, h = max(self.winfo_width(), 10), max(self.winfo_height(), 10)
        self.cx, self.cy, self.f = w / 2, h * 0.52, min(w, h * 1.6) * 0.95
        if snap is None:
            self.create_text(w / 2, h / 2, fill="#9aa4b2", font=("Segoe UI", 12),
                             text="No data yet.\nConnect to the Switch, or tick Simulate.")
            return
        self._floor()
        self._controller(snap, pad, style)
        self._vib_cube(snap)
        self._hud(snap, w, h)

    def _floor(self):
        col = "#232a34"
        for i in range(-5, 6):
            self.line((i, -4, FLOOR_Z), (i, 4, FLOOR_Z), col)
        for j in range(-4, 5):
            self.line((-5, j, FLOOR_Z), (5, j, FLOOR_Z), col)

    def _controller(self, snap, pad, style):
        q = snap["q"]; R = qmat(q)
        vib = snap["vib"]
        shake = 0.30
        pos = tuple(self.CTRL_POS[i] + max(-0.8, min(0.8, vib[i] * shake)) for i in range(3))

        single = style & (0b11000)         # Joy-Con L (bit3) / R (bit4)
        if style & 0b01000:   side, body = "#00c3e3", (0.28, 0.75, 0.14)
        elif style & 0b10000: side, body = "#ff4554", (0.28, 0.75, 0.14)
        else:                 side, body = "#5a6678", (1.15, 0.52, 0.14)
        hx, hy, hz = body

        # floor shadow (does not shake in z, follows x/y)
        sh = []
        for sx, sy_ in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            wv = mvec(R, (sx * hx, sy_ * hy, 0))
            sh += list(self.proj((pos[0] + wv[0], pos[1] + wv[1], FLOOR_Z)))
        self.create_polygon(*sh, fill="#0c0f13", outline="")

        # world axes
        for i, c in enumerate(AXIS_COL):
            e = [0, 0, 0]; e[i] = 1.5
            self.arrow(pos, (pos[0] + e[0], pos[1] + e[1], pos[2] + e[2]), mix(BG, c, 0.55), 1)

        top_visible, top_pts = False, None
        for normal, corners in FACES:
            wn = mvec(R, normal)
            wc = [mvec(R, (cx_ * hx, cy_ * hy, cz_ * hz)) for cx_, cy_, cz_ in corners]
            pts = [self.proj((pos[0] + v[0], pos[1] + v[1], pos[2] + v[2])) for v in wc]
            area = sum(pts[i][0] * pts[(i + 1) % 4][1] - pts[(i + 1) % 4][0] * pts[i][1] for i in range(4))
            if area >= 0:                   # back face (screen y is down -> visible faces are negative)
                continue
            lit = 0.45 + 0.55 * max(0.0, wn[0] * LIGHT[0] + wn[1] * LIGHT[1] + wn[2] * LIGHT[2])
            if normal == (0, 0, 1):
                base = "#2b3340"
                top_visible, top_pts = True, pts
            elif normal == (0, 0, -1):
                base = "#1d222a"
            else:
                base = side
            self.create_polygon(*[c for p in pts for c in p], fill=shade(base, lit), outline="#0b0e12")

        if top_visible:
            self._decals(snap, pad, R, pos, body, single)

        # vibration + gravity arrows at the controller
        m = norm(vib)
        if m > 0.02:
            L = min(2.6, m * 1.6)
            self.arrow(pos, tuple(pos[i] + vib[i] / m * L for i in range(3)), "#ffa94d", 3)
        up = (0, 0, -0.9)
        self.arrow(pos, (pos[0], pos[1], pos[2] - 0.9), "#4b8be6", 2)
        self.label((self.CTRL_POS[0], self.CTRL_POS[1], 1.9), "Orientation + shake", "#cbd5e1")

    def _decals(self, snap, pad, R, pos, body, single):
        hx, hy, hz = body
        z = hz + 0.005
        lx, ly, rx, ry = pad

        def poly(cx_, cy_, r, col, n=10):
            pts = []
            for k in range(n):
                a = TAU * k / n
                v = mvec(R, (cx_ + r * math.cos(a), cy_ + r * math.sin(a), z))
                pts += list(self.proj((pos[0] + v[0], pos[1] + v[1], pos[2] + v[2])))
            self.create_polygon(*pts, fill=col, outline="#0b0e12")

        if single:
            poly(0, hy * 0.35 + ly * 0.12, 0.13, "#111418")
            return
        poly(-hx * 0.55 + lx * 0.12, hy * 0.20 + ly * 0.12, 0.17, "#111418")
        poly(hx * 0.18 + rx * 0.12, -hy * 0.38 + ry * 0.12, 0.17, "#111418")
        bx, by = hx * 0.62, hy * 0.25
        for dx, dy, bit in ((0.15, 0, 0), (0, -0.15, 1), (0, 0.15, 2), (-0.15, 0, 3)):
            on = pad[4] & (1 << bit)
            poly(bx + dx, by + dy, 0.065, "#3fb950" if on else "#47505e", 8)

    def _vib_cube(self, snap):
        c = self.CUBE_POS; H = self.CUBE_HALF
        corners = [(c[0] + sx * H, c[1] + sy * H, c[2] + sz * H)
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        edges = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]
        for a, b in edges:
            self.line(corners[a], corners[b], "#2f3846")
        for i, col in enumerate(AXIS_COL):
            lo = list(c); hi = list(c); lo[i] -= H; hi[i] += H
            self.line(tuple(lo), tuple(hi), mix(BG, col, 0.6))
        for i, nm in enumerate("XYZ"):
            e = list(c); e[i] += H + 0.25
            self.label(tuple(e), nm, AXIS_COL[i])

        k = H / self.CUBE_RANGE_G
        pts = []
        for v in snap["trail"]:
            pts.append(tuple(c[i] + max(-H, min(H, v[i] * k)) for i in range(3)))
        n = len(pts)
        for i in range(1, n):
            t = i / n
            self.line(pts[i - 1], pts[i], mix("#2a2118", "#ffa94d", t ** 1.5), 1 + int(2 * t))
        if pts:
            head = pts[-1]
            # drop lines onto the cube walls for depth perception
            self.line(head, (head[0], head[1], c[2] - H), "#3b4452", 1, dash=(2, 3))
            self.line(head, (head[0], c[1] - H, head[2]), "#3b4452", 1, dash=(2, 3))
            self.line(head, (c[0] - H, head[1], head[2]), "#3b4452", 1, dash=(2, 3))
            x, y = self.proj(head)
            self.create_oval(x - 5, y - 5, x + 5, y + 5, fill="#ffd8a8", outline="#ffa94d")
        self.label((c[0], c[1], c[2] + H + 0.6), f"Vibration (±{self.CUBE_RANGE_G:.0f} G)", "#cbd5e1")

    def _hud(self, snap, w, h):
        mag, peak = snap["mag"], snap["peak"]
        self.create_text(10, 10, anchor="nw", fill="#cbd5e1", font=("Consolas", 10),
                         text=f"vibration {mag:5.2f} G   peak {peak:5.2f} G")
        bw = min(220, w - 20)
        self.create_rectangle(10, 30, 10 + bw, 40, fill="#1c222b", outline="")
        fill = bw * min(1.0, mag / 1.5)
        col = "#3fb950" if mag < 0.3 else "#ffa94d" if mag < 0.9 else "#e64b4b"
        self.create_rectangle(10, 30, 10 + fill, 40, fill=col, outline="")
        self.create_rectangle(10 + bw * min(1.0, peak / 1.5) - 1, 28, 10 + bw * min(1.0, peak / 1.5) + 1, 42,
                              fill="#e5e7eb", outline="")
        self.create_text(w - 10, h - 8, anchor="se", fill="#6b7686", font=("Segoe UI", 8),
                         text="drag = orbit · wheel = zoom · double-click = reset view")
