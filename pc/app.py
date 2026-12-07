#!/usr/bin/env python3
"""padstream PC app: live viewer for Switch controller data (UDP). Stdlib only (Tkinter)."""
import csv, json, os, socket, threading, time, tkinter as tk
from collections import deque
from tkinter import ttk, filedialog, messagebox
from sim3d import Fusion, Scene3D, Simulator

PORT = 9000
HELLO = b"PADSTREAM-HELLO"
SETTINGS = os.path.join(os.path.expanduser("~"), ".padstream.json")
BUTTONS = [("A",0),("B",1),("X",2),("Y",3),("L",6),("R",7),("ZL",8),("ZR",9),
           ("+",10),("-",11),("LS",4),("RS",5),("◄",12),("▲",13),("►",14),("▼",15)]
STYLES = [(0,"Pro/FullKey"),(1,"Handheld"),(2,"Joy-Con pair"),(3,"Joy-Con L"),(4,"Joy-Con R")]
COLORS = ("#e64b4b", "#3fb950", "#4b8be6")  # x, y, z


class Receiver(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.5)
        self.lock = threading.Lock()
        self.latest = {}                      # pad -> (packet, rx_time)
        self.hist = {}                        # pad -> deque of (acc, gyr)
        self.fusion = {}                      # pad -> Fusion (orientation + vibration)
        self.count = 0
        self.src = None
        self.rec = None                       # (writer, filehandle)
        self.running = True
        self.target = None                    # Switch IP string
        self.last_hello = 0.0

    def run(self):
        while self.running:
            if self.target and time.time() - self.last_hello >= 1.0:
                try:
                    self.sock.sendto(HELLO, (self.target, PORT))
                except OSError:
                    pass
                self.last_hello = time.time()
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                p = json.loads(data)
                pad = p["pad"]
            except (ValueError, KeyError):
                continue
            self.ingest(p, addr[0])

    def ingest(self, p, src):
        pad = p["pad"]
        now = time.time()
        with self.lock:
            self.latest[pad] = (p, now)
            self.count += 1
            self.src = src
            if p["imu"]:
                s0 = p["imu"][0]
                h = self.hist.setdefault(pad, deque(maxlen=200))
                h.append((s0["acc"], s0["gyr"]))
                fu = self.fusion.setdefault(pad, Fusion())
                fu.update(s0["acc"], s0["gyr"], s0.get("dt", 16666667) / 1e9)
            if self.rec:
                for s in p["imu"]:
                    self.rec[0].writerow([p["t"], pad, p["buttons"], p["lx"], p["ly"], p["rx"], p["ry"],
                                          s["s"], s["n"], s["dt"], *s["acc"], *s["gyr"], *s["ang"]])

    def start_rec(self, path):
        fh = open(path, "w", newline="")
        w = csv.writer(fh)
        w.writerow(["t_ms","pad","buttons","lx","ly","rx","ry","sensor","n","dt",
                    "ax","ay","az","gx","gy","gz","angx","angy","angz"])
        with self.lock:
            self.rec = (w, fh)

    def stop_rec(self):
        with self.lock:
            rec, self.rec = self.rec, None
        if rec:
            rec[1].close()

    def stop(self):
        self.running = False
        self.stop_rec()
        self.sock.close()


class App(tk.Tk):
    def __init__(self, rx):
        super().__init__()
        self.rx = rx
        self.title("padstream")
        self.geometry("900x780")
        self.last_count, self.last_t, self.rate = 0, time.time(), 0.0

        top = ttk.Frame(self, padding=8); top.pack(fill="x")
        ttk.Label(top, text="Switch IP:").pack(side="left")
        self.ip_var = tk.StringVar(value=self.load_ip())
        self.ip_entry = ttk.Entry(top, textvariable=self.ip_var, width=16)
        self.ip_entry.pack(side="left", padx=4)
        self.ip_entry.bind("<Return>", lambda e: self.toggle_connect())
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left")
        self.rec_btn = ttk.Button(top, text="● Record CSV", command=self.toggle_rec)
        self.rec_btn.pack(side="right")
        self.sim = None
        self.sim_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(top, text="Simulate", variable=self.sim_var, command=self.toggle_sim).pack(side="right", padx=8)
        self.pad_var = tk.StringVar(value="Pad 1")
        ttk.Combobox(top, textvariable=self.pad_var, width=7, state="readonly",
                     values=[f"Pad {i+1}" for i in range(4)]).pack(side="right", padx=8)

        self.status = ttk.Label(self, text="Waiting for data...", padding=(8, 0)); self.status.pack(anchor="w")

        nb = ttk.Notebook(self); nb.pack(fill="both", expand=True)
        dash = ttk.Frame(nb); nb.add(dash, text="Dashboard")
        tab3d = ttk.Frame(nb); nb.add(tab3d, text="3D view")
        bar = ttk.Frame(tab3d, padding=(8, 6)); bar.pack(fill="x")
        ttk.Button(bar, text="Reset orientation", command=self.reset_orientation).pack(side="left")
        self.shake_btn = ttk.Button(bar, text="Shake! (simulation)", command=self.shake_sim, state="disabled")
        self.shake_btn.pack(side="left", padx=8)
        self.scene = Scene3D(tab3d); self.scene.pack(fill="both", expand=True)

        mid = ttk.Frame(dash, padding=8); mid.pack(fill="x")
        self.sticks = []
        for name in ("Left stick", "Right stick"):
            f = ttk.LabelFrame(mid, text=name); f.pack(side="left", padx=6)
            c = tk.Canvas(f, width=130, height=130, highlightthickness=0); c.pack(padx=4, pady=4)
            c.create_oval(5, 5, 125, 125); c.create_line(65, 5, 65, 125, fill="#bbb"); c.create_line(5, 65, 125, 65, fill="#bbb")
            dot = c.create_oval(60, 60, 70, 70, fill="#4b8be6", outline="")
            self.sticks.append((c, dot))

        bf = ttk.LabelFrame(mid, text="Buttons"); bf.pack(side="left", padx=6, fill="y")
        self.btn_labels = []
        for i, (name, bit) in enumerate(BUTTONS):
            l = tk.Label(bf, text=name, width=4, relief="groove", bg="#eee")
            l.grid(row=i // 4, column=i % 4, padx=2, pady=2)
            self.btn_labels.append((l, bit))

        self.imu_text = tk.StringVar()
        ttk.Label(dash, textvariable=self.imu_text, font=("Consolas", 10), padding=8, justify="left").pack(anchor="w")

        self.graphs = []
        for title in ("Accelerometer (G)", "Gyroscope (rev/s, 1.0 = 360°/s)"):
            f = ttk.LabelFrame(dash, text=title); f.pack(fill="both", expand=True, padx=8, pady=4)
            c = tk.Canvas(f, height=110, bg="white", highlightthickness=0); c.pack(fill="both", expand=True)
            self.graphs.append(c)

        self.protocol("WM_DELETE_WINDOW", self.close)
        self.after(33, self.refresh)
        if self.ip_var.get():
            self.after(300, self.toggle_connect)

    @staticmethod
    def load_ip():
        try:
            with open(SETTINGS) as f:
                return json.load(f).get("switch_ip", "")
        except (OSError, ValueError):
            return ""

    def toggle_connect(self):
        if self.rx.target:
            self.rx.target = None
            self.conn_btn.config(text="Connect"); self.ip_entry.config(state="normal")
            return
        ip = self.ip_var.get().strip()
        try:
            socket.inet_aton(ip)
        except OSError:
            messagebox.showerror("Invalid IP", "Enter the Switch IP shown on its screen, e.g. 192.168.1.42")
            return
        try:
            with open(SETTINGS, "w") as f:
                json.dump({"switch_ip": ip}, f)
        except OSError:
            pass
        self.rx.last_hello = 0.0
        self.rx.target = ip
        self.conn_btn.config(text="Disconnect"); self.ip_entry.config(state="disabled")

    def toggle_sim(self):
        if self.sim_var.get():
            with self.rx.lock:
                self.rx.latest.clear(); self.rx.hist.clear(); self.rx.fusion.clear()
            self.pad_var.set("Pad 1")
            self.sim = Simulator(self.rx.ingest, hz=60)
            self.rx.src = "simulator"
            self.sim.start()
            self.shake_btn.config(state="normal")
        else:
            if self.sim:
                self.sim.stop(); self.sim = None
            self.shake_btn.config(state="disabled")

    def shake_sim(self):
        if self.sim:
            self.sim.shake()

    def reset_orientation(self):
        pad = int(self.pad_var.get().split()[1]) - 1
        with self.rx.lock:
            fu = self.rx.fusion.get(pad)
            if fu:
                fu.reset()

    def toggle_rec(self):
        if self.rx.rec:
            self.rx.stop_rec(); self.rec_btn.config(text="● Record CSV")
        else:
            path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
            if path:
                try:
                    self.rx.start_rec(path); self.rec_btn.config(text="■ Stop recording")
                except OSError as e:
                    messagebox.showerror("Error", str(e))

    def draw_graph(self, canvas, series, fixed=None):
        canvas.delete("all")
        w, h = canvas.winfo_width(), canvas.winfo_height()
        if w < 10 or not series:
            return
        vmax = fixed or max(0.5, max(abs(v) for s in series for v in s))
        canvas.create_line(0, h / 2, w, h / 2, fill="#ccc")
        canvas.create_text(4, 8, text=f"±{vmax:.2f}", anchor="w", fill="#888")
        n = len(series[0])
        for axis in range(3):
            pts = []
            for i, v in enumerate(series[axis] if n else []):
                pts += [i * w / 200, h / 2 - (v / vmax) * (h / 2 - 4)]
            if len(pts) >= 4:
                canvas.create_line(*pts, fill=COLORS[axis])

    def refresh(self):
        pad = int(self.pad_var.get().split()[1]) - 1
        now = time.time()
        with self.rx.lock:
            entry = self.rx.latest.get(pad)
            hist = list(self.rx.hist.get(pad, []))
            count, src = self.rx.count, self.rx.src
            fu = self.rx.fusion.get(pad)
            snap = fu.snapshot() if fu else None
        if now - self.last_t >= 1:
            self.rate = (count - self.last_count) / (now - self.last_t)
            self.last_count, self.last_t = count, now

        if not entry:
            if self.rx.target:
                self.status.config(text=f"Connecting to {self.rx.target} ... open padstream on the Switch (and move a controller)")
            else:
                self.status.config(text="Enter the Switch IP and click Connect (or tick Simulate)")
            self.scene.render(None, None, 0)
        else:
            p, t = entry
            age = now - t
            style = ", ".join(n for b, n in STYLES if p["style"] & (1 << b)) or "?"
            self.status.config(text=f"{'SIMULATION  |  ' if self.sim else ''}{style}  |  from {src}  |  {self.rate:.0f} pkt/s total  |  "
                                    f"{'LIVE' if age < 1 else f'no data for {age:.0f}s'}")
            for (c, dot), (x, y) in zip(self.sticks, ((p["lx"], p["ly"]), (p["rx"], p["ry"]))):
                cx, cy = 65 + x / 32767 * 55, 65 - y / 32767 * 55
                c.coords(dot, cx - 5, cy - 5, cx + 5, cy + 5)
            for l, bit in self.btn_labels:
                l.config(bg="#3fb950" if p["buttons"] & (1 << bit) else "#eee")
            lines = []
            for s in p["imu"]:
                lines.append(f"sensor {s['s']}: acc {s['acc'][0]:+.3f} {s['acc'][1]:+.3f} {s['acc'][2]:+.3f}"
                             f" | gyr {s['gyr'][0]:+.3f} {s['gyr'][1]:+.3f} {s['gyr'][2]:+.3f}"
                             f" | ang {s['ang'][0]:+.2f} {s['ang'][1]:+.2f} {s['ang'][2]:+.2f}")
            self.imu_text.set("\n".join(lines) or "no IMU data")
            self.draw_graph(self.graphs[0], [[a[i] for a, _ in hist] for i in range(3)], fixed=3.0)
            self.draw_graph(self.graphs[1], [[g[i] for _, g in hist] for i in range(3)])
            self.scene.render(snap, (p["lx"] / 32767, p["ly"] / 32767, p["rx"] / 32767, p["ry"] / 32767, p["buttons"]),
                              p["style"])
        self.after(33, self.refresh)

    def close(self):
        if self.sim:
            self.sim.stop()
        self.rx.stop(); self.destroy()


if __name__ == "__main__":
    try:
        rx = Receiver(PORT)
    except OSError as e:
        raise SystemExit(f"Cannot bind UDP {PORT}: {e} (is another receiver running?)")
    rx.start()
    App(rx).mainloop()
