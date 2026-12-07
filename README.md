# padstream 3D

**Standalone Switch homebrew (no PC needed):** `source/main.c` + `source/core3d.h` render your controller's
motion and vibration as a live 3D simulation on the Switch screen (software renderer, 1280x720).
Build with `make`, copy `padstream.nro` to `sdmc:/switch/`, launch from the Homebrew Menu.

| Button | Action |
|---|---|
| D-pad | orbit camera |
| ZL / ZR | zoom out / in |
| Y | calibrate: lay the controller flat, screen up, press Y (fixes "up"; saved to `sdmc:/config/padstream/cal.bin`) |
| X | swap left/right (180° turn; saved) |
| B | reset yaw |
| A | shake (simulation mode) |
| L | toggle simulation / live |
| + | quit |

The original PC streamer (UDP to `pc/`) is kept in `legacy/stream_main.c`; swap it in as `source/main.c` to use it.

# padstream (original description)

Nintendo Switch homebrew (`.nro`) that streams all controller data — buttons, both sticks,
accelerometer, gyroscope and orientation angle — to a PC as JSON over UDP. A Python script receives it.

> Transport is Wi-Fi/UDP, not Bluetooth: homebrew has no usable Bluetooth socket API
> (the radio is owned by the system for the controllers).

## Layout
```
Makefile                 devkitPro / libnx build
source/main.c            Switch app
pc/app.py                PC GUI viewer: sticks, buttons, IMU graphs, 3D view, simulator, CSV recording (Tkinter)
pc/sim3d.py              3D renderer, orientation/vibration fusion, controller simulator (stdlib only)
pc/receiver.py           PC console receiver (stdlib only)
.github/workflows/       CI build -> downloadable padstream.nro
```

## Build
Install [devkitPro](https://devkitpro.org/wiki/Getting_Started) with the `switch-dev` group, then:
```
make
```
Or push to GitHub and grab `padstream.nro` from the Actions artifacts.

## Use
1. Copy `padstream.nro` to `sdmc:/switch/` and launch it from the Homebrew Menu. The screen shows the Switch's IP.
2. On the PC run `python pc/app.py` (GUI), type the Switch IP and click **Connect**
   (or `python pc/receiver.py <switch-ip>` for a console view; options: `--every N`, `--csv file.csv`).
   The IP is remembered for next time. Allow the Windows firewall prompt if it appears.
3. Press **+** on the Switch to quit.

### Real 3D viewer (WebGL)
`python pc/web3d.py <switch-ip>` then open http://localhost:8000 and click **Live from Switch**. It is a true three.js scene
(lit, shadowed Switch model, orbit camera, spring-mass shake simulation, 3D vibration trail). Needs internet once per
load for three.js from a CDN. **Simulation** mode needs no Switch.
- **Calibrate: flat, screen up**: lay the controller flat with the screen up and click. This fixes "up" whatever axis
  convention your device reports. **Swap left/right** turns the model 180° if sideways is reversed. Both are remembered.

### Lightweight Tk 3D tab (older)
(the canvas-based preview inside `pc/app.py`; it has no calibration)
The **3D view** tab (in `pc/app.py`) shows two things, both drag-to-orbit / wheel-to-zoom / double-click-to-reset:
- **Orientation + shake**: a 3D controller driven by the IMU (gyro integrated and corrected by gravity, Mahony filter).
  Sticks and A/B/X/Y light up live. The model physically jitters with vibration; an orange arrow shows the vibration
  vector and a blue arrow shows gravity.
- **Vibration cube**: the high-pass-filtered accelerometer (gravity and slow motion removed) plotted as a fading 3D
  trail in a ±2 G cube, with a live magnitude/peak bar.

Tick **Simulate** to drive everything with a built-in virtual controller (no Switch needed). It tumbles slowly and
shakes in bursts; **Shake!** triggers one on demand. **Reset orientation** re-zeros the model (yaw has no magnetometer
reference, so it slowly drifts; tilt does not).

How it works: the PC sends a small hello packet to the Switch (UDP 9000) every second; the Switch streams
controller data back to whoever said hello, and stops 5 s after the last hello. No config files are needed.

## Packet format (one UDP datagram per controller per frame, ~60 Hz)
```json
{"t": 123456, "pad": 0, "style": 3, "buttons": 4096,
 "lx": 0, "ly": 0, "rx": 0, "ry": 0,
 "imu": [{"s": 0, "n": 1234, "dt": 5000000,
          "acc": [0.0, 0.0, 1.0], "gyr": [0.0, 0.0, 0.0], "ang": [0.0, 0.0, 0.0]}]}
```
- `t` ms since boot, `pad` 0–3, `style` = libnx `HidNpadStyleTag` bitmask
- `buttons` = libnx `HidNpadButton` bitmask (bit 0 A, 1 B, 2 X, 3 Y, 4 L-stick, 5 R-stick, 6 L, 7 R, 8 ZL, 9 ZR, 10 +, 11 −, 12–15 D-pad L/U/R/D)
- sticks are ±32767
- `imu.s`: 0 full-key/Pro, 1/2 dual Joy-Con L/R, 3 single left, 4 single right, 5 handheld
- `acc` in G, `gyr` in rev/s (1.0 = 360°/s), `n`/`dt` = sample counter / delta time (ns) to detect dropped samples

## Known limitations
- Only the newest IMU sample per frame is sent.
- Handheld mode uses one sensor handle.
- Untested on hardware as shipped — issues and PRs welcome.

## License
MIT
