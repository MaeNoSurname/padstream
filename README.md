# padstream

Nintendo Switch homebrew (`.nro`) that streams all controller data — buttons, both sticks,
accelerometer, gyroscope and orientation angle — to a PC as JSON over UDP. A Python script receives it.

> Transport is Wi-Fi/UDP, not Bluetooth: homebrew has no usable Bluetooth socket API
> (the radio is owned by the system for the controllers).

## Layout
```
Makefile                 devkitPro / libnx build
source/main.c            Switch app
pc/receiver.py           PC receiver (stdlib only)
config/target.txt.example
.github/workflows/       CI build -> downloadable padstream.nro
```

## Build
Install [devkitPro](https://devkitpro.org/wiki/Getting_Started) with the `switch-dev` group, then:
```
make
```
Or push to GitHub and grab `padstream.nro` from the Actions artifacts.

## Use
1. Copy `padstream.nro` to `sdmc:/switch/`.
2. Create `sdmc:/config/padstream/target.txt` containing your PC's LAN IP (see `config/target.txt.example`).
3. On the PC: `python pc/receiver.py` (options: `--port`, `--every N`, `--csv file.csv`). Allow UDP 9000 in your firewall.
4. Launch padstream from the Homebrew Menu. Press **+** to quit.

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
