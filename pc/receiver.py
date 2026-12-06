#!/usr/bin/env python3
"""Receives padstream UDP packets from the Switch and prints/logs them."""
import argparse, csv, json, socket, time

BUTTONS = ["A","B","X","Y","StickL","StickR","L","R","ZL","ZR","Plus","Minus",
           "Left","Up","Right","Down"]

def decode_buttons(mask):
    return [n for i, n in enumerate(BUTTONS) if mask & (1 << i)]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("switch_ip", help="IP shown on the Switch screen")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--csv", help="log IMU samples to this CSV file")
    ap.add_argument("--every", type=int, default=10, help="print every Nth packet")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(0.5)
    print(f"Listening on UDP {args.port} ...")

    writer = None
    if args.csv:
        fh = open(args.csv, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["t_ms","pad","sensor","n","dt","ax","ay","az","gx","gy","gz","angx","angy","angz"])

    count, t0 = 0, time.time()
    last_hello = 0.0
    while True:
        if time.time() - last_hello >= 1.0:
            sock.sendto(b"PADSTREAM-HELLO", (args.switch_ip, args.port))
            last_hello = time.time()
        try:
            data, _ = sock.recvfrom(2048)
        except socket.timeout:
            continue
        try:
            p = json.loads(data)
        except json.JSONDecodeError:
            continue
        count += 1
        if writer:
            for s in p["imu"]:
                writer.writerow([p["t"], p["pad"], s["s"], s["n"], s["dt"], *s["acc"], *s["gyr"], *s["ang"]])
        if count % args.every == 0:
            rate = count / (time.time() - t0)
            imu = p["imu"][0] if p["imu"] else None
            print(f"[{rate:5.1f} pkt/s] pad{p['pad']} btn={decode_buttons(p['buttons'])} "
                  f"L=({p['lx']},{p['ly']}) R=({p['rx']},{p['ry']})")
            if imu:
                print(f"    acc={imu['acc']} gyr={imu['gyr']}")

if __name__ == "__main__":
    main()
