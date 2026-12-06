#!/usr/bin/env python3
import argparse
import os
import sys
import time

from pluto_swarm_bridge import msp_auth
from pluto_swarm_bridge.pluto_msp import MSP_ANALOG, MSP_RC, PlutoLink, msp_frame

MSP_ACC_CALIBRATION = 205
DEFAULT_YAML = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                             "..", "config", "drones.yaml"))


def _load_drones_no_ros(path):
    import yaml
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    return [{"name": str(d["name"]), "ip": str(d["ip"]), "port": int(d.get("port", 23)),
             "trim_roll": int(d.get("trim_roll", 0)), "trim_pitch": int(d.get("trim_pitch", 0))}
            for d in cfg.get("drones") or [] if d.get("ip")]


def fmt(v, spec):
    return format(v, spec) if v is not None else "?".rjust(len(format(0, spec)))


def line(link):
    t, st = link.get_telemetry()
    age = time.monotonic() - st if st else float("inf")
    if not link.connected or age > 1.0:
        return f"{link.name:8s} {link.ip:15s}  NO TELEMETRY (connected={link.connected})"
    acc, gyro = t.get("acc"), t.get("gyro")
    aux4 = t.get("rc_echo", [None] * 8)[7]
    return (f"{link.name:8s} {link.ip:15s}  r={fmt(t.get('roll_deg'), '6.1f')} "
            f"p={fmt(t.get('pitch_deg'), '6.1f')} hdg={fmt(t.get('heading_deg'), '4.0f')} "
            f"alt={fmt(t.get('alt_cm'), '5d')}cm "
            f"acc_z={fmt(acc[2] if acc else None, '5d')} gyro_z={fmt(gyro[2] if gyro else None, '5d')} "
            f"vbat_raw={t.get('vbat_raw', '?')} aux4_echo={aux4 if aux4 is not None else '?'} "
            f"age={age * 1000:.0f}ms")


def calibrate_acc(drones, key_file=msp_auth.DEFAULT_KEY_FILE):
    print("Accelerometer calibration: drones LEVEL and STILL on the floor, disarmed, props off.")
    for d in drones:
        try:
            s = msp_auth.SignedSocket.connect(d["ip"], d["port"], msp_auth.key_from_path(key_file), timeout=3.0)
            try:
                s.sendall(msp_frame(MSP_ACC_CALIBRATION))
                time.sleep(0.2)
            finally:
                s.close()
            print(f"  {d['name']:8s} {d['ip']}: MSP_ACC_CALIBRATION sent")
        except (OSError, msp_auth.AuthError) as e:
            print(f"  {d['name']:8s} {d['ip']}: FAILED ({e})")
    print("  keep them still ~5 s ...")
    time.sleep(5.0)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Props-off MSP link check for Plutos (never arms).")
    ap.add_argument("ips", nargs="*", help="drone IPs (or use --file)")
    ap.add_argument("--file", help=f"drones.yaml (default when no IPs: {DEFAULT_YAML})")
    ap.add_argument("--only", nargs="+", metavar="NAME", help="only these drone names from the file")
    ap.add_argument("--calibrate-acc", action="store_true",
                    help="first send MSP_ACC_CALIBRATION: drone level and still on the floor, disarmed")
    ap.add_argument("--port", type=int, default=23)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--auth-key", default=msp_auth.DEFAULT_KEY_FILE, help="team key ( '' = unsigned firmware )")
    a = ap.parse_args(argv)
    if a.file or not a.ips:
        drones = _load_drones_no_ros(a.file or DEFAULT_YAML)
        if a.only:
            missing = set(a.only) - {d["name"] for d in drones}
            if missing:
                sys.exit(f"not in {a.file or DEFAULT_YAML} (or no ip yet): {sorted(missing)}")
            drones = [d for d in drones if d["name"] in a.only]
    else:
        drones = [{"name": f"pluto_{i + 1}", "ip": ip, "port": a.port, "trim_roll": 0, "trim_pitch": 0}
                  for i, ip in enumerate(a.ips)]
    if not drones:
        sys.exit("give IPs or --file")
    if a.calibrate_acc:
        calibrate_acc(drones, a.auth_key)
    links = [PlutoLink(d["name"], d["ip"], d["port"], trims=(d["trim_pitch"], d["trim_roll"]),
                       slow_polls=(MSP_ANALOG, MSP_RC), slow_every=5, log=print, key_file=a.auth_key) for d in drones]
    for link in links:
        link.start()
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.seconds:
            time.sleep(0.5)
            print("-" * 100)
            for link in links:
                print(line(link))
    except KeyboardInterrupt:
        pass
    finally:
        for link in links:
            link.stop(land=False)


if __name__ == "__main__":
    main()
