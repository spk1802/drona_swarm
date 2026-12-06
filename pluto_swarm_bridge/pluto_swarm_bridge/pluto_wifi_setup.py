#!/usr/bin/env python3
import argparse
import ipaddress
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

DRONE_AP_IP = "192.168.4.1"
DEFAULT_YAML = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                             "..", "config", "drones.yaml"))
MODE_NAMES = {"1": "STA", "2": "AP", "3": "STA+AP"}


def load_passwords(path):
    import yaml
    pw_file = os.path.join(os.path.dirname(os.path.abspath(path)), "ap_passwords.yaml")
    if not os.path.exists(pw_file):
        return {}
    with open(pw_file) as f:
        return {str(k): str(v) for k, v in (yaml.safe_load(f) or {}).items()}


def load_router(path):
    import yaml
    if not os.path.exists(path):
        return None
    with open(path) as f:
        r = (yaml.safe_load(f) or {}).get("router")
    return str(r) if r else None


def load_drones(path):
    import yaml
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    passwords = load_passwords(path)
    out = []
    for d in cfg.get("drones") or []:
        ssid = str(d["ap_ssid"]) if d.get("ap_ssid") and "xxx" not in str(d["ap_ssid"]) else None
        out.append({"name": str(d["name"]).strip("/"),
                    "ip": str(d["ip"]) if d.get("ip") else None,
                    "port": int(d.get("port", 23)),
                    "ap_ssid": ssid,
                    "ap_password": str(d["ap_password"]) if d.get("ap_password") else passwords.get(ssid)})
    return out


def write_ips(path, found):
    with open(path) as f:
        lines = f.read().split("\n")
    for i, line in enumerate(lines):
        m = re.match(r"(\s*-\s*\{\s*name:\s*)([\w/]+)(.*)", line)
        if not m or m.group(2).strip("/") not in found:
            continue
        ip, rest = found[m.group(2).strip("/")], m.group(3)
        if re.search(r"\bip:\s*[^,}]*", rest):
            rest = re.sub(r"\bip:\s*[^,}]*", f"ip: {ip}", rest, count=1)
        elif re.search(r"\bap_ssid:\s*[^,}]*,", rest):
            rest = re.sub(r"(\bap_ssid:\s*[^,}]*,)", rf"\1 ip: {ip},", rest, count=1)
        else:
            rest = f", ip: {ip}" + rest
        lines[i] = m.group(1) + m.group(2) + rest
    with open(path, "w") as f:
        f.write("\n".join(lines))


def nmcli(*args, timeout=40, check=True):
    r = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=timeout)
    if check and r.returncode != 0:
        raise RuntimeError(" ".join((r.stderr or r.stdout).split()))
    return r.stdout


def _split(line):
    return [p.replace("\\:", ":") for p in re.split(r"(?<!\\):", line)]


def wifi_device(prefer=None):
    for line in nmcli("-t", "-f", "DEVICE,TYPE", "device").splitlines():
        dev, typ = _split(line)[:2]
        if typ == "wifi" and (prefer is None or dev == prefer):
            return dev
    raise RuntimeError("no Wi-Fi device found (nmcli device)")


def active_connection(dev):
    for line in nmcli("-t", "-f", "DEVICE,CONNECTION", "device").splitlines():
        d, con = _split(line)[:2]
        if d == dev:
            return con or None
    return None


def profiles_for(ssid):
    out = []
    for line in nmcli("-t", "-f", "UUID,TYPE,TIMESTAMP", "connection", "show").splitlines():
        uuid, typ, ts = _split(line)[:3]
        if typ == "802-11-wireless" and \
                nmcli("-g", "802-11-wireless.ssid", "connection", "show", "uuid", uuid).strip() == ssid:
            out.append((int(ts or 0), uuid))
    return [u for _, u in sorted(out, reverse=True)]


def scan(dev, rescan=True):
    if rescan:
        nmcli("device", "wifi", "rescan", "ifname", dev, check=False)
        time.sleep(2.5)
    out = {}
    for line in nmcli("-t", "-f", "SSID,BSSID,SIGNAL", "device", "wifi", "list", "ifname", dev).splitlines():
        ssid, bssid, sig = _split(line)[:3]
        if ssid and int(sig or 0) >= out.get(ssid, {}).get("signal", -1):
            out[ssid] = {"signal": int(sig or 0), "bssid": bssid.upper()}
    return out


def _why(err):
    if re.search(r"secrets were required|passwd-file|802-1x supplicant|Timeout expired", err, re.I):
        return "wrong AP password? (" + err + ")"
    return err


def up_uuid(dev, uuid, timeout):
    nmcli("-w", str(timeout), "connection", "up", "uuid", uuid, "ifname", dev, timeout=timeout + 10)


def join_ap(dev, ssid, password=None, timeout=20):
    profiles, err = profiles_for(ssid), "no saved profile and no password in ap_passwords.yaml"
    for uuid in profiles:
        try:
            return up_uuid(dev, uuid, timeout)
        except (RuntimeError, subprocess.TimeoutExpired) as e:
            err = str(e)
    if password:
        try:
            if profiles:
                nmcli("connection", "modify", "uuid", profiles[0],
                      "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", password)
                return up_uuid(dev, profiles[0], timeout)
            return nmcli("-w", str(timeout), "device", "wifi", "connect", ssid, "password", password,
                         "ifname", dev, timeout=timeout + 10)
        except (RuntimeError, subprocess.TimeoutExpired) as e:
            err = str(e)
    raise RuntimeError(_why(err))


def join_connection(dev, name, timeout=30):
    nmcli("-w", str(timeout), "connection", "up", "id", name, "ifname", dev, timeout=timeout + 10)


def port_open(host, port, timeout=1.0):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def wait_port(host, port, timeout):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if port_open(host, port, 1.5):
            return True
        time.sleep(0.5)
    return False


def _clean(raw):
    return "".join(c for c in raw.decode("ascii", "replace") if c.isprintable() or c in "\r\n").strip()


def at(sock, cmd, idle=0.8, total=4.0):
    sock.sendall(cmd.encode() + b"\r\n")
    buf, t_end, last = b"", time.monotonic() + total, time.monotonic()
    sock.settimeout(0.2)
    while time.monotonic() < t_end and (not buf or time.monotonic() - last < idle):
        try:
            chunk = sock.recv(512)
        except socket.timeout:
            continue
        if not chunk:
            break
        buf, last = buf + chunk, time.monotonic()
    return _clean(buf)


def parse_mode(reply):
    m = re.search(r"MODE\D{0,12}([123])\b", reply, re.I) or re.fullmatch(r"\D*([123])\D*", reply)
    return m.group(1) if m else None


def set_mode(host, port, mode="3", force=False, dry_run=False, log=print, sta=None):
    try:
        sock = socket.create_connection((host, port), timeout=5)
    except OSError as e:
        return "fail", f"telnet {host}:{port}: {e}"
    with sock:
        r = at(sock, "+++AT")
        log(f"    +++AT          -> {r!r}")
        if "OK" not in r.upper():
            return "fail", f"no OK to +++AT (got {r!r})"
        sta_note = ""
        if sta:
            ssid, password = sta
            hide = (lambda t: t.replace(password, "***")) if password else (lambda t: t)
            if dry_run:
                log(f"    dry run: would send +++AT STA {ssid} ***")
            else:
                r = at(sock, f"+++AT STA {ssid} {password}")
                log(f"    +++AT STA {ssid} *** -> {hide(r)!r}")
                if "OK" not in r.upper():
                    return "fail", f"no OK to +++AT STA {ssid} (got {hide(r)!r})"
                sta_note = f"router {ssid} stored, "
                force = True
        r = at(sock, "+++AT MODE")
        before = parse_mode(r)
        log(f"    +++AT MODE     -> {r!r}")
        if before == mode and not force:
            return "already", f"{sta_note}mode {mode} ({MODE_NAMES[mode]})"
        if dry_run:
            return "sent", f"dry run: would send +++AT MODE {mode} (now {before or '?'})"
        r = at(sock, f"+++AT MODE {mode}")
        log(f"    +++AT MODE {mode}   -> {r!r}")
        try:
            r2 = at(sock, "+++AT MODE")
        except OSError:
            r2 = ""
        after = parse_mode(r2)
        log(f"    +++AT MODE     -> {r2!r}")
        if after == mode:
            return "ok", f"{sta_note}mode {before or '?'} -> {mode} (read back)"
        if after is not None:
            return "fail", f"mode still {after} after +++AT MODE {mode}"
        return "sent", f"{sta_note}+++AT MODE {mode} sent, reply {r!r} (mode could not be read back)"


def sta_macs(bssid):
    b = bytes.fromhex(bssid.replace(":", ""))
    cands = {b, bytes([b[0] & ~0x02]) + b[1:], b[:5] + bytes([(b[5] - 1) & 0xFF])}
    return {c.hex().upper() for c in cands}


def local_subnet(dev=None):
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show"] + (["dev", dev] if dev else []),
                             capture_output=True, text=True).stdout
    except FileNotFoundError:
        return None
    for line in out.splitlines():
        m = re.search(r"inet (\d+\.\d+\.\d+\.\d+)/(\d+)", line)
        if m and not m.group(1).startswith(("127.", "172.17.")):
            iface = ipaddress.ip_interface(f"{m.group(1)}/{max(int(m.group(2)), 24)}")
            return iface.network, str(iface.ip)
    return None


def neighbours():
    try:
        out = subprocess.run(["ip", "neigh"], capture_output=True, text=True).stdout
    except FileNotFoundError:
        return {}
    return {p[0]: p[p.index("lladdr") + 1].replace(":", "").upper()
            for p in (l.split() for l in out.splitlines()) if "lladdr" in p}


def sweep(net, me, port):
    hosts = [str(h) for h in net.hosts() if str(h) != me]
    with ThreadPoolExecutor(64) as ex:
        return [h for h, ok in zip(hosts, ex.map(lambda h: port_open(h, port, 0.4), hosts)) if ok]


def configure(targets, a):
    dev = wifi_device(a.ifname)
    home = a.router or active_connection(dev)
    if home and home.lower().startswith("pluto"):
        sys.exit(f"laptop is on {home!r}, not the router; pass --router <connection name>")
    print(f"Wi-Fi device {dev}, will return to {home!r} afterwards\n")
    results = {}
    try:
        seen = scan(dev)
        for d in targets:
            ssid = d["ap_ssid"]
            print(f"[{d['name']}] {ssid}")
            if ssid not in seen:
                seen = scan(dev)
            if ssid not in seen:
                results[d["name"]] = ("fail", "AP not visible (drone off, or already STA only?)")
                print(f"    {results[d['name']][1]}\n")
                continue
            d["bssid"] = seen[ssid]["bssid"]
            try:
                join_ap(dev, ssid, d.get("ap_password") or a.ap_password)
                if not wait_port(DRONE_AP_IP, 23, 10):
                    raise RuntimeError(f"joined {ssid} but {DRONE_AP_IP}:23 does not answer")
                results[d["name"]] = set_mode(DRONE_AP_IP, 23, a.mode, a.force, a.dry_run, sta=a.sta_pair)
            except (RuntimeError, subprocess.TimeoutExpired) as e:
                results[d["name"]] = ("fail", str(e))
            print(f"    -> {results[d['name']][0]}: {results[d['name']][1]}\n")
    finally:
        if home:
            print(f"back to {home!r} ...")
            try:
                join_connection(dev, home)
            except (RuntimeError, subprocess.TimeoutExpired) as e:
                print(f"  could not rejoin {home!r}: {e}\n  run: nmcli connection up id '{home}'")
    return results


def find_on_router(drones, wait, skip=()):
    todo = [d for d in drones if d["name"] not in skip and (d["ip"] or d.get("bssid"))]
    if not todo:
        print("no drone to look for (no ip: in drones.yaml and no AP seen)")
        return {}
    sub = local_subnet()
    by_mac = {m: d["name"] for d in todo if d.get("bssid") for m in sta_macs(d["bssid"])}
    print(f"\nwaiting up to {wait:.0f}s for {', '.join(d['name'] for d in todo)} on the router"
          f"{f' ({sub[0]})' if sub else ''}. Power-cycle any drone you just switched to MODE 3 ...")
    found, t_end = {}, time.monotonic() + wait
    while len(found) < len(todo):
        for d in todo:
            if d["name"] not in found and d["ip"] and port_open(d["ip"], d["port"], 1.0):
                found[d["name"]] = d["ip"]
                print(f"  {d['name']:8s} {d['ip']}:{d['port']} is up")
        if by_mac and sub and len(found) < len(todo):
            open_hosts = set(sweep(sub[0], sub[1], 23))
            for ip, mac in neighbours().items():
                name = by_mac.get(mac)
                if name and name not in found and ip in open_hosts:
                    found[name] = ip
                    print(f"  {name:8s} {ip}:23 is up (found by MAC)")
        if time.monotonic() >= t_end:
            break
        time.sleep(1.0)
    return {d["name"]: found.get(d["name"]) for d in todo}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Set Pluto Wi-Fi to MODE 3 (STA+AP) and find them on the router.")
    ap.add_argument("ssids", nargs="*", help="drone AP names (default: ap_ssid of every drone in --file)")
    ap.add_argument("--file", default=DEFAULT_YAML, help=f"drones.yaml (default {DEFAULT_YAML})")
    ap.add_argument("--only", nargs="+", metavar="NAME", help="only these drone names from --file")
    ap.add_argument("--mode", default="3", choices=["1", "2", "3"], help="Wi-Fi mode to set (default 3)")
    ap.add_argument("--check", action="store_true", help="only look for the drones on the router")
    ap.add_argument("--no-check", action="store_true", help="skip the router check afterwards")
    ap.add_argument("--write-ips", action="store_true", help="write found router IPs into --file")
    ap.add_argument("--wait", type=float, default=60.0, help="seconds to wait for drones on the router")
    ap.add_argument("--router", help="nmcli connection to return to (default: the one active now)")
    ap.add_argument("--ifname", help="Wi-Fi device (default: first one)")
    ap.add_argument("--ap-password", help="drone AP password if not in ap_passwords.yaml")
    ap.add_argument("--force", action="store_true", help="send MODE even if the drone already has it")
    ap.add_argument("--dry-run", action="store_true", help="join and read the mode, but don't change it")
    ap.add_argument("--list", action="store_true", help="list visible Pluto APs and exit")
    ap.add_argument("--sta", metavar="SSID", help="new router: send +++AT STA SSID <password> before the mode")
    ap.add_argument("--sta-password", help="router password for --sta (default: ap_passwords.yaml, else prompt)")
    ap.add_argument("--no-sta", action="store_true", help="ignore router: in drones.yaml, only send the mode")
    a = ap.parse_args(argv)
    a.sta_pair = None
    if not a.sta and not a.no_sta:
        a.sta = load_router(a.file)
    if a.sta and not a.check and not a.list:
        if " " in a.sta:
            sys.exit("--sta: the Pluto AT command can't take an SSID with spaces")
        pw = a.sta_password or load_passwords(a.file).get(a.sta)
        if not pw:
            import getpass
            pw = getpass.getpass(f"password for router {a.sta} (not shown): ")
        if " " in pw:
            sys.exit("--sta: the Pluto AT command can't take a password with spaces")
        a.sta_pair = (a.sta, pw)

    have_nmcli = shutil.which("nmcli") is not None
    if not a.check and not have_nmcli:
        sys.exit("nmcli not found: run this on the laptop (host), not in the container. "
                 "Inside the container only --check works.")
    if a.list:
        for ssid, s in sorted(scan(wifi_device(a.ifname)).items()):
            if ssid.lower().startswith("pluto"):
                print(f"{s['signal']:3d}%  {s['bssid']}  {ssid}")
        return 0

    drones = load_drones(a.file) if os.path.exists(a.file) else []
    if a.only:
        missing = set(a.only) - {d["name"] for d in drones}
        if missing:
            sys.exit(f"not in {a.file}: {sorted(missing)}")
        drones = [d for d in drones if d["name"] in a.only]

    results = {}
    if not a.check:
        if a.ssids:
            by_ssid = {d["ap_ssid"]: d for d in drones if d["ap_ssid"]}
            targets = [by_ssid.get(s, {"name": s, "ap_ssid": s, "ip": None, "port": 23}) for s in a.ssids]
        else:
            targets = [d for d in drones if d["ap_ssid"]]
        if not targets:
            sys.exit(f"no drone has ap_ssid in {a.file}; add it, or give AP names (see --list)")
        results = configure(targets, a)
        drones = {d["name"]: d for d in drones + targets}.values()
        drones = list(drones)
    elif have_nmcli:
        try:
            seen = scan(wifi_device(a.ifname))
            for d in drones:
                if d["ap_ssid"] in seen:
                    d["bssid"] = seen[d["ap_ssid"]]["bssid"]
        except (RuntimeError, subprocess.TimeoutExpired):
            pass

    failed = {n for n, (st, _) in results.items() if st == "fail"}
    found = {} if a.no_check or a.dry_run else find_on_router(drones, a.wait, skip=failed)

    print("\n" + "-" * 78)
    yaml_ip = {d["name"]: d["ip"] for d in drones}
    names = list(dict.fromkeys(list(results) + list(found)))
    ok, changed = True, {}
    for n in names:
        st, detail = results.get(n, ("-", ""))
        ip = found.get(n)
        router = ip if ip else ("DOWN" if n in found else "-")
        if ip and ip != yaml_ip.get(n):
            changed[n] = ip
            router += f" (yaml: {yaml_ip.get(n) or 'none'})"
        ok &= st != "fail" and (n not in found or ip is not None)
        print(f"{n:9s} mode: {st:8s} router: {router:30s} {detail}")
    print("-" * 78)
    if changed:
        if a.write_ips:
            write_ips(a.file, changed)
            print(f"wrote {changed} into {a.file}")
        else:
            print("new router IPs (rerun with --write-ips to save, or edit drones.yaml):")
            for n, ip in changed.items():
                print(f"  {n}: ip: {ip}")
    print("all good" if ok else "some drones need attention")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
