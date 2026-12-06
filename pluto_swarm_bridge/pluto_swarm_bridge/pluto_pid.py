#!/usr/bin/env python3
import argparse
import os
import struct
import sys
import time

from pluto_swarm_bridge import msp_auth
from pluto_swarm_bridge.pluto_msp import MspParser, msp_frame

MSP_STATUS = 101
MSP_PID = 112
MSP_SET_PID = 202

PID_NAMES = ['ROLL', 'PITCH', 'YAW', 'ALT', 'POS', 'POSR', 'NAVR', 'LEVEL', 'MAG', 'VEL', 'USER']
PIDLEVEL = PID_NAMES.index('LEVEL')
N_BYTES = 3 * len(PID_NAMES)
LEVEL_P_MIN, LEVEL_P_MAX = 20, 100

DEFAULT_YAML = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                             '..', 'config', 'drones.yaml'))


def load_drones(path, only=None):
    import yaml
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    out = [{'name': str(d['name']), 'ip': str(d['ip']), 'port': int(d.get('port', 23))}
           for d in cfg.get('drones') or [] if d.get('ip')]
    if only:
        missing = set(only) - {d['name'] for d in out}
        if missing:
            raise SystemExit(f'not in {path} (or no ip): {sorted(missing)}')
        out = [d for d in out if d['name'] in only]
    return out


def decode_pid(payload):
    if len(payload) != N_BYTES:
        return None
    return [tuple(payload[3 * i:3 * i + 3]) for i in range(len(PID_NAMES))]


def encode_pid(table):
    return bytes(v for pid in table for v in pid)


def with_level_p(table, p):
    t = [tuple(x) for x in table]
    t[PIDLEVEL] = (int(p), t[PIDLEVEL][1], t[PIDLEVEL][2])
    return t


def armed_from_status(payload):
    if len(payload) < 10:
        return None
    return bool(struct.unpack_from('<I', payload, 6)[0] & 1)


class Msp:

    def __init__(self, ip, port=23, timeout=3.0, key=None, expected_hash=None):
        self.sock = msp_auth.SignedSocket.connect(ip, port, key, expected_hash, timeout=timeout,
                                                  log=lambda m: None)
        self.sock.settimeout(timeout)
        self.timeout = timeout
        self.parser = MspParser()
        self.pending = []

    def close(self):
        self.sock.close()

    def request(self, cmd, payload=b'', want_reply=True):
        self.sock.sendall(msp_frame(cmd, payload))
        if not want_reply:
            return None
        t_end = time.monotonic() + self.timeout
        while time.monotonic() < t_end:
            for c, p in self.pending:
                if c == cmd:
                    self.pending.remove((c, p))
                    return p
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                break
            if not data:
                break
            self.pending += self.parser.feed(data)
        raise TimeoutError(f'no reply to MSP {cmd}')


def fmt_table(table):
    return '  '.join(f'{n}={p}/{i}/{d}' for n, (p, i, d) in zip(PID_NAMES, table))


def run_one(d, level_p=None, force=False, key=None, expected_hash=None):
    name = f"{d['name']:8s} {d['ip']:15s}"
    try:
        m = Msp(d['ip'], d['port'], key=key, expected_hash=expected_hash)
    except msp_auth.AuthError as e:
        print(f'{name} msp-auth handshake failed ({e})')
        return False
    except OSError as e:
        print(f'{name} cannot connect ({e}); is the flight launch / bridge still running?')
        return False
    try:
        table = decode_pid(m.request(MSP_PID))
        if table is None:
            print(f'{name} unexpected MSP_PID reply (not 11 x P/I/D bytes): float PID controller? not touching it')
            return False
        print(f'{name} angle-loop P = {table[PIDLEVEL][0]}   [{fmt_table(table)}]')
        if level_p is None:
            return True
        if not (LEVEL_P_MIN <= level_p <= LEVEL_P_MAX) and not force:
            print(f'{name} refusing level P {level_p}: outside {LEVEL_P_MIN}..{LEVEL_P_MAX} (use --force)')
            return False
        armed = armed_from_status(m.request(MSP_STATUS))
        if armed:
            print(f'{name} drone reports ARMED: not changing gains in flight')
            return False
        if table[PIDLEVEL][0] == level_p:
            print(f'{name} already {level_p}, nothing to do')
            return True
        new = with_level_p(table, level_p)
        m.request(MSP_SET_PID, encode_pid(new), want_reply=False)
        time.sleep(0.1)
        back = decode_pid(m.request(MSP_PID))
        if back != new:
            print(f'{name} READ-BACK MISMATCH: wrote {fmt_table(new)}, drone has '
                  f'{fmt_table(back) if back else back}. Power-cycle the drone to restore the stored gains.')
            return False
        print(f'{name} angle-loop P {table[PIDLEVEL][0]} -> {level_p} (runtime only: back to '
              f'{table[PIDLEVEL][0]} when the battery is unplugged); other gains unchanged')
        return True
    except (OSError, TimeoutError) as e:
        print(f'{name} failed: {e}')
        return False
    finally:
        m.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description='Read the PID table / set the angle-loop P of Plutos at runtime '
                                             '(no EEPROM write, never arms). Stop the flight launch first.')
    ap.add_argument('ips', nargs='*', help='drone IPs (or use --file / --only)')
    ap.add_argument('--file', default=DEFAULT_YAML, help='drones.yaml (default: the bridge config)')
    ap.add_argument('--only', nargs='+', metavar='NAME', help='only these drone names from the file')
    ap.add_argument('--port', type=int, default=23)
    ap.add_argument('--level-p', type=int, help=f'new angle-loop P (firmware default 40; '
                                                f'{LEVEL_P_MIN}..{LEVEL_P_MAX})')
    ap.add_argument('--force', action='store_true', help='allow a level P outside the safe range')
    msp_auth.add_cli_args(ap)
    a = ap.parse_args(argv)
    try:
        key = None if a.no_auth else msp_auth.load_key(a.key)
        expected_hash = msp_auth.load_expected_hash(a.build_hash)
    except msp_auth.AuthError as e:
        raise SystemExit(f'msp_auth: {e}')
    if a.ips:
        drones = [{'name': ip, 'ip': ip, 'port': a.port} for ip in a.ips]
    else:
        if not a.only:
            ap.error('give drone IPs or --only NAME ... (all drones at once is not allowed)')
        drones = load_drones(a.file, a.only)
    ok = all([run_one(d, a.level_p, a.force, key, expected_hash) for d in drones])
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
