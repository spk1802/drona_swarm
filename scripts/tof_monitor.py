#!/usr/bin/env python3
"""Print the Pluto's down-laser reading from the command line (no ROS, no PlutoIDE).

Needs firmware whose plutoLoop() prints with Monitor_Println ("tof_mm", "tof_status"), see
the MagisV2 firmware PlutoPilot.cpp. plutoLoop() only runs in Developer Mode, so this script
streams MSP_SET_RAW_RC with AUX2 = 1500 (developer mode) and AUX4 = 1000 (DISARMED, throttle
1000). The motors never arm. It also polls MSP_ALTITUDE (the fused altitude the ROS bridge uses).

    python3 scripts/tof_monitor.py                 # laptop on the Pluto WiFi
    python3 scripts/tof_monitor.py --host 192.168.0.101

Only one TCP client at a time: close the PlutoIDE monitor and stop pluto_msp_bridge first.
tof_status: 0 NOT_ENABLED, 1 OK, 2 BOOT_FAILED, 3 I2C_ERROR, 4 OUT_OF_RANGE.
tof_mm: range in mm, -100 = no valid sample, -1 = laser not enabled.
"""
import argparse
import socket
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'magis_ros_controller'))
from magis_ros_controller import msp_auth  # noqa: E402  ( msp-auth, 1 Dec 2026 )

MSP_ALTITUDE, MSP_SET_RAW_RC = 109, 200
STATUS = {0: 'NOT_ENABLED', 1: 'OK', 2: 'BOOT_FAILED', 3: 'I2C_ERROR', 4: 'OUT_OF_RANGE'}


def packet(cmd, payload=b''):
    body = bytes([len(payload), cmd]) + payload
    crc = 0
    for b in body:
        crc ^= b
    return b'$M<' + body + bytes([crc])


def rc(aux2):
    ch = [1500, 1500, 1000, 1500, 1000, aux2, 1500, 1000]
    return packet(MSP_SET_RAW_RC, b''.join(v.to_bytes(2, 'little') for v in ch))


class Parser:
    """Splits the byte stream into '$M>' MSP replies and '$D' debug-print frames."""

    def __init__(self):
        self.buf = bytearray()
        self.line = ''

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b'$')
            if i < 0:
                self.buf.clear()
                break
            del self.buf[:i]
            if len(self.buf) < 3:
                break
            if self.buf[1:3] == b'M>':
                if len(self.buf) < 6:
                    break
                n = self.buf[3]
                if len(self.buf) < 6 + n:
                    break
                out.append(('msp', self.buf[4], bytes(self.buf[5:5 + n])))
                del self.buf[:6 + n]
            elif self.buf[1:2] == b'D':
                n = self.buf[2]
                if len(self.buf) < 4 + n:
                    break
                self.line += self.buf[3:3 + n].decode('ascii', 'replace')
                del self.buf[:4 + n]
                while '\n' in self.line:
                    ln, self.line = self.line.split('\n', 1)
                    out.append(('text', ln.strip()))
            else:
                del self.buf[:1]
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='192.168.4.1')
    ap.add_argument('--port', type=int, default=23)
    ap.add_argument('--auth-key', default=msp_auth.DEFAULT_KEY_FILE, help="team key ( '' = unsigned firmware )")
    a = ap.parse_args()

    s = msp_auth.SignedSocket.connect(a.host, a.port, msp_auth.key_from_path(a.auth_key), timeout=3.0)
    s.settimeout(0.02)
    print(f'connected to {a.host}:{a.port}, developer mode on, motors disarmed. Ctrl+C to stop.')
    p = Parser()
    tof_mm = status = alt_cm = None
    last_tx = last_print = 0.0
    try:
        while True:
            now = time.monotonic()
            if now - last_tx >= 0.04:
                s.sendall(rc(1500) + packet(MSP_ALTITUDE))
                last_tx = now
            try:
                data = s.recv(4096)
                if not data:
                    raise ConnectionError('drone closed the connection')
            except socket.timeout:
                data = b''
            for item in p.feed(data):
                if item[0] == 'msp' and item[1] == MSP_ALTITUDE and len(item[2]) >= 4:
                    alt_cm = int.from_bytes(item[2][:4], 'little', signed=True)
                elif item[0] == 'text':
                    key, _, val = item[1].partition(' ')
                    try:
                        if key == 'tof_mm':
                            tof_mm = int(float(val))
                        elif key == 'tof_status':
                            status = int(float(val))
                        else:
                            print('monitor:', item[1])
                    except ValueError:
                        print('monitor:', item[1])
            if now - last_print >= 0.2:
                last_print = now
                st = '-' if status is None else f'{status} {STATUS.get(status, "?")}'
                print(f'tof_mm {tof_mm if tof_mm is not None else "-":>6}   status {st:<16}'
                      f'   MSP_ALTITUDE {alt_cm if alt_cm is not None else "-"} cm', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            s.settimeout(1.0)
            s.sendall(rc(1000))
        except OSError:
            pass
        s.close()


if __name__ == '__main__':
    main()
