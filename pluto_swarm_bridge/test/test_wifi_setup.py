import socket
import threading

from pluto_swarm_bridge import pluto_wifi_setup as w


class FakeAT:
    def __init__(self, mode="2", reply_style="MODE: {m}"):
        self.mode, self.style, self.sent, self.sta = mode, reply_style, [], None
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(2)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            with c:
                buf = b""
                while True:
                    d = c.recv(256)
                    if not d:
                        break
                    buf += d
                    while b"\r\n" in buf:
                        line, buf = buf.split(b"\r\n", 1)
                        cmd = line.decode().strip()
                        self.sent.append(cmd)
                        if cmd == "+++AT":
                            c.sendall(b"OK\r\n")
                        elif cmd == "+++AT MODE":
                            c.sendall(self.style.format(m=self.mode).encode() + b"\r\n")
                        elif cmd.startswith("+++AT MODE "):
                            self.mode = cmd.split()[-1]
                            c.sendall(b"OK\r\n")
                        elif cmd.startswith("+++AT STA "):
                            self.sta = tuple(cmd.split()[2:])
                            c.sendall(b"OK\r\n")

    def close(self):
        self.srv.close()


def test_sets_mode_3_and_reads_back():
    f = FakeAT("2")
    st, _ = w.set_mode("127.0.0.1", f.port, log=lambda *_: None)
    assert st == "ok" and f.mode == "3" and "+++AT MODE 3" in f.sent
    f.close()


def test_new_router_then_mode_even_if_already_3():
    f = FakeAT("3")
    logs = []
    st, detail = w.set_mode("127.0.0.1", f.port, log=logs.append, sta=("ARK_WiFi", "s3cret"))
    assert f.sta == ("ARK_WiFi", "s3cret")
    assert f.sent.index("+++AT STA ARK_WiFi s3cret") < f.sent.index("+++AT MODE 3")
    assert st == "ok" and "ARK_WiFi" in detail
    assert not any("s3cret" in line for line in logs + [detail])
    f.close()


def test_new_router_dry_run_sends_no_sta():
    f = FakeAT("2")
    w.set_mode("127.0.0.1", f.port, dry_run=True, log=lambda *_: None, sta=("ARK_WiFi", "s3cret"))
    assert f.sta is None and not any(c.startswith("+++AT STA") for c in f.sent)
    f.close()


def test_already_mode_3_sends_nothing():
    f = FakeAT("3")
    st, _ = w.set_mode("127.0.0.1", f.port, log=lambda *_: None)
    assert st == "already" and "+++AT MODE 3" not in f.sent
    f.close()


def test_dry_run_and_unparseable_reply():
    f = FakeAT("2", reply_style="station+ap?")
    st, _ = w.set_mode("127.0.0.1", f.port, dry_run=True, log=lambda *_: None)
    assert st == "sent" and f.mode == "2"
    st, _ = w.set_mode("127.0.0.1", f.port, log=lambda *_: None)
    assert st == "sent" and f.mode == "3"
    f.close()


def test_parse_mode():
    assert w.parse_mode("MODE: 3") == "3"
    assert w.parse_mode("Current MODE = 1 (STA)") == "1"
    assert w.parse_mode("3") == "3"
    assert w.parse_mode("OK") is None


def test_check_mode(tmp_path):
    f = FakeAT("3")
    y = tmp_path / "d.yaml"
    y.write_text(f"drones:\n  - {{name: a, ip: 127.0.0.1, port: {f.port}, ap_ssid: Pluto_2026_xxxx}}\n"
                 f"  - {{name: b, ip: 127.0.0.1, port: 1}}\n")
    assert w.load_drones(str(y))[0]["ap_ssid"] is None
    assert w.find_on_router(w.load_drones(str(y)), wait=1.5) == {"a": "127.0.0.1", "b": None}
    f.close()


def test_passwords_file(tmp_path):
    (tmp_path / "d.yaml").write_text("drones:\n  - {name: a, ap_ssid: Pluto_1}\n  - {name: b, ap_ssid: Pluto_2}\n")
    (tmp_path / "ap_passwords.yaml").write_text("Pluto_1: secret1\n")
    d = w.load_drones(str(tmp_path / "d.yaml"))
    assert [x["ap_password"] for x in d] == ["secret1", None] and d[0]["ip"] is None


def test_sta_macs():
    assert "2CF43212594E" in w.sta_macs("2E:F4:32:12:59:4E")
    assert "2EF43212594D" in w.sta_macs("2E:F4:32:12:59:4E")


def test_write_ips(tmp_path):
    y = tmp_path / "d.yaml"
    y.write_text("# c\ndrones:\n"
                 "  - {name: pluto_1, ap_ssid: P0, ip: 192.168.0.105, port: 23}\n"
                 "  - {name: pluto_2, ap_ssid: P1, port: 23}\n"
                 "  - {name: pluto_3, port: 23}\n"
                 "  # - {name: pluto_4, ap_ssid: P3}\n")
    w.write_ips(str(y), {"pluto_1": "192.168.0.7", "pluto_2": "192.168.0.8", "pluto_3": "192.168.0.9"})
    t = y.read_text()
    assert "{name: pluto_1, ap_ssid: P0, ip: 192.168.0.7, port: 23}" in t
    assert "{name: pluto_2, ap_ssid: P1, ip: 192.168.0.8, port: 23}" in t
    assert "{name: pluto_3, ip: 192.168.0.9, port: 23}" in t
    assert t.startswith("# c") and "# - {name: pluto_4, ap_ssid: P3}" in t
    assert [d["ip"] for d in w.load_drones(str(y))] == ["192.168.0.7", "192.168.0.8", "192.168.0.9"]


def test_router_from_yaml(tmp_path):
    y = tmp_path / "drones.yaml"
    y.write_text("router: anonymous\ndrones:\n  - {name: pluto_2, ap_ssid: Pluto_X}\n")
    assert w.load_router(str(y)) == "anonymous"
    assert len(w.load_drones(str(y))) == 1
    y.write_text("drones: []\n")
    assert w.load_router(str(y)) is None
