import socket
import threading

from pluto_swarm_bridge import pluto_check as c


def test_calibrate_acc_sends_msp_205(monkeypatch):
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    got = []

    def serve():
        conn, _ = srv.accept()
        with conn:
            got.append(conn.recv(64))
    th = threading.Thread(target=serve, daemon=True)
    th.start()
    monkeypatch.setattr(c.time, "sleep", lambda s: None)
    c.calibrate_acc([{"name": "pluto_1", "ip": "127.0.0.1", "port": srv.getsockname()[1]}], key_file="")
    th.join(timeout=3)
    srv.close()
    assert got == [b"$M<\x00\xcd\xcd"]


def test_default_file_and_only(tmp_path):
    y = tmp_path / "d.yaml"
    y.write_text("drones:\n  - {name: pluto_1, ip: 10.0.0.1}\n  - {name: pluto_2}\n"
                 "  - {name: pluto_3, ip: 10.0.0.3}\n")
    assert [d["name"] for d in c._load_drones_no_ros(str(y))] == ["pluto_1", "pluto_3"]
    import yaml
    with open(c.DEFAULT_YAML) as f:
        want = [d["name"] for d in yaml.safe_load(f)["drones"] if d.get("ip")]
    assert want[:4] == ["pluto_1", "pluto_2", "pluto_3", "pluto_4"]
    assert [d["name"] for d in c._load_drones_no_ros(c.DEFAULT_YAML)] == want
