#!/usr/bin/env bash

if [ ! -f /.dockerenv ]; then
    cd "$(dirname "$0")/.." || exit 1
    if [ -z "$(docker compose ps --status running -q dev 2>/dev/null)" ]; then
        echo "FAIL  drona_dev container is not running  ->  docker compose up -d dev"
        exit 1
    fi
    exec docker compose exec -T dev bash /ws/src/drona_swarm/scripts/test_pluto_pkg.sh "$@"
fi

FAILS=0
pass() { echo "PASS  $1"; }
fail() { echo "FAIL  $1  ->  $2"; FAILS=$((FAILS+1)); }

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
export PYTHONUNBUFFERED=1

for p in custom_msgs plutodrone plutoserver; do
    if ! ros2 pkg prefix "$p" >/dev/null 2>&1; then
        echo "FAIL  package $p not found  ->  cd /ws && colcon build --symlink-install"
        exit 1
    fi
done

TMP=$(mktemp -d /tmp/pluto_test.XXXXXX)
PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
    sleep 0.5
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    rm -rf "$TMP"
}
trap cleanup EXIT INT TERM

start() { local log=$1; shift; setsid "$@" >"$log" 2>&1 & PIDS+=($!); disown $!; }

cat > "$TMP/fake_pluto.py" <<'EOF'
import json, signal, socket, struct, sys, time

port_file, stats_file = sys.argv[1], sys.argv[2]
MSP_RAW_IMU, MSP_RC, MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG = 102, 105, 108, 109, 110
MSP_SET_RAW_RC, MSP_SET_COMMAND, MSP_ACC_TRIM = 200, 217, 240

REPLIES = {
    MSP_ATTITUDE: struct.pack('<HHH', 123, 45, 90),                  # roll 12.3, pitch 4.5, yaw 90
    MSP_ALTITUDE: struct.pack('<I', 1500),                           # 150.0
    MSP_ANALOG:   struct.pack('<BH', 37, 512),                       # battery 3.7, rssi 512
    MSP_RAW_IMU:  struct.pack('<9H', 10, 20, 30, 80, 160, 240, 30, 60, 90),
    MSP_RC:       struct.pack('<8H', *([1500] * 8)),
    MSP_ACC_TRIM: struct.pack('<HH', 0, 0),
}

def frame(cmd, payload):
    ck = len(payload) ^ cmd
    for b in payload:
        ck ^= b
    return b'$M>' + bytes([len(payload), cmd]) + payload + bytes([ck])

stats = {'frames': 0, 'bad_checksum': 0, 'by_cmd': {}, 'throttles': [], 'set_command': []}
def dump(*_):
    with open(stats_file + '.tmp', 'w') as f:
        json.dump(stats, f)
    import os; os.replace(stats_file + '.tmp', stats_file)
def stop(*_):
    dump(); sys.exit(0)
signal.signal(signal.SIGTERM, stop)

srv = socket.socket()
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', 0))
srv.listen(1)
with open(port_file, 'w') as f:
    f.write(str(srv.getsockname()[1]))
srv.settimeout(30)
conn, _ = srv.accept()
conn.settimeout(0.2)

buf, last_dump = b'', 0.0
while True:
    try:
        data = conn.recv(4096)
        if not data:
            break
        buf += data
    except socket.timeout:
        pass
    while True:
        i = buf.find(b'$M<')
        if i < 0:
            buf = buf[-2:]
            break
        if len(buf) < i + 5:
            buf = buf[i:]
            break
        size, cmd = buf[i + 3], buf[i + 4]
        end = i + 5 + size + 1
        if len(buf) < end:
            buf = buf[i:]
            break
        payload, ck = buf[i + 5:end - 1], buf[end - 1]
        buf = buf[end:]
        calc = size ^ cmd
        for b in payload:
            calc ^= b
        if calc != ck:
            stats['bad_checksum'] += 1
            continue
        stats['frames'] += 1
        stats['by_cmd'][str(cmd)] = stats['by_cmd'].get(str(cmd), 0) + 1
        if cmd == MSP_SET_RAW_RC and size == 16:
            rc = struct.unpack('<8H', payload)          # roll, pitch, throttle, yaw, aux1..4
            if not stats['throttles'] or stats['throttles'][-1] != rc[2]:
                stats['throttles'].append(rc[2])
        elif cmd == MSP_SET_COMMAND and size == 1:
            stats['set_command'].append(payload[0])
        elif cmd in REPLIES:
            conn.sendall(frame(cmd, REPLIES[cmd]))
    if time.time() - last_dump > 0.25:
        dump(); last_dump = time.time()
dump()
EOF

start "$TMP/fake.log" python3 "$TMP/fake_pluto.py" "$TMP/port" "$TMP/stats.json"
for _ in $(seq 50); do [ -s "$TMP/port" ] && break; sleep 0.1; done
if [ ! -s "$TMP/port" ]; then
    echo "FAIL  fake Pluto did not start"; cat "$TMP/fake.log"; exit 1
fi
PORT=$(cat "$TMP/port")
pass "fake Pluto listening on 127.0.0.1:$PORT"

start "$TMP/server.log" ros2 run plutoserver plutoserver
start "$TMP/node.log" python3 -c "
import plutodrone.Common as C
C.IP_ADDRESS, C.PORT = '127.0.0.1', $PORT       # redirect the hardcoded 192.168.4.1:23
from plutodrone.PlutoNode import main
main()"

for _ in $(seq 100); do grep -q "Pluto Connected" "$TMP/node.log" && break; sleep 0.1; done
grep -q "Pluto Connected" "$TMP/node.log" \
    && pass "plutonode connected to fake Pluto" \
    || fail "plutonode connect" "see log: $(tail -3 "$TMP/node.log" | tr '\n' ' ')"

for _ in $(seq 100); do grep -q "Ready to Provide Pluto Service" "$TMP/server.log" && break; sleep 0.1; done
grep -q "Ready to Provide Pluto Service" "$TMP/server.log" \
    && pass "plutoserver started (pluto_service)" \
    || fail "plutoserver" "see log: $(tail -3 "$TMP/server.log" | tr '\n' ' ')"

sleep 2
ros2 topic pub --times 10 -r 5 /drone_command custom_msgs/msg/PlutoMsg \
    "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1600, rc_aux1: 1500, rc_aux2: 1500, rc_aux3: 1500, rc_aux4: 1500, command_type: 1}" \
    >"$TMP/pub.log" 2>&1 \
    && pass "published 10x /drone_command (throttle 1600, TAKE_OFF)" \
    || fail "ros2 topic pub" "$(tail -3 "$TMP/pub.log" | tr '\n' ' ')"
sleep 1

python3 - "$TMP/stats.json" > "$TMP/verdict.txt" <<'EOF'
import json, sys
s = json.load(open(sys.argv[1]))
n = lambda cmd: s['by_cmd'].get(str(cmd), 0)
def check(ok, name, why):
    print(("PASS  " + name) if ok else ("FAIL  %s  ->  %s" % (name, why)))
check(s['frames'] > 0 and s['bad_checksum'] == 0,
      "MSP frames valid (%d frames, %d bad checksums)" % (s['frames'], s['bad_checksum']),
      "plutonode is sending corrupt MSP")
check(n(200) >= 50, "MSP_SET_RAW_RC stream (%d frames)" % n(200), "expected ~45 Hz from plutonode")
check(all(n(c) > 0 for c in (102, 105, 108, 109, 110)),
      "telemetry requests (IMU, RC, ATTITUDE, ALTITUDE, ANALOG)", "by_cmd=%s" % s['by_cmd'])
check(1600 in s['throttles'], "throttle 1600 reached the drone", "throttles seen: %s" % s['throttles'])
check(1 in s['set_command'], "TAKE_OFF (MSP_SET_COMMAND 1) reached the drone", "set_command: %s" % s['set_command'])
EOF
cat "$TMP/verdict.txt"
FAILS=$((FAILS + $(grep -c '^FAIL' "$TMP/verdict.txt")))

grep -q "Roll=12, Pitch=4, Yaw=90" "$TMP/server.log" \
 && grep -q "Altitude=150.000000" "$TMP/server.log" \
 && grep -q "Battery=3.700000 RSSI=512" "$TMP/server.log" \
    && pass "telemetry decoded and delivered to pluto_service (roll 12, alt 150, battery 3.7)" \
    || fail "telemetry via pluto_service" "plutoserver log: $(grep -E 'Roll=|Altitude=|Battery=' "$TMP/server.log" | tail -3 | tr '\n' ' ')"

echo
[ $FAILS -eq 0 ] && echo "All checks passed." || { echo "$FAILS check(s) failed."; exit 1; }
