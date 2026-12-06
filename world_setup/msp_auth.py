#!/usr/bin/env python3
import hashlib
import hmac
import os
import secrets
import stat
import struct
import select
import socket
import threading
import time

MSP_AUTH = 248
MSP_AUTH_INFO = 249
MSP_SET_COMMAND = 217

KEY_LEN = 32
TAG_LEN = 8
NONCE_LEN = 8
CTR_LEN = 4
IMAGE_HASH_LEN = 16
MAX_ENTRIES = 16
BUNDLE_MIN_LEN = CTR_LEN + TAG_LEN
BUNDLE_MAX_LEN = 128
REPLY_LEN = 14
INFO_REQ_LEN = 8
INFO_REPLY_LEN = 56
INFO_FIELDS_LEN = INFO_REPLY_LEN - TAG_LEN
COUNTER_NAMES = ('unsigned', 'format', 'replay', 'mac', 'cmd', 'busy')
DEFAULT_KEY_FILE = '~/.pluto_team_key'


class AuthError(ValueError):
    pass


class BuildMismatch(AuthError):
    pass


def tag(key, domain, prefix, body):
    return hmac.new(key, domain + prefix + body, hashlib.sha256).digest()[:TAG_LEN]


def msp_v1_frame(cmd, payload=b'', direction=b'<'):
    payload = bytes(payload)
    if len(payload) > 255:
        raise ValueError('payload too long')
    ck = len(payload) ^ cmd
    for b in payload:
        ck ^= b
    return b'$M' + direction + bytes((len(payload), cmd)) + payload + bytes((ck,))


def bundle_body(ctr, entries):
    if not 0 <= ctr <= 0xFFFFFFFF:
        raise ValueError('ctr out of range')
    if len(entries) > MAX_ENTRIES:
        raise ValueError(f'more than {MAX_ENTRIES} entries')
    out = bytearray(struct.pack('<I', ctr))
    for cmd, data in entries:
        data = bytes(data)
        if not 0 <= cmd <= 255 or len(data) > 255:
            raise ValueError('bad entry')
        out += bytes((cmd, len(data))) + data
    return bytes(out)


def build_bundle(key, nonce, ctr, entries):
    body = bundle_body(ctr, entries)
    payload = body + tag(key, b'MA1', nonce, body)
    if len(payload) > BUNDLE_MAX_LEN:
        raise ValueError(f'bundle is {len(payload)} bytes, max {BUNDLE_MAX_LEN}')
    return payload


def bundle_size(entries):
    return CTR_LEN + TAG_LEN + sum(2 + len(d) for _, d in entries)


def parse_bundle(payload):
    n = len(payload)
    if n < BUNDLE_MIN_LEN or n > BUNDLE_MAX_LEN:
        raise AuthError(f'bundle length {n}')
    end, off, entries = n - TAG_LEN, CTR_LEN, []
    while off < end:
        if len(entries) >= MAX_ENTRIES or end - off < 2 or payload[off + 1] > end - off - 2:
            raise AuthError(f'bad entry layout at {off}')
        elen = payload[off + 1]
        entries.append((payload[off], bytes(payload[off + 2:off + 2 + elen])))
        off += 2 + elen
    return struct.unpack_from('<I', payload, 0)[0], entries, bytes(payload[end:])


def verify_bundle(key, nonce, payload):
    ctr, entries, t = parse_bundle(payload)
    if not hmac.compare_digest(t, tag(key, b'MA1', nonce, bytes(payload[:-TAG_LEN]))):
        raise AuthError('bad bundle tag')
    return ctr, entries


def bundle_reply_tag(key, nonce, ctr, status):
    return tag(key, b'MR1', nonce, struct.pack('<IH', ctr, status))


def build_bundle_reply(key, nonce, ctr, status):
    return struct.pack('<IH', ctr, status) + bundle_reply_tag(key, nonce, ctr, status)


def parse_bundle_reply(key, nonce, reply):
    if len(reply) != REPLY_LEN:
        raise AuthError(f'reply length {len(reply)}')
    ctr, status = struct.unpack_from('<IH', reply, 0)
    if not hmac.compare_digest(bytes(reply[6:]), bundle_reply_tag(key, nonce, ctr, status)):
        raise AuthError('bad reply tag')
    return ctr, status


def build_info_reply(key, challenge, nonce, last_ctr, img_hash16, git_rev, git_dirty, counters):
    rev = git_rev.encode('ascii')[:7].ljust(7, b'\0')
    fields = (bytes(nonce) + struct.pack('<I', last_ctr) + bytes(img_hash16[:IMAGE_HASH_LEN]) + rev
              + bytes((git_dirty & 0xFF,)) + struct.pack('<6H', *[min(c, 0xFFFF) for c in counters]))
    return fields + tag(key, b'MI1', bytes(challenge), fields)


def parse_info_reply(key, challenge, reply):
    if len(reply) != INFO_REPLY_LEN:
        raise AuthError(f'info reply length {len(reply)}')
    fields = bytes(reply[:INFO_FIELDS_LEN])
    if not hmac.compare_digest(bytes(reply[INFO_FIELDS_LEN:]), tag(key, b'MI1', bytes(challenge), fields)):
        raise AuthError('bad info reply tag ( wrong team key, or not this challenge )')
    return {
        'nonce': fields[0:8],
        'last_ctr': struct.unpack_from('<I', fields, 8)[0],
        'image_hash': fields[12:28],
        'git_rev': fields[28:35].rstrip(b'\0').decode('ascii', 'replace'),
        'git_dirty': fields[35],
        'counters': dict(zip(COUNTER_NAMES, struct.unpack_from('<6H', fields, 36))),
    }


REPO_KEY = os.path.join('config', 'pluto_team_key')


def default_key_candidates():
    out = []
    env = os.environ.get('PLUTO_TEAM_KEY', '').strip()
    if env:
        out.append(env)
    d = os.path.dirname(os.path.abspath(__file__))
    for _ in range(6):
        if os.path.isfile(os.path.join(d, 'compose.yaml')) and os.path.isdir(os.path.join(d, 'config')):
            out.append(os.path.join(d, REPO_KEY))
            break
        d = os.path.dirname(d)
    out += [os.path.join('/ws/src/drona_swarm', REPO_KEY),
            os.path.join(os.path.expanduser('~/drona_ws/src/drona_swarm'), REPO_KEY),
            os.path.join(os.path.expanduser('~/drona/drona_ws/src/drona_swarm'), REPO_KEY),
            DEFAULT_KEY_FILE]
    return out


def load_key(path=DEFAULT_KEY_FILE):
    if path == DEFAULT_KEY_FILE:
        tried = default_key_candidates()
        path = next((c for c in tried if os.path.isfile(os.path.expanduser(c))), None)
        if path is None:
            raise AuthError('team key not found; looked in ' + ', '.join(tried))
    p = os.path.expanduser(path)
    try:
        with open(p, 'rb') as f:
            key = f.read()
        mode = os.stat(p).st_mode
    except OSError as e:
        raise AuthError(f'team key {p}: {e.strerror}') from e
    if len(key) != KEY_LEN:
        raise AuthError(f'team key {p} is {len(key)} bytes, expected {KEY_LEN}')
    if mode & (stat.S_IRWXG | stat.S_IRWXO):
        print(f'msp_auth: warning: {p} is readable by group / others ( chmod 600 {p} )', flush=True)
    return key


def key_from_path(path):
    path = (path or '').strip()
    return load_key(path) if path else None


def load_expected_hash(value):
    v = (value or '').strip()
    if not v:
        return None
    hexchars = '0123456789abcdefABCDEF'
    if len(v) >= 2 * IMAGE_HASH_LEN and all(c in hexchars for c in v):
        return bytes.fromhex(v[:2 * IMAGE_HASH_LEN])
    try:
        with open(os.path.expanduser(v)) as f:
            word = f.read().split()[0]
        return bytes.fromhex(word[:2 * IMAGE_HASH_LEN])
    except (OSError, IndexError, ValueError) as e:
        raise AuthError(f'expected_build_hash {v!r}: neither a hex hash nor a readable .sha256 file ( {e} )') from e


class AuthSession:

    def __init__(self, key, expected_hash=None):
        if len(key) != KEY_LEN:
            raise AuthError('key must be 32 bytes')
        self.key = bytes(key)
        self.expected_hash = expected_hash
        self.lock = threading.Lock()
        self.nonce = None
        self.prev_nonce = None
        self.ctr = 0
        self.ready = False
        self.rebooted = False
        self.challenge = None
        self.sent = {}
        self.info = None

    def start_handshake(self):
        with self.lock:
            self.ready = False
            self.challenge = secrets.token_bytes(INFO_REQ_LEN)
            return self.challenge

    def handle_info_reply(self, payload):
        with self.lock:
            if self.challenge is None:
                return None
            info = parse_info_reply(self.key, self.challenge, payload)
            if self.expected_hash is not None and info['image_hash'] != self.expected_hash:
                raise BuildMismatch(f'firmware build mismatch: drone {info["image_hash"].hex()} ( rev {info["git_rev"]}'
                                f'{"+dirty" if info["git_dirty"] else ""} ), expected {self.expected_hash.hex()}')
            self.challenge = None
            if self.nonce is not None and info['nonce'] != self.nonce:
                self.rebooted = True
                self.ctr = 0
                self.sent.clear()
            self.prev_nonce, self.nonce = self.nonce, info['nonce']
            self.ctr = max(self.ctr, info['last_ctr'])
            self.info = info
            self.ready = True
            return info

    def sign(self, entries):
        with self.lock:
            if not self.ready:
                raise AuthError('no handshake yet')
            groups, cur = [], []
            for e in entries:
                if cur and (len(cur) >= MAX_ENTRIES or bundle_size(cur + [e]) > BUNDLE_MAX_LEN):
                    groups.append(cur)
                    cur = []
                if bundle_size([e]) > BUNDLE_MAX_LEN:
                    raise ValueError(f'entry {e[0]} too large for a bundle')
                cur.append(e)
            groups.append(cur)
            out, meta = bytearray(), []
            for g in groups:
                self.ctr += 1
                out += msp_v1_frame(MSP_AUTH, build_bundle(self.key, self.nonce, self.ctr, g))
                cmds = [c for c, _ in g]
                self.sent[self.ctr] = cmds
                meta.append((self.ctr, cmds))
            if len(self.sent) > 256:
                for k in sorted(self.sent)[:-128]:
                    del self.sent[k]
            return bytes(out), meta

    def handle_bundle_reply(self, payload):
        with self.lock:
            if self.nonce is None:
                return None
            ctr, status = parse_bundle_reply(self.key, self.nonce, payload)
            cmds = self.sent.pop(ctr, None)
            if cmds is None:
                return None
            acc = {}
            for i, c in enumerate(cmds):
                acc[c] = acc.get(c, False) or bool(status >> i & 1)
            return ctr, acc


def request_frames(data):
    data, out, i = bytes(data), [], 0
    while i < len(data):
        if data[i:i + 3] != b'$M<' or len(data) - i < 6:
            raise ValueError(f'not an MSP v1 request frame at byte {i}')
        n, cmd = data[i + 3], data[i + 4]
        if len(data) - i < n + 6:
            raise ValueError(f'truncated MSP frame at byte {i}')
        out.append((cmd, data[i + 5:i + 5 + n]))
        i += n + 6
    return out


class SignedSocket:

    def __init__(self, sock, session, batch_s=None):
        self.sock, self.session, self.batch_s = sock, session, batch_s
        self.lock = threading.Lock()
        self.queue = []
        self.info = None
        self.closed = False
        self.dead = None
        if session is not None and batch_s:
            threading.Thread(target=self._flusher, daemon=True).start()

    @classmethod
    def connect(cls, host, port, key, expected_hash=None, timeout=3.0, handshake_timeout=3.0, batch_s=None, log=print):
        sock = socket.create_connection((host, port), timeout=timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        if key is None:
            log(f'msp_auth: UNSIGNED link to {host}:{port} ( a msp-auth firmware drops every frame of it )')
            sock.settimeout(None)
            return cls(sock, None)
        session = AuthSession(key, expected_hash)
        try:
            info = handshake(sock, session, handshake_timeout)
        except BaseException:
            sock.close()
            raise
        sock.settimeout(None)
        s = cls(sock, session, batch_s)
        s.info = info
        log(f'msp_auth: signed link to {host}:{port} ( firmware {info["git_rev"]}{"+dirty" if info["git_dirty"] else ""}, '
            f'image {info["image_hash"].hex()[:12]}, last_ctr {info["last_ctr"]} )')
        return s

    @classmethod
    def wrap(cls, sock, key, handshake_timeout=3.0, batch_s=None, log=print):
        if key is None:
            log('msp_auth: UNSIGNED link ( a msp-auth firmware drops every frame of it )')
            return cls(sock, None)
        session = AuthSession(key)
        t = sock.gettimeout()
        try:
            info = handshake(sock, session, handshake_timeout)
        finally:
            sock.settimeout(t)
        s = cls(sock, session, batch_s)
        s.info = info
        log(f'msp_auth: signed link ( firmware {info["git_rev"]}{"+dirty" if info["git_dirty"] else ""}, '
            f'image {info["image_hash"].hex()[:12]}, last_ctr {info["last_ctr"]} )')
        return s

    def sendall(self, data):
        if self.session is None:
            return self.sock.sendall(data)
        entries = request_frames(data)
        if not self.batch_s:
            return self.sock.sendall(self.session.sign(entries)[0])
        with self.lock:
            if self.dead is not None:
                raise OSError(f'signed link down: {self.dead}')
            for e in entries:
                if e[0] != MSP_SET_COMMAND:
                    self.queue = [q for q in self.queue if q[0] != e[0]]
                self.queue.append(e)

    def send(self, data):
        self.sendall(data)
        return len(data)

    def _flusher(self):
        while not self.closed:
            time.sleep(self.batch_s)
            with self.lock:
                q, self.queue = self.queue, []
                if not q:
                    continue
                try:
                    self.sock.sendall(self.session.sign(q)[0])
                except Exception as e:  # noqa: BLE001  ( any error: the link is dead, and sendall ( ) must say so )
                    self.dead = e
                    print(f'msp_auth: signed link down ( {e} ); nothing more is sent', flush=True)
                    return

    def flush(self):
        if self.session is None or not self.batch_s:
            return
        with self.lock:
            q, self.queue = self.queue, []
            if q:
                self.sock.sendall(self.session.sign(q)[0])

    def recv(self, n):
        return self.sock.recv(n)

    def fileno(self):
        return self.sock.fileno()

    def settimeout(self, t):
        self.sock.settimeout(t)

    def setblocking(self, flag):
        self.sock.setblocking(flag)

    def setsockopt(self, *a):
        self.sock.setsockopt(*a)

    def shutdown(self, how):
        self.sock.shutdown(how)

    def gettimeout(self):
        return self.sock.gettimeout()

    def close(self):
        self.closed = True
        try:
            self.flush()
        except OSError:
            pass
        self.sock.close()


def reply_frames(buf):
    while True:
        i = buf.find(b'$M>')
        if i < 0:
            del buf[:max(0, len(buf) - 2)]
            return
        del buf[:i]
        if len(buf) < 6 or len(buf) < buf[3] + 6:
            return
        n, cmd = buf[3], buf[4]
        payload = bytes(buf[5:5 + n])
        ck = n ^ cmd
        for b in payload:
            ck ^= b
        good = ck == buf[5 + n]
        del buf[:n + 6]
        if good:
            yield cmd, payload


def handshake(sock, session, timeout=3.0, retry_s=0.3):
    buf, last_err = bytearray(), None
    deadline = time.time() + timeout
    while time.time() < deadline:
        sock.sendall(msp_v1_frame(MSP_AUTH_INFO, session.start_handshake()))
        until = min(deadline, time.time() + retry_s)
        while time.time() < until:
            r, _, _ = select.select([sock], [], [], max(0.0, until - time.time()))
            if not r:
                continue
            data = sock.recv(512)
            if not data:
                raise ConnectionError('connection closed during the handshake ( drone busy? )')
            buf += data
            for cmd, payload in reply_frames(buf):
                if cmd != MSP_AUTH_INFO:
                    continue
                try:
                    info = session.handle_info_reply(payload)
                except BuildMismatch:
                    raise
                except AuthError as e:
                    last_err = e
                    continue
                if info is not None:
                    return info
    raise AuthError(f'no valid MSP_AUTH_INFO reply in {timeout:.1f} s'
                    + (f' ( {last_err} )' if last_err else ' ( a firmware without msp-auth, or the link )'))


def add_cli_args(parser):
    parser.add_argument('--key', default=DEFAULT_KEY_FILE, help='team key file ( 32 bytes; magisv2-sim tools/make_team_key.py )')
    parser.add_argument('--build-hash', default='', help='expected firmware: Build/<TARGET>/<name>.sha256 path or its hex')
    parser.add_argument('--no-auth', action='store_true', help='unsigned link ( only for firmware without msp-auth )')


def cli_connect(args, host, port, timeout=3.0, batch_s=None):
    try:
        key = None if args.no_auth else load_key(args.key)
        return SignedSocket.connect(host, port, key, load_expected_hash(args.build_hash), timeout=timeout, batch_s=batch_s)
    except AuthError as e:
        raise SystemExit(f'msp_auth: {e}')
