"""Phone control: a paired phone sees and steers this flight through a public MQTT broker.

OFF by default. The PC only connects outbound (TLS); nothing new listens on the network. Everything on the
wire is AES-256-GCM encrypted with keys derived from a 32 byte pairing key that only the desktop app and
the phone know. The broker sees a random looking topic, message sizes and times - nothing else.
The page on the phone is docs/remote/; its crypto.js mirrors the functions at the top of this file.
"""
from __future__ import annotations

import base64
import collections
import getpass
import json
import math
import os
import platform
import re
import secrets
import threading
import time
from pathlib import Path
from typing import Callable, Optional

BROKER_HOST = "broker.emqx.io"      # docs/remote/app.js uses the same broker over wss://...:8084/mqtt
BROKER_TLS_PORT = 8883
TOPIC_ROOT = "mfsp1"
SALT = b"mfs-pilot/remote/v1"
MAX_AGE_S = 30.0                    # a command older (or newer) than this is refused
MAX_COMMAND_BYTES = 1024
PHONE_PRESENT_S = 30.0
FAST_S, SLOW_S = 1.0, 10.0          # status interval with / without a phone
RATES = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)
MANUAL = ("enter", "atc_window", "flaps_up", "flaps_down")
SIMPLE = {"stop": ("stop", None), "pause": ("pause", None), "resume": ("resume", None),
          "divert": ("divert", None)}


def default_path() -> Path:
    """Outside the project folder, so the key is never committed and never synced with it."""
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~/.local/share")
    return Path(base) / "MFS-Pilot" / "remote.json"


# ---- protocol (mirrored in docs/remote/crypto.js) -----------------------
def b64url(data: bytes) -> str:
    return base64.urlsafe_b64encode(data).rstrip(b"=").decode("ascii")


def parse_key(text: str) -> bytes:
    s = re.sub(r"\s+", "", str(text))
    raw = base64.urlsafe_b64decode(s + "=" * (-len(s) % 4)) if re.fullmatch(r"[A-Za-z0-9_-]{43}", s) else b""
    if len(raw) != 32:
        raise ValueError("not a pairing key")
    return raw


def derive(key: bytes) -> tuple:
    """-> (topic base, key pc->phone, key phone->pc)."""
    from cryptography.hazmat.primitives import hashes
    from cryptography.hazmat.primitives.kdf.hkdf import HKDF

    def hk(info: str, n: int) -> bytes:
        return HKDF(algorithm=hashes.SHA256(), length=n, salt=SALT, info=info.encode()).derive(key)

    return f"{TOPIC_ROOT}/{hk('topic', 16).hex()}", hk("pc-to-phone", 32), hk("phone-to-pc", 32)


def seal(key: bytes, topic: str, obj: dict) -> bytes:
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    iv = os.urandom(12)
    data = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return iv + AESGCM(key).encrypt(iv, data, topic.encode())


def open_(key: bytes, topic: str, blob: bytes) -> dict:
    """Raises on anything that was not sealed with this key for this topic."""
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    obj = json.loads(AESGCM(key).decrypt(blob[:12], blob[12:], topic.encode()).decode("utf-8"))
    if not isinstance(obj, dict):
        raise ValueError("not an object")
    return obj


# ---- what leaves the PC ---------------------------------------------------
_PATH = re.compile(r"(?:\b[A-Za-z]:[\\/]|\\\\|/(?:home|Users)/)[^\"'<>|]*")


def scrub(text, limit: int = 240) -> str:
    """No file paths, user names or machine names in anything sent to the phone."""
    s = _PATH.sub("...", str(text or ""))
    for name in (getpass.getuser(), platform.node()):
        if name and len(name) >= 3:
            s = re.sub(re.escape(name), "...", s, flags=re.IGNORECASE)
    return s[:limit]


def _f(v) -> Optional[float]:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(v) or math.isinf(v) else round(v, 4)


def phone_status(snap: dict) -> dict:
    """The small, explicit subset of the dashboard snapshot a phone gets."""
    s, pg, rate = snap.get("state") or {}, snap.get("progress") or {}, snap.get("rate") or {}
    mind, se = snap.get("mind") or {}, snap.get("session") or {}
    summary = (snap.get("scan") or {}).get("summary") or {}
    status = str(se.get("status") or "")
    air = bool(snap.get("connected")) and s.get("on_ground") is False and status != "running"
    return {
        "conn": bool(snap.get("connected")), "status": status[:20], "phase": str(snap.get("phase") or "")[:20],
        "paused": bool(snap.get("paused")), "air": air, "found": bool((snap.get("scan") or {}).get("found")),
        "from": scrub(summary.get("origin"), 8), "to": scrub(summary.get("destination"), 8),
        "divert_ok": status == "running" and s.get("on_ground") is False,
        "alt": _f(s.get("alt_ind_ft") or s.get("alt_msl_ft")), "ias": _f(s.get("ias_kt")), "gs": _f(s.get("gs_kt")),
        "vs": _f(s.get("vs_fpm")), "hdg": _f(s.get("heading_true")),
        "lat": _f(s.get("lat")), "lon": _f(s.get("lon")),
        "dist": _f(pg.get("dist_to_go_nm")), "eta": _f(pg.get("eta_wall_s")), "pct": _f(pg.get("overall_pct")),
        "rate": _f(s.get("sim_rate") or rate.get("actual") or 1.0),
        "mode": "manual" if rate.get("mode") == "manual" else "auto", "want": _f(rate.get("user_rate")),
        "now": scrub(mind.get("now")), "why": scrub(mind.get("why")),
        "alarms": [{"key": str(a.get("key"))[:40], "level": str(a.get("level"))[:10],
                    "text": scrub(a.get("text")), "acked": bool(a.get("acked"))}
                   for a in (snap.get("alarms") or [])[-6:]],
    }


class RemoteBridge:
    def __init__(self, bus, path: Optional[Path] = None, keys_allowed: bool = True,
                 broker: tuple = (BROKER_HOST, BROKER_TLS_PORT), clock: Callable[[], float] = time.time):
        self.bus, self.keys_allowed, self.broker = bus, keys_allowed, broker
        self.path = Path(path) if path else default_path()
        self._clock = clock
        self._lock = threading.RLock()
        self._client = None
        self._thread: Optional[threading.Thread] = None
        self._halt = threading.Event()
        self._wake = threading.Event()
        self._connected = False
        self._topic = self._k_out = self._k_in = None
        self._reset_session()

    def _reset_session(self) -> None:
        self.session = secrets.token_hex(8)
        self._seq = 0
        self._seen: dict = {}                 # command id -> time it may be forgotten
        self._acks: collections.deque = collections.deque(maxlen=6)
        self._tokens, self._tokens_t = 8.0, self._clock()
        self._phone_t = -1e9

    # ---- settings ---------------------------------------------------------
    @staticmethod
    def available() -> bool:
        try:
            import cryptography.hazmat.primitives.ciphers.aead  # noqa: F401
            import paho.mqtt.client  # noqa: F401
        except ImportError:
            return False
        return True

    def _load(self) -> tuple:
        """-> (enabled, key or None). Anything unreadable counts as off."""
        try:
            d = json.loads(self.path.read_text("utf-8"))
            return d.get("enabled") is True, parse_key(d["key"])
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return False, None

    def _save(self, enabled: bool, key: bytes) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"enabled": enabled, "key": b64url(key)}), "utf-8")
        os.replace(tmp, self.path)

    def info(self) -> dict:
        """For the local desktop page only: the one place the key is handed out."""
        enabled, key = self._load()
        out = {"available": self.available(), "enabled": enabled, "connected": self._connected,
               "phone": self._clock() - self._phone_t < PHONE_PRESENT_S}
        if enabled and key:
            out["key"] = b64url(key)
        return out

    def set_enabled(self, on: bool, new_key: bool = False) -> None:
        self.close()                     # outside the lock: the network thread may be waiting for it
        with self._lock:
            _, key = self._load()
            if new_key or key is None:
                if not on and key is None:
                    return
                key = secrets.token_bytes(32)
            self._save(on, key)
            if on:
                self.start()

    # ---- connection -------------------------------------------------------
    def start(self) -> bool:
        """Connect when the user has switched phone control on. Never raises."""
        with self._lock:
            enabled, key = self._load()
            if not enabled or key is None or self._client is not None or not self.available():
                return False
            try:
                self._open(key)
                self._client = self._connect()
            except Exception as e:  # noqa: BLE001 - phone control must never take the app down
                self._client = None
                self.bus.push_event("warn", f"Phone control not started: {type(e).__name__}")
                return False
            self._halt = threading.Event()
            self._thread = threading.Thread(target=self._run, args=(self._halt,), name="mfs-pilot-phone",
                                            daemon=True)
            self._thread.start()
            return True

    def _open(self, key: bytes) -> None:
        self._reset_session()
        self._topic, self._k_out, self._k_in = derive(key)

    def _connect(self):
        import paho.mqtt.client as mqtt
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="m" + secrets.token_hex(8))
        c.tls_set()                                     # system CA store, certificate and host name checked
        c.max_queued_messages_set(5)
        topic = self._topic + "/c"

        def on_connect(client, userdata, flags, reason, props):
            if not reason.is_failure:
                self._connected = True
                client.subscribe(topic)
                self._wake.set()

        def on_disconnect(*_):
            self._connected = False

        def on_message(client, userdata, msg):
            if msg.topic == topic and not msg.retain:
                self.handle(msg.payload)

        c.on_connect, c.on_disconnect, c.on_message = on_connect, on_disconnect, on_message
        c.reconnect_delay_set(2, 60)
        c.connect_async(self.broker[0], self.broker[1], keepalive=60)
        c.loop_start()
        return c

    def close(self) -> None:
        with self._lock:
            client, self._client = self._client, None
            self._halt.set()
            self._wake.set()
        if client is not None:
            try:
                if self._connected:
                    client.publish(self._topic + "/s", self.status_blob(off=True)).wait_for_publish(1.0)
                client.disconnect()
                client.loop_stop()
            except Exception:  # noqa: BLE001
                pass
        self._connected = False

    def status_blob(self, off: bool = False) -> bytes:
        with self._lock:
            self._seq += 1
            msg = {"v": 1, "t": round(self._clock(), 2), "n": self.session, "seq": self._seq,
                   "ack": list(self._acks),
                   "s": {"off": True} if off else phone_status(self.bus.get_snapshot(False))}
        return seal(self._k_out, self._topic + "/s", msg)

    def _run(self, halt: threading.Event) -> None:
        last = -1e9
        while not halt.is_set():
            woke = self._wake.wait(0.25)
            self._wake.clear()
            client, now = self._client, time.monotonic()
            if client is None or halt.is_set() or not self._connected:
                continue
            gap = FAST_S if self._clock() - self._phone_t < PHONE_PRESENT_S else SLOW_S
            if now - last >= gap or (woke and now - last >= 0.2):
                last = now
                try:
                    client.publish(self._topic + "/s", self.status_blob())
                except Exception:  # noqa: BLE001
                    pass

    # ---- commands ---------------------------------------------------------
    def handle(self, blob: bytes) -> str:
        """One message from the phone topic. -> "ok" or why it was refused (messages that do not
        decrypt are dropped silently: they are not from the phone)."""
        with self._lock:
            if self._k_in is None or len(blob) > MAX_COMMAND_BYTES:
                return "oversize" if self._k_in is not None else "off"
            try:
                m = open_(self._k_in, self._topic + "/c", bytes(blob))
                cid, cmd, t = m["id"], m["cmd"], float(m["t"])
                if not (isinstance(cid, str) and re.fullmatch(r"[0-9a-f]{16}", cid) and isinstance(cmd, str)):
                    raise ValueError("shape")
            except Exception:  # noqa: BLE001 - wrong key, forged or garbage
                return "bad"
            now = self._clock()
            self._seen = {k: v for k, v in self._seen.items() if v > now}
            if not abs(now - t) <= MAX_AGE_S:
                return self._refuse(cid, "stale", cmd)
            if cid in self._seen:
                return "duplicate"
            if len(self._seen) >= 500:
                return "rate_limited"
            self._seen[cid] = now + 2 * MAX_AGE_S + 5
            if cmd == "hello":                          # "a phone is watching": changes nothing on the flight
                first = now - self._phone_t >= PHONE_PRESENT_S
                self._phone_t = now
                if first:
                    self._wake.set()
                return "ok"
            if m.get("n") != self.session:
                return self._refuse(cid, "session", cmd)
            self._tokens = min(8.0, self._tokens + max(0.0, now - self._tokens_t))     # 1 per second, burst 8
            self._tokens_t = now
            if cmd not in ("stop", "pause"):            # stopping must always work
                if self._tokens < 1.0:
                    return self._refuse(cid, "rate_limited", cmd)
                self._tokens -= 1.0
            self._phone_t = now
            try:
                err = self._execute(cmd, m.get("val"))
            except Exception:  # noqa: BLE001
                err = "failed"
            if err:
                return self._refuse(cid, err, cmd)
            self._acks.append({"id": cid, "ok": True})
            self._wake.set()
            return "ok"

    def _refuse(self, cid: str, why: str, cmd: str) -> str:
        if cmd != "hello":
            self._acks.append({"id": cid, "ok": False, "err": why})
            self._wake.set()
        return why

    def _execute(self, cmd: str, val) -> Optional[str]:
        """Strict allowlist, on the same code paths as the buttons of the local page. -> error or None."""
        if cmd in SIMPLE:
            self.bus.push_command(*SIMPLE[cmd])
        elif cmd in ("start", "takeover"):
            status = (self.bus.get_snapshot(False).get("session") or {}).get("status")
            if status == "running":
                return "running"
            self.bus.push_command("start_flight", "force" if cmd == "takeover" or status == "complete" else None)
        elif cmd == "sim_rate":
            if val == "auto":
                self.bus.push_command("rate_mode", "auto")
            elif isinstance(val, (int, float)) and not isinstance(val, bool) and float(val) in RATES:
                self.bus.push_command("set_sim_rate", float(val))
            else:
                return "bad_value"
        elif cmd == "ack_alarm":
            if not (isinstance(val, str) and 0 < len(val) <= 40):
                return "bad_value"
            self.bus.push_command("ack_alarm", val)
        elif cmd in MANUAL:
            from .server import do_manual
            code, body = do_manual(self.bus, cmd, self.keys_allowed)
            return None if code == 200 else str(body.get("error"))[:40]
        else:
            return "unknown"
        return None
