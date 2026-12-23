"""Phone control: a paired phone sees and steers this flight through a public MQTT broker.

OFF by default. The PC only connects outbound (TLS); nothing new listens on the network. Everything on the
wire is AES-256-GCM encrypted with keys derived from a 32 byte pairing key. Every paired device has its own
key (and so its own topic), known only to the desktop app and that device. The broker sees a random looking topic, message sizes and times - nothing else.
The page on the phone is docs/remote/; its crypto.js mirrors the functions at the top of this file.
"""
from __future__ import annotations

import base64
import collections
import getpass
import hashlib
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
PENDING_S = 300.0                   # a shown QR code is worthless after this unless a device used it
MAX_DEVICES = 8
NAME_LEN = 30
PAGE_URL = "https://b1progame.github.io/mfs-pilot/remote/"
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


def pair_url(key: bytes) -> str:
    """The key sits in the fragment: a browser never sends that part to the web server."""
    return f"{PAGE_URL}#pair={b64url(key)}"


def qr_image(text: str) -> str:
    """QR code as a data: URI, made here on the PC. "" if segno is not installed."""
    try:
        import segno
    except ImportError:
        return ""
    return segno.make(text, error="m", micro=False).png_data_uri(scale=6, border=4)


def device_id(key: bytes) -> str:
    return hashlib.sha256(b"mfs-device" + key).hexdigest()[:12]


def clean_name(value) -> str:
    """The label a device sends about itself is untrusted text."""
    if not isinstance(value, str):
        return ""
    return "".join(c for c in value[:200] if c.isprintable()).strip()[:NAME_LEN]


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
        "vs": _f(s.get("vs_fpm")), "hdg": _f(s.get("heading_mag", s.get("heading_true"))),
        "lat": _f(s.get("lat")), "lon": _f(s.get("lon")),
        "dist": _f(pg.get("dist_to_go_nm")), "eta": _f(pg.get("eta_wall_s")), "pct": _f(pg.get("overall_pct")),
        "rate": _f(s.get("sim_rate") or rate.get("actual") or 1.0),
        "mode": "manual" if rate.get("mode") == "manual" else "auto", "want": _f(rate.get("user_rate")),
        "now": scrub(mind.get("now")), "why": scrub(mind.get("why")),
        "alarms": [{"key": str(a.get("key"))[:40], "level": str(a.get("level"))[:10],
                    "text": scrub(a.get("text")), "acked": bool(a.get("acked"))}
                   for a in (snap.get("alarms") or [])[-6:]],
    }


class _Link:
    """What is kept in memory for one paired device."""

    def __init__(self, key: bytes, now: float):
        self.key = key
        self.topic, self.k_out, self.k_in = derive(key)
        self.tokens_t = now
        self.tokens = 8.0
        self.phone_t = -1e9
        self.sent = -1e9                       # monotonic time of the last status
        self.wake = False
        self.seq = 0
        self.seen: dict = {}                   # command id -> time it may be forgotten
        self.acks: collections.deque = collections.deque(maxlen=6)
        self.session = secrets.token_hex(8)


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
        self._links: dict = {}                 # device id -> _Link, only while switched on
        self._qr: tuple = ("", "")             # (device id, image)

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
        """-> (enabled, devices). Anything unreadable counts as off / not paired. Expired ones are left out."""
        try:
            d = json.loads(self.path.read_text("utf-8"))
            enabled = d.get("enabled") is True
            raw = d.get("devices")
            if raw is None:                    # the single key of earlier versions becomes one device
                raw = [{"key": d["key"], "name": "Gerät 1"}] if "key" in d else []
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return False, []
        devices = []
        for r in raw if isinstance(raw, list) else []:
            try:
                key = parse_key(r["key"])
                dev = {"id": device_id(key), "key": b64url(key), "name": clean_name(r.get("name")),
                       "added": float(r.get("added") or 0), "seen": float(r.get("seen") or 0),
                       "pending": r.get("pending") is True}
            except (ValueError, KeyError, TypeError, AttributeError):
                continue
            if not (dev["pending"] and self._clock() - dev["added"] >= PENDING_S):
                devices.append(dev)
        return enabled, devices[:MAX_DEVICES]

    def _save(self, enabled: bool, devices: list) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        keep = [{k: v for k, v in d.items() if k != "id"} for d in devices]
        tmp.write_text(json.dumps({"enabled": enabled, "devices": keep}, ensure_ascii=False), "utf-8")
        os.replace(tmp, self.path)

    def info(self) -> dict:
        """For the local desktop page only. The one place a key is handed out, and only that of the device
        that is being added right now."""
        with self._lock:
            self._expire()
            enabled, devices = self._load()
            now = self._clock()
            out = {"available": self.available(), "enabled": enabled, "connected": self._connected,
                   "max": MAX_DEVICES, "devices": []}
            for d in devices:
                link = self._links.get(d["id"])
                if d["pending"]:
                    if enabled:
                        key = parse_key(d["key"])
                        if self._qr[0] != d["id"]:
                            self._qr = (d["id"], qr_image(pair_url(key)))
                        out["pairing"] = {"id": d["id"], "key": d["key"], "url": pair_url(key), "qr": self._qr[1],
                                          "expires_in": max(0, int(d["added"] + PENDING_S - now))}
                    continue
                online = bool(link) and now - link.phone_t < PHONE_PRESENT_S
                out["devices"].append({"id": d["id"], "name": d["name"], "added": d["added"], "online": online,
                                       "seen": max(d["seen"], link.phone_t if link else 0) or None})
            return out

    def set_enabled(self, on: bool) -> None:
        self.close()                     # outside the lock: the network thread may be waiting for it
        with self._lock:
            _, devices = self._load()
            if not on and not self.path.exists():
                return
            self._save(on, devices)
            if on:
                self.start()

    def add_device(self) -> str:
        """A new key, waiting PENDING_S for its device. -> "" or why not."""
        with self._lock:
            enabled, devices = self._load()
            if not enabled:
                return "off"
            devices = [d for d in devices if not d["pending"]]       # only one open QR code at a time
            if len(devices) >= MAX_DEVICES:
                return "full"
            key = secrets.token_bytes(32)
            devices.append({"id": device_id(key), "key": b64url(key), "name": "", "added": self._clock(),
                            "seen": 0, "pending": True})
            self._save(enabled, devices)
            self._sync(devices)
            return ""

    def remove(self, ident: Optional[str] = None) -> None:
        """Forget one device, or all of them (None)."""
        with self._lock:
            enabled, devices = self._load()
            devices = [] if ident is None else [d for d in devices if d["id"] != ident]
            if self.path.exists():
                self._save(enabled, devices)
            self._sync(devices)

    def _expire(self) -> None:
        with self._lock:
            enabled, devices = self._load()
            gone = set(self._links) - {d["id"] for d in devices}
            if gone:
                self._save(enabled, devices)
                self._sync(devices)

    def _sync(self, devices: list) -> None:
        """Bring the subscriptions in line with the stored devices (only while running)."""
        if self._client is None:
            return
        wanted = {d["id"]: d for d in devices}
        for ident in [i for i in self._links if i not in wanted]:
            link = self._links[ident]
            try:
                if self._connected:                      # tell the device, then stop listening to it
                    self._client.publish(link.topic + "/s", self.status_blob(link, removed=True))
                    self._client.unsubscribe(link.topic + "/c")
            except Exception:  # noqa: BLE001
                pass
            del self._links[ident]
        for ident, d in wanted.items():
            if ident not in self._links:
                link = self._links[ident] = _Link(parse_key(d["key"]), self._clock())
                if self._connected:
                    self._client.subscribe(link.topic + "/c")

    # ---- connection -------------------------------------------------------
    def start(self) -> bool:
        """Connect when the user has switched phone control on. Never raises."""
        with self._lock:
            enabled, devices = self._load()
            if not enabled or self._client is not None or not self.available():
                return False
            try:
                self._links = {d["id"]: _Link(parse_key(d["key"]), self._clock()) for d in devices}
                self._client = self._connect()
            except Exception as e:  # noqa: BLE001 - phone control must never take the app down
                self._client, self._links = None, {}
                self.bus.push_event("warn", f"Phone control not started: {type(e).__name__}")
                return False
            self._halt = threading.Event()
            self._thread = threading.Thread(target=self._run, args=(self._halt,), name="mfs-pilot-phone",
                                            daemon=True)
            self._thread.start()
            return True

    def _connect(self):
        import paho.mqtt.client as mqtt
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="m" + secrets.token_hex(8))
        c.tls_set()                                     # system CA store, certificate and host name checked
        c.max_queued_messages_set(4 * MAX_DEVICES)

        def on_connect(client, userdata, flags, reason, props):
            if not reason.is_failure:
                with self._lock:
                    self._connected = True
                    for link in self._links.values():
                        client.subscribe(link.topic + "/c")
                self._wake.set()

        def on_disconnect(*_):
            self._connected = False

        def on_message(client, userdata, msg):
            if not msg.retain:
                self.receive(msg.topic, msg.payload)

        c.on_connect, c.on_disconnect, c.on_message = on_connect, on_disconnect, on_message
        c.reconnect_delay_set(2, 60)
        c.connect_async(self.broker[0], self.broker[1], keepalive=60)
        c.loop_start()
        return c

    def receive(self, topic: str, blob: bytes) -> str:
        with self._lock:
            for ident, link in self._links.items():
                if topic == link.topic + "/c":
                    return self.handle(ident, blob)
        return "off"

    def close(self) -> None:
        with self._lock:
            client, self._client = self._client, None
            links, self._links = list(self._links.values()), {}
            self._halt.set()
            self._wake.set()
        if client is not None:
            try:
                if self._connected:
                    sent = [client.publish(k.topic + "/s", self.status_blob(k, off=True)) for k in links]
                    if sent:
                        sent[-1].wait_for_publish(1.0)
                client.disconnect()
                client.loop_stop()
            except Exception:  # noqa: BLE001
                pass
        self._connected = False

    def status_blob(self, link: _Link, off: bool = False, removed: bool = False) -> bytes:
        with self._lock:
            link.seq += 1
            if removed:
                status = {"off": True, "removed": True}
            else:
                status = {"off": True} if off else phone_status(self.bus.get_snapshot(False))
            msg = {"v": 1, "t": round(self._clock(), 2), "n": link.session, "seq": link.seq,
                   "ack": list(link.acks), "s": status}
        return seal(link.k_out, link.topic + "/s", msg)

    def _run(self, halt: threading.Event) -> None:
        while not halt.is_set():
            self._wake.wait(0.25)
            self._wake.clear()
            if halt.is_set():
                break
            try:
                self._expire()
                self._publish_due()
            except Exception:  # noqa: BLE001
                pass

    def _publish_due(self) -> None:
        with self._lock:
            client, now = self._client, time.monotonic()
            if client is None or not self._connected:
                return
            for link in self._links.values():
                gap = FAST_S if self._clock() - link.phone_t < PHONE_PRESENT_S else SLOW_S
                if now - link.sent >= gap or (link.wake and now - link.sent >= 0.2):
                    link.sent, link.wake = now, False
                    client.publish(link.topic + "/s", self.status_blob(link))

    # ---- commands ---------------------------------------------------------
    def handle(self, ident: str, blob: bytes) -> str:
        """One message on a device's topic. -> "ok" or why it was refused (messages that do not
        decrypt are dropped silently: they are not from that device)."""
        with self._lock:
            link = self._links.get(ident)
            if link is None:
                return "off"
            if len(blob) > MAX_COMMAND_BYTES:
                return "oversize"
            try:
                m = open_(link.k_in, link.topic + "/c", bytes(blob))
                cid, cmd, t = m["id"], m["cmd"], float(m["t"])
                if not (isinstance(cid, str) and re.fullmatch(r"[0-9a-f]{16}", cid) and isinstance(cmd, str)):
                    raise ValueError("shape")
            except Exception:  # noqa: BLE001 - wrong key, forged or garbage
                return "bad"
            now = self._clock()
            link.seen = {k: v for k, v in link.seen.items() if v > now}
            if not abs(now - t) <= MAX_AGE_S:
                return self._refuse(link, cid, "stale", cmd)
            if cid in link.seen:
                return "duplicate"
            if len(link.seen) >= 500:
                return "rate_limited"
            link.seen[cid] = now + 2 * MAX_AGE_S + 5
            if cmd == "hello":                          # "a phone is watching": changes nothing on the flight
                first = now - link.phone_t >= PHONE_PRESENT_S
                link.phone_t = now
                if not self._seen_device(ident, m.get("val")):
                    return "off"
                if first:
                    link.wake = True
                    self._wake.set()
                return "ok"
            if m.get("n") != link.session:
                return self._refuse(link, cid, "session", cmd)
            link.tokens = min(8.0, link.tokens + max(0.0, now - link.tokens_t))        # 1 per second, burst 8
            link.tokens_t = now
            if cmd not in ("stop", "pause"):            # stopping must always work
                if link.tokens < 1.0:
                    return self._refuse(link, cid, "rate_limited", cmd)
                link.tokens -= 1.0
            link.phone_t = now
            if not self._seen_device(ident, None):
                return "off"
            try:
                err = self._execute(cmd, m.get("val"))
            except Exception:  # noqa: BLE001
                err = "failed"
            if err:
                return self._refuse(link, cid, err, cmd)
            link.acks.append({"id": cid, "ok": True})
            link.wake = True
            self._wake.set()
            return "ok"

    def _seen_device(self, ident: str, label) -> bool:
        """Note that a device used its key: the first time ends "pending". False: it is no longer paired."""
        enabled, devices = self._load()
        d = next((d for d in devices if d["id"] == ident), None)
        if d is None:                                   # expired this very moment
            self._expire()
            return False
        now = self._clock()
        if d["pending"] or now - d["seen"] >= 60:
            if d["pending"]:
                d["pending"], d["added"] = False, now
                d["name"] = clean_name(label) or "Gerät"
            d["seen"] = now
            self._save(enabled, devices)
        return True

    def _refuse(self, link: _Link, cid: str, why: str, cmd: str) -> str:
        if cmd != "hello":
            link.acks.append({"id": cid, "ok": False, "err": why})
            link.wake = True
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
