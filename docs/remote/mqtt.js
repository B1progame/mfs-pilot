/* A very small MQTT 3.1.1 client over WebSocket: connect, one subscription, QoS 0 publish, ping. */
"use strict";
(function (root) {
  const enc = new TextEncoder(), dec = new TextDecoder();
  const MAX = 65536;
  const str = s => { const b = enc.encode(s); return [b.length >> 8, b.length & 255, ...b]; };

  function packet(head, body) {
    const len = [];
    let n = body.length;
    do { let d = n % 128; n = Math.floor(n / 128); if (n) d |= 128; len.push(d); } while (n);
    return new Uint8Array([head, ...len, ...body]);
  }

  /* opts: url, topic, onUp(), onDown(), onMessage(bytes) -> {publish(topic, bytes), close()} */
  function connect(opts) {
    let ws = null, buf = new Uint8Array(0), ping = 0, retry = 0, wait = 2000, closed = false, up = false, lastIn = 0;

    function send(p) { if (ws && ws.readyState === 1) ws.send(p); }

    function down() {
      clearInterval(ping);
      if (up) { up = false; opts.onDown(); }
      if (!closed) { clearTimeout(retry); retry = setTimeout(open, wait); wait = Math.min(30000, wait * 2); }
    }

    function handle(type, flags, body) {
      if (type === 2) {                                   // CONNACK
        if (body[1] !== 0) { ws.close(); return; }
        send(packet(0x82, [0, 1, ...str(opts.topic), 0]));
      } else if (type === 9) {                            // SUBACK
        if (body[2] === 0x80) { ws.close(); return; }
        up = true; wait = 2000; opts.onUp();
      } else if (type === 3) {                            // PUBLISH
        const n = (body[0] << 8) | body[1];
        const topic = dec.decode(body.subarray(2, 2 + n));
        const at = 2 + n + ((flags & 6) ? 2 : 0);
        if (topic === opts.topic && !(flags & 1)) opts.onMessage(body.slice(at));   // retained: ignored
      }
    }

    function data(chunk) {
      lastIn = Date.now();
      const joined = new Uint8Array(buf.length + chunk.length);
      joined.set(buf); joined.set(chunk, buf.length); buf = joined;
      for (;;) {
        let len = 0, mul = 1, i = 1;
        for (;;) {
          if (i >= buf.length) return;
          const d = buf[i++];
          len += (d & 127) * mul; mul *= 128;
          if (!(d & 128)) break;
          if (i > 4) { ws.close(); return; }
        }
        if (len > MAX) { ws.close(); return; }
        if (buf.length < i + len) return;
        const head = buf[0], body = buf.slice(i, i + len);
        buf = buf.slice(i + len);
        handle(head >> 4, head & 15, body);
      }
    }

    function open() {
      if (closed) return;
      buf = new Uint8Array(0);
      const sock = ws = new WebSocket(opts.url, ["mqtt"]);
      sock.binaryType = "arraybuffer";
      sock.onopen = () => {
        const id = "p" + [...root.crypto.getRandomValues(new Uint8Array(8))].map(b => b.toString(16)).join("");
        lastIn = Date.now();
        send(packet(0x10, [...str("MQTT"), 4, 2, 0, 60, ...str(id.slice(0, 23))]));
        ping = setInterval(() => {
          if (Date.now() - lastIn > 70000) sock.close(); else send(new Uint8Array([0xc0, 0]));
        }, 30000);
      };
      sock.onmessage = e => { if (sock === ws) data(new Uint8Array(e.data)); };
      sock.onclose = () => { if (sock === ws) down(); };
    }

    open();
    return {
      publish(topic, bytes) { if (up) send(packet(0x30, [...str(topic), ...bytes])); return up; },
      close() { closed = true; clearTimeout(retry); clearInterval(ping); send(new Uint8Array([0xe0, 0])); if (ws) ws.close(); }
    };
  }

  root.MFSMqtt = { connect };
})(globalThis);
