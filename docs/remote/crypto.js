/* Pairing key -> topic and keys, seal and open. Mirrors mfs_pilot/web/remote.py (tests run both). */
"use strict";
(function (root) {
  const enc = new TextEncoder(), dec = new TextDecoder();
  const SALT = enc.encode("mfs-pilot/remote/v1");

  function parseKey(text) {
    const s = String(text).replace(/\s+/g, "");
    if (!/^[A-Za-z0-9_-]{43}$/.test(s)) throw new Error("key");
    const raw = atob(s.replace(/-/g, "+").replace(/_/g, "/") + "=");
    return Uint8Array.from(raw, c => c.charCodeAt(0));
  }

  async function derive(keyText) {
    const subtle = root.crypto.subtle;
    const base = await subtle.importKey("raw", parseKey(keyText), "HKDF", false, ["deriveBits"]);
    const bits = async (info, n) => new Uint8Array(await subtle.deriveBits(
      { name: "HKDF", hash: "SHA-256", salt: SALT, info: enc.encode(info) }, base, n * 8));
    const aes = async (info, use) => subtle.importKey("raw", await bits(info, 32), "AES-GCM", false, [use]);
    const hex = [...await bits("topic", 16)].map(b => b.toString(16).padStart(2, "0")).join("");
    return { topic: "mfsp1/" + hex, fromPc: await aes("pc-to-phone", "decrypt"), toPc: await aes("phone-to-pc", "encrypt") };
  }

  async function seal(key, topic, obj) {
    const iv = root.crypto.getRandomValues(new Uint8Array(12));
    const ct = new Uint8Array(await root.crypto.subtle.encrypt(
      { name: "AES-GCM", iv, additionalData: enc.encode(topic) }, key, enc.encode(JSON.stringify(obj))));
    const out = new Uint8Array(12 + ct.length);
    out.set(iv); out.set(ct, 12);
    return out;
  }

  async function open(key, topic, blob) {
    const plain = await root.crypto.subtle.decrypt(
      { name: "AES-GCM", iv: blob.subarray(0, 12), additionalData: enc.encode(topic) }, key, blob.subarray(12));
    return JSON.parse(dec.decode(plain));
  }

  /* Accept a status only when it is current and newer than the last one. -> "" or why not. */
  function checkStatus(m, last, nowS) {
    if (!m || m.v !== 1 || typeof m.t !== "number" || typeof m.n !== "string" || !m.s) return "shape";
    if (Math.abs(nowS - m.t) > 90) return "old";
    if (last && m.n === last.n && m.seq <= last.seq) return "replay";
    if (last && m.n !== last.n && m.t <= last.t) return "replay";
    return "";
  }

  const api = { parseKey, derive, seal, open, checkStatus };
  if (typeof module !== "undefined" && module.exports) module.exports = api; else root.MFSProto = api;
})(globalThis);
