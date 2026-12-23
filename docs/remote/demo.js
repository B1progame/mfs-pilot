/* ?demo=1 - fake status for looking at the page. No network, no stored key.
   &state=ready|paused|stale|off|wait|alarm|nodivert, &lang=de|en */
"use strict";
(function (root) {
  const q = new URLSearchParams(root.location.search);
  if (q.get("demo") !== "1") return;
  const state = q.get("state") || "";
  const s = {
    conn: true, status: "running", phase: "cruise", paused: false, air: true, found: true,
    from: "EDDF", to: "LEPA", alt: 34000, ias: 278, gs: 447, vs: 120, hdg: 213, lat: 45.812, lon: 5.934,
    dist: 402, eta: 3240, pct: 58, rate: 4, mode: "auto", want: null, divert_ok: state !== "nodivert",
    now: "Holding FL340 and following the flight plan", why: "Smooth air ahead, so the sim rate is raised to 4x",
    alarms: []
  };
  if (state === "ready") Object.assign(s, { status: "ready", phase: "preflight", air: false, alt: 364, ias: 0, gs: 0, vs: 0, pct: 0, rate: 1, eta: null, divert_ok: false, now: "Flight plan loaded", why: "Waiting for you to start" });
  if (state === "paused") s.paused = true;
  if (state === "off") s.off = true;
  if (state === "alarm") s.alarms = [
    { key: "wind", level: "warn", text: "Strong crosswind at destination", acked: false },
    { key: "fuel", level: "critical", text: "Fuel is below the planned reserve", acked: false }
  ];
  root.MFSDemo = { status: s, state, lang: q.get("lang") };
})(globalThis);
