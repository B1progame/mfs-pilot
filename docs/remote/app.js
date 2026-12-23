"use strict";
(() => {
  const BROKER = "wss://broker.emqx.io:8084/mqtt";   // same broker as mfs_pilot/web/remote.py
  const P = globalThis.MFSProto, D = globalThis.MFSDemo, $ = id => document.getElementById(id);
  const STR = {
    de: {
      title: "Handy-Steuerung", pairT: "Mit deinem PC verbinden",
      pairP: "Sieh deinem Flug zu und steuere die KI vom Handy oder Tablet aus.",
      step1: "Öffne am PC die App MFS Pilot.",
      step2: "Gehe zu Einstellungen, Handy-Steuerung, und wähle Gerät hinzufügen.",
      step3: "Scanne den QR-Code mit der Kamera. Ohne Kamera: Schlüssel unten einfügen.",
      keyL: "Schlüssel", remember: "Auf diesem Gerät merken", connect: "Verbinden", badKey: "Das ist kein gültiger Schlüssel (43 Zeichen).",
      privacy: "Alles zwischen Gerät und PC ist Ende-zu-Ende verschlüsselt. Per QR-Code verbundene Geräte merken sich die Verbindung.",
      removed: "Diese Verbindung wurde am PC entfernt.",
      linking: "Verbinde", waiting: "Warte auf den PC", live: "Verbunden", lost: "PC offline", off: "Am PC aus", clock: "Uhrzeit falsch",
      h_linking: "Verbindung wird aufgebaut.", h_waiting: "Ist die App offen und die Handy-Steuerung an?",
      h_lost: "Alte Daten von vor {a}. Steuerung gesperrt.", h_off: "Die Handy-Steuerung wurde am PC ausgeschaltet.",
      h_clock: "Die Uhrzeit von Gerät und PC passt nicht zusammen. Stelle beide auf automatisch.",
      start: "Flug starten", takeover: "KI übernehmen", stop: "Stopp", pause: "Pause", resume: "Weiter",
      alt: "Höhe ft", ias: "Tempo kt", vs: "Steigen fpm", hdg: "Kurs", dist: "Noch NM", eta: "Ankunft in", gs: "Über Grund kt", pos: "Position", done_pct: "Geschafft",
      instruments: "Instrumente", now: "Die KI macht", why: "Warum", alarms: "Meldungen", ack: "Gesehen", noAlarms: "Keine Meldungen", east: "O",
      tabFlight: "Flug", tabControl: "Steuern",
      rate: "Simulationsrate", manual: "Von Hand", enter: "Enter drücken", atc_window: "ATC-Fenster", flaps_up: "Klappen ein", flaps_down: "Klappen aus",
      forget: "Trennen und Schlüssel vergessen", cancel: "Abbrechen",
      qStart: "Flug wirklich starten?", qTakeover: "Die KI übernimmt das Flugzeug. Wirklich?", qStop: "Die KI wirklich stoppen? Danach fliegst du selbst.",
      emergency: "Notfall", divert: "Notlandung", divertHint: "Die KI sucht den nächsten geeigneten Flughafen und landet dort.",
      qDivert: "Notlandung einleiten?", divertMore: "Der aktuelle Flugplan wird abgebrochen. Die KI fliegt zum nächsten geeigneten Flughafen.",
      sure: "Ja, ich will jetzt notlanden",
      sent: "Gesendet", done: "Erledigt", noAnswer: "Keine Antwort vom PC", demo: "Demo: nichts wird gesendet",
      e_stale: "Zu alt, bitte nochmal", e_session: "App wurde neu gestartet, bitte nochmal", e_rate_limited: "Zu schnell, kurz warten",
      e_no_sim: "Kein Simulator verbunden", e_demo: "Demo: es wird nichts an das Spiel gesendet", e_running: "Der Flug läuft schon", e_failed: "Hat nicht geklappt",
      st: { waiting_sim: "Warte auf MSFS", connecting: "Verbinde mit MSFS", scanning: "Scanne Flug", ready: "Bereit", no_plan: "Kein Flugplan", running: "KI fliegt", complete: "Flug fertig", error: "Flug beendet" },
      ph: { preflight: "Vorflug", engine_start: "Motorstart", taxi_out: "Rollen ab", takeoff: "Start", climb: "Steigflug", cruise: "Reiseflug", descent: "Sinkflug", approach: "Anflug", landing: "Landung", rollout: "Ausrollen", taxi_in: "Rollen an", shutdown: "Abstellen", done: "Fertig" }
    },
    en: {
      title: "Phone control", pairT: "Connect to your PC",
      pairP: "Watch your flight and steer the AI from your phone or tablet.",
      step1: "Open the MFS Pilot app on your PC.",
      step2: "Go to Settings, Phone control, and choose Add device.",
      step3: "Scan the QR code with your camera. No camera: paste the key below.",
      keyL: "Key", remember: "Remember on this device", connect: "Connect", badKey: "That is not a valid key (43 characters).",
      privacy: "Everything between this device and your PC is end-to-end encrypted. Devices connected by QR code remember the connection.",
      removed: "This connection was removed on the PC.",
      linking: "Connecting", waiting: "Waiting for PC", live: "Connected", lost: "PC offline", off: "Off on the PC", clock: "Clock mismatch",
      h_linking: "Setting up the connection.", h_waiting: "Is the app open and phone control on?",
      h_lost: "Old data from {a} ago. Controls are locked.", h_off: "Phone control was switched off on the PC.",
      h_clock: "The clocks of this device and the PC do not match. Set both to automatic.",
      start: "Start flight", takeover: "AI take over", stop: "Stop", pause: "Pause", resume: "Resume",
      alt: "Altitude ft", ias: "Speed kt", vs: "Climb fpm", hdg: "Heading", dist: "NM to go", eta: "Arrival in", gs: "Ground kt", pos: "Position", done_pct: "Completed",
      instruments: "Instruments", now: "The AI is doing", why: "Why", alarms: "Alerts", ack: "Seen", noAlarms: "No alerts", east: "E",
      tabFlight: "Flight", tabControl: "Control",
      rate: "Sim rate", manual: "By hand", enter: "Press Enter", atc_window: "ATC window", flaps_up: "Flaps up", flaps_down: "Flaps down",
      forget: "Disconnect and forget key", cancel: "Cancel",
      qStart: "Really start the flight?", qTakeover: "The AI takes over the aircraft. Sure?", qStop: "Really stop the AI? You fly yourself afterwards.",
      emergency: "Emergency", divert: "Emergency landing", divertHint: "The AI looks for the nearest suitable airport and lands there.",
      qDivert: "Start an emergency landing?", divertMore: "The current flight plan is abandoned. The AI flies to the nearest suitable airport.",
      sure: "Yes, I want to land now",
      sent: "Sent", done: "Done", noAnswer: "No answer from the PC", demo: "Demo: nothing is sent",
      e_stale: "Too old, try again", e_session: "The app restarted, try again", e_rate_limited: "Too fast, wait a moment",
      e_no_sim: "No simulator connected", e_demo: "Demo: nothing is sent to the game", e_running: "The flight is already running", e_failed: "That did not work",
      st: { waiting_sim: "Waiting for MSFS", connecting: "Connecting to MSFS", scanning: "Scanning flight", ready: "Ready", no_plan: "No flight plan", running: "AI flying", complete: "Flight done", error: "Flight ended" },
      ph: { preflight: "Preflight", engine_start: "Engine start", taxi_out: "Taxi out", takeoff: "Takeoff", climb: "Climb", cruise: "Cruise", descent: "Descent", approach: "Approach", landing: "Landing", rollout: "Rollout", taxi_in: "Taxi in", shutdown: "Shutdown", done: "Done" }
    }
  };
  const store = {
    get(k) { try { return localStorage.getItem(k); } catch (_) { return null; } },
    set(k, v) { try { localStorage.setItem(k, v); } catch (_) { /* private mode */ } },
    del(k) { try { localStorage.removeItem(k); } catch (_) { /* private mode */ } }
  };
  let lang = (D && D.lang) || store.get("mfsLang") || ((navigator.language || "de").startsWith("de") ? "de" : "en");
  if (!STR[lang]) lang = "en";
  const t = k => STR[lang][k] || k;

  let keys = null, client = null, last = null, gotAt = 0, up = false, live = false, offset = 0, badClock = false, queue = Promise.resolve();
  const pending = new Map();

  const hexId = () => [...crypto.getRandomValues(new Uint8Array(8))].map(b => b.toString(16).padStart(2, "0")).join("");

  async function send(cmd, val) {
    if (D) { if (cmd !== "hello") note(t("demo")); return; }
    if (!keys || !client) return;
    const id = hexId(), msg = { v: 1, id, t: Date.now() / 1000 + offset, n: last ? last.n : "", cmd };
    if (cmd === "hello") val = deviceLabel();
    if (val !== undefined) msg.val = val;
    const ok = client.publish(keys.topic + "/c", await P.seal(keys.toPc, keys.topic + "/c", msg));
    if (cmd === "hello") return;
    if (!ok) { note(t("lost")); return; }
    pending.set(id, setTimeout(() => { pending.delete(id); note(t("noAnswer")); }, 8000));
    note(t("sent"));
  }

  function deviceLabel() {                        // shown in the app's device list
    const ua = navigator.userAgent;
    if (/iPad/.test(ua) || (/Macintosh/.test(ua) && navigator.maxTouchPoints > 1)) return "iPad";
    const m = /iPhone|Android|Windows|Macintosh|Linux/.exec(ua);
    return m ? (m[0] === "Macintosh" ? "Mac" : m[0]) : "Browser";
  }

  let noteTimer = 0;
  function note(text) {
    $("note").textContent = text;
    $("note").classList.add("show");
    clearTimeout(noteTimer);
    noteTimer = setTimeout(() => $("note").classList.remove("show"), 3500);
  }

  /* A new alert pops up over the page, so nothing underneath moves. */
  let toastTimer = 0;
  const seen = new Set();
  const levelOf = a => a.level === "critical" ? "critical" : a.level === "warn" ? "warn" : "info";
  function toast(alarms) {
    const news = alarms.filter(a => !seen.has(a.key));
    for (const a of news) seen.add(a.key);
    if (!alarms.length) $("toast").hidden = true;
    if (!news.length) return;
    const a = news.find(x => x.level === "critical") || news[0];
    $("toast").textContent = a.text;
    $("toast").className = levelOf(a);
    $("toast").hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { $("toast").hidden = true; }, a.level === "critical" ? 20000 : 7000);
  }

  async function receive(bytes) {
    if (!keys) return;
    let m;
    try { m = await P.open(keys.fromPc, keys.topic + "/s", bytes); } catch (_) { return; }
    const why = P.checkStatus(m, last, Date.now() / 1000);
    badClock = why === "old";
    if (why) return;
    if (m.s.removed) { forget(); $("pairErr").textContent = t("removed"); return; }
    const fresh = !last || last.n !== m.n;
    last = m; gotAt = Date.now(); offset = m.t - Date.now() / 1000;
    if (fresh) send("hello");
    for (const a of m.ack || []) {
      if (!pending.has(a.id)) continue;
      clearTimeout(pending.get(a.id)); pending.delete(a.id);
      note(a.ok ? t("done") : (STR[lang]["e_" + a.err] || t("e_failed")));
    }
    render();
  }

  const isNum = v => typeof v === "number" && isFinite(v);
  const num = (v, d = 0) => isNum(v) ? v.toLocaleString(lang, { minimumFractionDigits: d, maximumFractionDigits: d }) : "-";
  const clockOf = s => {
    if (!isNum(s) || s < 0) return "-";
    const m = Math.round(s / 60);
    return m >= 60 ? Math.floor(m / 60) + " h " + (m % 60) + " min" : m + " min";
  };
  const text = (id, v) => { if ($(id).textContent !== v) $(id).textContent = v; };
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

  const svg = (tag, attrs) => {
    const e = document.createElementNS("http://www.w3.org/2000/svg", tag);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    return e;
  };
  /* A scrolling scale: the fixed pointer in the middle marks the current value. */
  function tape(id, step) {
    const g = svg("g", {}), rows = [];
    for (let i = -3; i <= 3; i++) {
      const line = svg("line", { x1: 20, x2: 34 }), label = svg("text", { x: 42 });
      const half = svg("line", { x1: 26, x2: 34 });
      g.append(line, half, label); rows.push({ i, line, half, label });
    }
    $(id).append(g, svg("path", { class: "lubber", d: "M4 39l12 7-12 7z" }), svg("line", { class: "mark", x1: 16, x2: 36, y1: 46, y2: 46 }));
    return value => {
      g.setAttribute("visibility", isNum(value) ? "visible" : "hidden");
      if (!isNum(value)) return;
      const base = Math.round(value / step), gap = 30;
      for (const r of rows) {
        const v = (base + r.i) * step, y = 46 - (v - value) / step * gap;
        r.line.setAttribute("y1", y); r.line.setAttribute("y2", y);
        r.half.setAttribute("y1", y + gap / 2); r.half.setAttribute("y2", y + gap / 2);
        r.label.setAttribute("y", y + 4);
        r.label.textContent = v < 0 ? "" : String(v);
      }
    };
  }
  const tapeIas = tape("tapeIas", 20), tapeAlt = tape("tapeAlt", 500);

  function drawRoute(pct) {
    const p = isNum(pct) ? clamp(pct, 0, 100) : 0, arc = $("arc"), len = arc.getTotalLength();
    if (!len) return;                                    // not laid out yet
    const at = len * p / 100, a = arc.getPointAtLength(at), b = arc.getPointAtLength(Math.min(len, at + 1)), c = arc.getPointAtLength(Math.max(0, at - 1));
    $("flown").setAttribute("stroke-dasharray", p + " 100");
    $("ship").setAttribute("transform", `translate(${a.x} ${a.y}) rotate(${Math.atan2(b.y - c.y, b.x - c.x) * 180 / Math.PI})`);
  }

  let alarmSig = "";
  function renderAlarms(alarms) {
    const sig = lang + JSON.stringify(alarms);
    if (sig === alarmSig) return;
    alarmSig = sig;
    $("alarms").replaceChildren(...(alarms.length ? alarms.map(a => {
      const li = document.createElement("li"), span = document.createElement("span"), b = document.createElement("button");
      li.className = levelOf(a);
      span.textContent = a.text; b.textContent = t("ack"); b.className = "btn"; b.type = "button"; b.dataset.cmd = "ack_alarm"; b.disabled = !live;
      b.onclick = () => send("ack_alarm", a.key);
      li.append(span, b);
      return li;
    }) : [Object.assign(document.createElement("li"), { className: "none", textContent: t("noAlarms") })]));
    $("badge").hidden = !alarms.length; text("badge", String(alarms.length));
    toast(alarms);
  }

  function render() {
    if (D && D.state !== "stale" && D.state !== "wait") gotAt = Date.now();
    const s = (last && last.s) || {}, age = Date.now() - gotAt;
    const off = !!s.off;
    live = up && !!last && !off && age < 15000;
    const why = off ? "off" : live ? "live" : badClock ? "clock" : !up ? "linking" : last ? "lost" : "waiting";
    text("stateT", t(why));
    $("state").className = "chip " + why;
    text("fresh", live ? "" : t("h_" + why).replace("{a}", clockOf(Math.max(60, age / 1000))));
    $("dash").classList.toggle("stale", !live);
    for (const b of document.querySelectorAll("button[data-cmd]")) b.disabled = !live;
    syncAsk();
    if (!last || off) { renderAlarms([]); return; }
    text("from", s.from || "----"); text("to", s.to || "----");
    text("stat", STR[lang].st[s.status] || "-");
    text("phase", STR[lang].ph[s.phase] || "-");
    $("pct").value = isNum(s.pct) ? s.pct : 0;
    text("pctT", isNum(s.pct) ? num(s.pct) + " %" : "-");
    drawRoute(s.pct);
    text("alt", num(s.alt)); text("ias", num(s.ias)); text("vs", (s.vs > 0 ? "+" : "") + num(s.vs)); text("hdg", isNum(s.hdg) ? num(s.hdg) + "°" : "-");
    tapeAlt(s.alt); tapeIas(s.ias);
    $("needle").setAttribute("transform", `rotate(${clamp((s.vs || 0) / 2000, -1, 1) * 90} 60 66)`);
    $("rose").setAttribute("transform", `rotate(${-(s.hdg || 0)} 60 48)`);
    text("cE", t("east"));
    for (const c of $("rose").querySelectorAll("text")) {        // letters stay upright while the card turns
      c.setAttribute("transform", `rotate(${s.hdg || 0} ${c.getAttribute("x")} ${c.getAttribute("y") - 4})`);
    }
    text("gs", num(s.gs)); text("dist", num(s.dist)); text("eta", clockOf(s.eta));
    text("pos", isNum(s.lat) && isNum(s.lon) ? s.lat.toFixed(3) + "  " + s.lon.toFixed(3) : "-");
    text("now", s.now || "-"); text("why", s.why || "-");
    const run = s.status === "running";
    $("bGo").hidden = run;
    text("goT", t(s.air ? "takeover" : "start"));
    $("bStop").hidden = !run; $("bPause").hidden = !run && !s.paused;
    text("pauseT", t(s.paused ? "resume" : "pause"));
    $("pauseI").setAttribute("d", s.paused ? "M8 5.5v13l10.5-6.5z" : "M8.5 5.5v13M15.5 5.5v13");
    $("bPause").classList.toggle("on", !!s.paused);
    text("rateNow", num(s.rate, s.rate < 1 ? 2 : 0) + "x");
    for (const b of $("rates").children) {
      const on = b.dataset.r === "auto" ? s.mode === "auto" : s.mode === "manual" && +b.dataset.r === s.want;
      b.classList.toggle("on", on); b.setAttribute("aria-pressed", String(on));
    }
    $("divertCard").hidden = s.divert_ok !== true;
    renderAlarms((s.alarms || []).filter(a => !a.acked));
  }

  let asked = null, needSure = false;
  function syncAsk() { $("askYes").disabled = !live || (needSure && !$("askSure").checked); }
  function confirmThen(question, yes, run, opts = {}) {
    needSure = !!opts.sure;
    $("askQ").textContent = question; asked = run;
    $("askMore").textContent = opts.more || ""; $("askMore").hidden = !opts.more;
    $("askSureRow").hidden = !needSure; $("askSure").checked = false;
    $("askYes").textContent = yes;
    $("askYes").className = "btn " + (opts.danger ? "stop" : "pri");
    syncAsk();
    $("ask").showModal();
  }
  function closeAsk() { $("ask").close(); asked = null; }

  function show(view) {
    $("dash").dataset.view = view;
    for (const b of $("tabs").children) {
      if (b.dataset.tab === view) b.setAttribute("aria-current", "page"); else b.removeAttribute("aria-current");
    }
    window.scrollTo(0, 0);
    if (last) drawRoute(last.s.pct);
  }

  function showDash(on) {
    $("pair").hidden = on;
    for (const id of ["dash", "bar", "state"]) $(id).hidden = !on;
    document.body.classList.toggle("flying", on);
  }

  async function connect(keyText, remember) {
    let k;
    try { k = await P.derive(keyText); } catch (_) { $("pairErr").textContent = t("badKey"); return; }
    if (remember) store.set("mfsPhoneKey", keyText.replace(/\s+/g, "")); else store.del("mfsPhoneKey");
    keys = k; last = null; gotAt = 0; $("key").value = ""; $("pairErr").textContent = "";
    showDash(true); show("flight");
    if (client) client.close();
    up = false;
    client = globalThis.MFSMqtt.connect({
      url: BROKER, topic: k.topic + "/s",
      onUp: () => { up = true; send("hello"); render(); },
      onDown: () => { up = false; render(); },
      onMessage: b => { queue = queue.then(() => receive(b)).catch(() => {}); }   // in order
    });
    render();
  }

  function forget() {
    if (D) { note(t("demo")); return; }
    if (client) client.close();
    client = null; keys = null; last = null; up = false; live = false;
    store.del("mfsPhoneKey");
    seen.clear(); alarmSig = ""; $("toast").hidden = true;
    showDash(false);
  }

  function applyLang() {
    document.documentElement.lang = lang;
    document.title = "MFS Pilot - " + t("title");
    for (const e of document.querySelectorAll("[data-t]")) e.textContent = t(e.dataset.t);
    alarmSig = "";
    if (keys || D) render();
  }

  if (window.top !== window.self) return;                       // never run inside someone else's frame

  /* The QR code opens this page with #pair=<key>. Take the key and remove it from the address at once. */
  function takePairKey() {
    const m = /^#pair=(.*)$/.exec(location.hash);
    if (!m) return "";
    history.replaceState(null, "", location.pathname + location.search);
    try { P.parseKey(m[1]); } catch (_) { $("pairErr").textContent = t("badKey"); return ""; }
    return m[1];
  }
  const scanned = takePairKey();
  window.addEventListener("hashchange", () => {                 // a new code scanned while the page is open
    const k = takePairKey();
    if (k && !D) { seen.clear(); alarmSig = ""; connect(k, true); }
  });
  $("lang").onclick = () => { lang = lang === "de" ? "en" : "de"; store.set("mfsLang", lang); applyLang(); };
  $("pairForm").onsubmit = e => { e.preventDefault(); connect($("key").value, $("remember").checked); };
  $("bGo").onclick = () => {
    const air = !!(last && last.s.air);
    confirmThen(t(air ? "qTakeover" : "qStart"), t(air ? "takeover" : "start"), () => send(air ? "takeover" : "start"));
  };
  $("bStop").onclick = () => confirmThen(t("qStop"), t("stop"), () => send("stop"), { danger: true });
  $("bDivert").onclick = () => confirmThen(t("qDivert"), t("divert"), () => send("divert"), { danger: true, sure: true, more: t("divertMore") });
  $("bPause").onclick = () => send(last && last.s.paused ? "resume" : "pause");
  $("askSure").onchange = syncAsk;
  $("askYes").onclick = () => { const run = asked; closeAsk(); if (run) run(); };
  $("askNo").onclick = closeAsk;
  $("ask").onclick = e => { if (e.target === $("ask")) closeAsk(); };   // tap outside the sheet
  for (const b of $("rates").children) b.onclick = () => send("sim_rate", b.dataset.r === "auto" ? "auto" : +b.dataset.r);
  for (const b of document.querySelectorAll("[data-manual]")) b.onclick = () => send(b.dataset.manual);
  for (const b of $("tabs").children) b.onclick = () => show(b.dataset.tab);
  $("toast").onclick = () => { $("toast").hidden = true; show("alarms"); $("alarms").scrollIntoView({ block: "nearest" }); };
  $("forget").onclick = forget;
  setInterval(() => { if (up && !document.hidden) send("hello"); }, 10000);
  document.addEventListener("visibilitychange", () => { if (up && !document.hidden) send("hello"); });
  setInterval(() => { if ((keys || D) && !document.hidden) render(); }, 2000);
  if (D) {
    up = true;
    if (D.state !== "wait") { last = { s: D.status }; gotAt = Date.now() - (D.state === "stale" ? 240000 : 0); }
    showDash(true);
    applyLang();
    return;
  }
  applyLang();
  const saved = scanned || store.get("mfsPhoneKey");
  if (saved) { $("remember").checked = true; connect(saved, true); }
})();
