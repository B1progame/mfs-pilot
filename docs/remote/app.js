"use strict";
(() => {
  const BROKER = "wss://broker.emqx.io:8084/mqtt";   // same broker as mfs_pilot/web/remote.py
  const P = globalThis.MFSProto, $ = id => document.getElementById(id);
  const STR = {
    de: {
      title: "Handy-Steuerung", pairT: "Mit deinem PC verbinden",
      pairP: "Öffne am PC die App, dann Einstellungen, Handy-Steuerung, Einschalten. Gib hier den Schlüssel ein.",
      keyL: "Schlüssel", remember: "Auf diesem Handy merken", connect: "Verbinden", badKey: "Das ist kein gültiger Schlüssel (43 Zeichen).",
      linking: "Verbinde ...", waiting: "Warte auf den PC. Ist die App offen und die Handy-Steuerung an?", live: "Verbunden",
      lost: "Keine Verbindung zum PC", off: "Am PC ausgeschaltet", clock: "Die Uhrzeit von Handy und PC passt nicht zusammen.",
      start: "Flug starten", takeover: "KI übernehmen", stop: "Stopp", pause: "Pause", resume: "Weiter",
      alt: "Höhe ft", ias: "Tempo kt", vs: "Steigen fpm", hdg: "Kurs", dist: "Noch NM", eta: "Ankunft in", gs: "Über Grund kt", pos: "Position",
      now: "Die KI macht", why: "Warum", alarms: "Meldungen", ack: "Gesehen", noAlarms: "Keine Meldungen",
      rate: "Simulationsrate", manual: "Von Hand", enter: "Enter drücken", atc_window: "ATC-Fenster", flaps_up: "Klappen ein", flaps_down: "Klappen aus",
      forget: "Trennen und Schlüssel vergessen", yes: "Ja", cancel: "Abbrechen",
      qStart: "Flug wirklich starten?", qTakeover: "Die KI übernimmt das Flugzeug. Wirklich?", qStop: "Die KI wirklich stoppen? Danach fliegst du selbst.",
      sent: "Gesendet ...", done: "Erledigt", noAnswer: "Keine Antwort vom PC",
      e_stale: "Zu alt, bitte nochmal", e_session: "App wurde neu gestartet, bitte nochmal", e_rate_limited: "Zu schnell, kurz warten",
      e_no_sim: "Kein Simulator verbunden", e_demo: "Demo: es wird nichts an das Spiel gesendet", e_running: "Der Flug läuft schon", e_failed: "Hat nicht geklappt",
      st: { waiting_sim: "Warte auf MSFS", connecting: "Verbinde mit MSFS", scanning: "Scanne Flug", ready: "Bereit", no_plan: "Kein Flugplan", running: "KI fliegt", complete: "Flug fertig", error: "Flug beendet" },
      ph: { preflight: "Vorflug", engine_start: "Motorstart", taxi_out: "Rollen ab", takeoff: "Start", climb: "Steigflug", cruise: "Reiseflug", descent: "Sinkflug", approach: "Anflug", landing: "Landung", rollout: "Ausrollen", taxi_in: "Rollen an", shutdown: "Abstellen", done: "Fertig" }
    },
    en: {
      title: "Phone control", pairT: "Connect to your PC",
      pairP: "On the PC open the app, then Settings, Phone control, Switch on. Enter the key here.",
      keyL: "Key", remember: "Remember on this phone", connect: "Connect", badKey: "That is not a valid key (43 characters).",
      linking: "Connecting ...", waiting: "Waiting for the PC. Is the app open and phone control on?", live: "Connected",
      lost: "No connection to the PC", off: "Switched off on the PC", clock: "The clocks of phone and PC do not match.",
      start: "Start flight", takeover: "AI take over", stop: "Stop", pause: "Pause", resume: "Resume",
      alt: "Altitude ft", ias: "Speed kt", vs: "Climb fpm", hdg: "Heading", dist: "NM to go", eta: "Arrival in", gs: "Ground kt", pos: "Position",
      now: "The AI is doing", why: "Why", alarms: "Alerts", ack: "Seen", noAlarms: "No alerts",
      rate: "Sim rate", manual: "By hand", enter: "Press Enter", atc_window: "ATC window", flaps_up: "Flaps up", flaps_down: "Flaps down",
      forget: "Disconnect and forget key", yes: "Yes", cancel: "Cancel",
      qStart: "Really start the flight?", qTakeover: "The AI takes over the aircraft. Sure?", qStop: "Really stop the AI? You fly yourself afterwards.",
      sent: "Sent ...", done: "Done", noAnswer: "No answer from the PC",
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
  let lang = store.get("mfsLang") || ((navigator.language || "de").startsWith("de") ? "de" : "en");
  const t = k => STR[lang][k] || k;

  let keys = null, client = null, last = null, gotAt = 0, up = false, offset = 0, badClock = false, queue = Promise.resolve();
  const pending = new Map();

  const hexId = () => [...crypto.getRandomValues(new Uint8Array(8))].map(b => b.toString(16).padStart(2, "0")).join("");

  async function send(cmd, val) {
    if (!keys || !client) return;
    const id = hexId(), msg = { v: 1, id, t: Date.now() / 1000 + offset, n: last ? last.n : "", cmd };
    if (val !== undefined) msg.val = val;
    const ok = client.publish(keys.topic + "/c", await P.seal(keys.toPc, keys.topic + "/c", msg));
    if (cmd === "hello") return;
    if (!ok) { note(t("lost")); return; }
    pending.set(id, setTimeout(() => { pending.delete(id); note(t("noAnswer")); }, 8000));
    note(t("sent"));
  }

  let noteTimer = 0;
  function note(text) {
    $("note").textContent = text;
    $("note").classList.add("show");
    clearTimeout(noteTimer);
    noteTimer = setTimeout(() => $("note").classList.remove("show"), 3500);
  }

  async function receive(bytes) {
    let m;
    try { m = await P.open(keys.fromPc, keys.topic + "/s", bytes); } catch (_) { return; }
    const why = P.checkStatus(m, last, Date.now() / 1000);
    badClock = why === "old";
    if (why) return;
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

  const num = (v, d = 0) => typeof v === "number" ? v.toFixed(d) : "-";
  const clockOf = s => {
    if (typeof s !== "number" || s < 0) return "-";
    const m = Math.round(s / 60);
    return m >= 60 ? Math.floor(m / 60) + " h " + (m % 60) + " min" : m + " min";
  };
  const text = (id, v) => { if ($(id).textContent !== v) $(id).textContent = v; };

  let alarmSig = "";
  function render() {
    const s = (last && last.s) || {}, age = Date.now() - gotAt;
    const off = !!s.off, live = up && !!last && !off && age < 15000;
    text("state", off ? t("off") : live ? t("live") : badClock ? t("clock") : !up ? t("linking") : last ? t("lost") : t("waiting"));
    $("state").classList.toggle("on", live);
    $("dash").classList.toggle("stale", !live);
    for (const b of $("dash").querySelectorAll("button[data-cmd]")) b.disabled = !live;
    if (!last || off) return;
    text("from", s.from || "----"); text("to", s.to || "----");
    text("stat", STR[lang].st[s.status] || "-");
    text("phase", STR[lang].ph[s.phase] || "-");
    $("pct").value = typeof s.pct === "number" ? s.pct : 0;
    text("alt", num(s.alt)); text("ias", num(s.ias)); text("vs", num(s.vs)); text("hdg", num(s.hdg));
    text("gs", num(s.gs)); text("dist", num(s.dist)); text("eta", clockOf(s.eta));
    text("pos", num(s.lat, 3) + "  " + num(s.lon, 3));
    text("now", s.now || "-"); text("why", s.why || "-");
    const run = s.status === "running";
    $("bGo").hidden = run;
    text("goT", t(s.air ? "takeover" : "start"));
    $("bStop").hidden = !run; $("bPause").hidden = !run && !s.paused;
    text("pauseT", t(s.paused ? "resume" : "pause"));
    $("bPause").classList.toggle("paused", !!s.paused);
    text("rateNow", num(s.rate, s.rate < 1 ? 2 : 0) + "x");
    for (const b of $("rates").children) {
      b.classList.toggle("on", b.dataset.r === "auto" ? s.mode === "auto" : s.mode === "manual" && +b.dataset.r === s.want);
    }
    const alarms = (s.alarms || []).filter(a => !a.acked), sig = lang + JSON.stringify(alarms);
    if (sig !== alarmSig) {
      alarmSig = sig;
      $("alarms").replaceChildren(...(alarms.length ? alarms.map(a => {
        const li = document.createElement("li"), span = document.createElement("span"), b = document.createElement("button");
        li.className = a.level === "critical" ? "critical" : a.level === "warn" ? "warn" : "info";
        span.textContent = a.text; b.textContent = t("ack"); b.dataset.cmd = "ack_alarm";
        b.onclick = () => send("ack_alarm", a.key);
        li.append(span, b);
        return li;
      }) : [Object.assign(document.createElement("li"), { className: "none", textContent: t("noAlarms") })]));
      for (const b of $("alarms").querySelectorAll("button")) b.disabled = !live;
    }
  }

  let asked = null;
  function confirmThen(question, run) {
    $("askQ").textContent = question; asked = run; $("ask").showModal();
  }

  async function connect(keyText, remember) {
    let k;
    try { k = await P.derive(keyText); } catch (_) { $("pairErr").textContent = t("badKey"); return; }
    if (remember) store.set("mfsPhoneKey", keyText.replace(/\s+/g, "")); else store.del("mfsPhoneKey");
    keys = k; last = null; gotAt = 0; $("key").value = ""; $("pairErr").textContent = "";
    $("pair").hidden = true; $("dash").hidden = false;
    client = globalThis.MFSMqtt.connect({
      url: BROKER, topic: k.topic + "/s",
      onUp: () => { up = true; send("hello"); render(); },
      onDown: () => { up = false; render(); },
      onMessage: b => { queue = queue.then(() => receive(b)).catch(() => {}); }   // in order
    });
    render();
  }

  function forget() {
    if (client) client.close();
    client = null; keys = null; last = null; up = false;
    store.del("mfsPhoneKey");
    $("dash").hidden = true; $("pair").hidden = false;
  }

  function applyLang() {
    document.documentElement.lang = lang;
    document.title = "MFS Pilot - " + t("title");
    for (const e of document.querySelectorAll("[data-t]")) e.textContent = t(e.dataset.t);
    alarmSig = "";
    if (keys) render();
  }

  if (window.top !== window.self) return;                       // never run inside someone else's frame
  $("lang").onclick = () => { lang = lang === "de" ? "en" : "de"; store.set("mfsLang", lang); applyLang(); };
  $("pairForm").onsubmit = e => { e.preventDefault(); connect($("key").value, $("remember").checked); };
  $("bGo").onclick = () => {
    const air = !!(last && last.s.air);
    confirmThen(t(air ? "qTakeover" : "qStart"), () => send(air ? "takeover" : "start"));
  };
  $("bStop").onclick = () => confirmThen(t("qStop"), () => send("stop"));
  $("bPause").onclick = () => send(last && last.s.paused ? "resume" : "pause");
  $("askYes").onclick = () => { $("ask").close(); if (asked) asked(); asked = null; };
  $("askNo").onclick = () => { $("ask").close(); asked = null; };
  for (const b of $("rates").children) b.onclick = () => send("sim_rate", b.dataset.r === "auto" ? "auto" : +b.dataset.r);
  for (const b of document.querySelectorAll("[data-manual]")) b.onclick = () => send(b.dataset.manual);
  $("forget").onclick = forget;
  setInterval(() => { if (up && !document.hidden) send("hello"); }, 10000);
  document.addEventListener("visibilitychange", () => { if (up && !document.hidden) send("hello"); });
  setInterval(() => { if (keys && !document.hidden) render(); }, 2000);
  applyLang();
  const saved = store.get("mfsPhoneKey");
  if (saved) { $("remember").checked = true; connect(saved, true); }
})();
