/* MFS Pilot ATC companion. UNVERIFIED against a live MSFS 2024 build.
 *
 * Forwards the stock ATC listener data (JS_LISTENER_ATC) to the external app over
 * CommBus event "MFS_PILOT.ATC.V1" as versioned JSON (see README for the schema),
 * and listens for "MFS_PILOT.ATC.CHOOSE" {"seq":n,"index":k}.
 * Also (experimental, read-only) observes JS_LISTENER_OBJECTIVES on "MFS_PILOT.MISSION.V1".
 */
(function () {
  "use strict";
  var EVENT_ATC = "MFS_PILOT.ATC.V1";
  var EVENT_MISSION = "MFS_PILOT.MISSION.V1";
  var EVENT_CHOOSE = "MFS_PILOT.ATC.CHOOSE";
  var MAX_BYTES = 48000;
  // The listener call that selects an option is NOT documented. Off by default: when off, a CHOOSE
  // request is acknowledged with handled:false and the Python side presses ATC_MENU_n instead.
  var CONFIG = { tryListenerChoose: false, chooseCall: "SELECT_ATC_OPTION" };

  var session = Date.now().toString(16);
  var seq = 0;
  var bus = null, atc = null, obj = null;
  var snap = { radio_on: null, prompt: "", options: [], active: [], playing: null, atis: "", dialogs: [] };
  var statusEl = null, listEl = null, errEl = null;

  function str(v, n) { try { return String(v == null ? "" : v).slice(0, n || 256); } catch (e) { return ""; } }
  function tr(v) { try { return str(Coherent.translate(v) || v, 256); } catch (e) { return str(v, 256); } }
  function has(o, k) { return Object.prototype.hasOwnProperty.call(o, k); }
  function setStatus(t) { if (statusEl) statusEl.textContent = t; }
  function fail(where, e) { if (errEl) errEl.textContent = where + ": " + str(e, 160); }

  function send(event, packet) {
    if (!bus) return;
    var encoded = JSON.stringify(packet);
    if (encoded.length > MAX_BYTES) { fail("send", "payload too large"); return; }
    try { Promise.resolve(bus.callSimConnect(event, encoded)).catch(function (e) { fail("commbus", e); }); }
    catch (e) { fail("commbus", e); }
  }

  function onAtc(source, d) {
    if (!d || typeof d !== "object") return;
    if (has(d, "IsOn") && typeof d.IsOn === "boolean") snap.radio_on = d.IsOn;
    if (has(d, "Prompt")) snap.prompt = tr(d.Prompt);
    if (has(d, "Options") && Array.isArray(d.Options)) snap.options = d.Options.slice(0, 32).map(tr);
    if (has(d, "OptionsActive") && Array.isArray(d.OptionsActive)) snap.active = d.OptionsActive.map(function (x) { return x === true; });
    if (has(d, "MessageBeingPlayed") && typeof d.MessageBeingPlayed === "boolean") snap.playing = d.MessageBeingPlayed;
    if (has(d, "LastATISMessage")) snap.atis = tr(d.LastATISMessage);
    if (has(d, "Dialogs") && Array.isArray(d.Dialogs)) {
      snap.dialogs = d.Dialogs.slice(-20).map(function (x) { return x && typeof x === "object" ? { from: tr(x.Emitter), text: tr(x.Message) } : null; }).filter(Boolean);
    }
    publishAtc(source);
  }

  function publishAtc(source) {
    var options = [], selectable = [], rank = 0;
    snap.options.forEach(function (label, i) {
      var active = snap.active.length ? snap.active[i] === true : true;
      var entry = { index: i + 1, text: label, active: active, menu_number: null };
      if (active && label) { rank += 1; entry.menu_number = rank; selectable.push(rank); }
      options.push(entry);
    });
    seq += 1;
    send(EVENT_ATC, {
      schema: "MFS_PILOT.ATC", v: 1, session: session, seq: seq, ts: Date.now(), kind: "atc",
      source_event: source, radio_on: snap.radio_on, prompt: snap.prompt, options: options,
      selectable: selectable, message_playing: snap.playing, atis: snap.atis, dialogs: snap.dialogs
    });
    render(options);
  }

  function render(options) {
    if (!listEl) return;
    listEl.textContent = "";
    options.forEach(function (o) {
      if (!o.active) return;
      var li = document.createElement("li");
      li.textContent = o.menu_number + ". " + o.text;
      listEl.appendChild(li);
    });
    setStatus("ATC forwarded, seq " + seq);
  }

  function onChoose(raw) {
    var req = null;
    try { req = typeof raw === "string" ? JSON.parse(raw) : raw; } catch (e) { req = null; }
    var ack = { schema: "MFS_PILOT.ATC", v: 1, session: session, seq: ++seq, ts: Date.now(), kind: "choose_ack",
                request_seq: req && req.seq, index: req && req.index, handled: false, reason: "" };
    if (!req || !Number.isInteger(req.index) || req.index < 1 || req.index > 10) ack.reason = "bad_request";
    else if (!CONFIG.tryListenerChoose || !atc) ack.reason = "listener_choose_disabled_press_ATC_MENU_n";
    else {
      try { atc.trigger(CONFIG.chooseCall, req.index - 1); ack.handled = true; }
      catch (e) { ack.reason = "listener_call_failed:" + str(e, 80); }
    }
    send(EVENT_ATC, ack);
  }

  function onObjectives(source, d) {
    seq += 1;
    var text = "";
    try { text = JSON.stringify(d); } catch (e) { text = ""; }
    send(EVENT_MISSION, { schema: "MFS_PILOT.MISSION", v: 1, session: session, seq: seq, ts: Date.now(),
                          kind: "mission_raw", source_event: source, raw: text.slice(0, 20000), experimental: true });
  }

  function init() {
    statusEl = document.getElementById("mp-status");
    listEl = document.getElementById("mp-options");
    errEl = document.getElementById("mp-error");
    try { bus = RegisterCommBusListener(); bus.on(EVENT_CHOOSE, onChoose); }
    catch (e) { fail("commbus_register", e); setStatus("CommBus unavailable"); }
    try {
      atc = RegisterViewListener("JS_LISTENER_ATC");
      ["UpdateATCAllData", "UpdateATCDialogsData", "UpdateATCPromptAndOptionsData",
       "UpdateATCATISData", "UpdateATCDRadioData"].forEach(function (name) {
        atc.on(name, function (d) { onAtc(name, d); });
      });
    } catch (e) { fail("atc_listener", e); setStatus("ATC listener unavailable"); }
    try {
      obj = RegisterViewListener("JS_LISTENER_OBJECTIVES");
      obj.on("UpdateMissionObjectives", function (d) { onObjectives("UpdateMissionObjectives", d); });
    } catch (e) { fail("objectives_listener", e); }
  }

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", init); else init();
})();
