//! The routes of `web/server.py`, on the loopback address only.

use crate::store::{lock, Shared};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::time::Duration;

const INDEX: &str = include_str!("../ui/index.html");
const CSS: &str = include_str!("../ui/app.css");
const JS: &str = include_str!("../ui/app.js");

/// Window commands of the settings page ("fullscreen", "on_top:1").
pub type Shell = Arc<dyn Fn(&str) + Send + Sync>;

/// The preferred port keeps the page's saved settings; any free one if it is taken.
pub fn bind(port: u16) -> std::io::Result<TcpListener> {
    TcpListener::bind(("127.0.0.1", port)).or_else(|_| TcpListener::bind(("127.0.0.1", 0)))
}

pub fn serve(listener: TcpListener, store: Shared, shell: Shell) {
    for stream in listener.incoming().flatten() {
        let (store, shell) = (store.clone(), shell.clone());
        std::thread::spawn(move || {
            let _ = handle(stream, &store, &shell);
        });
    }
}

struct Request {
    method: String,
    path: String,
    query: String,
    host: String,
    origin: String,
    body: Value,
}

fn read(stream: &TcpStream) -> Option<Request> {
    let mut r = BufReader::new(stream).take(128 * 1024);
    let mut line = String::new();
    r.read_line(&mut line).ok()?;
    let mut parts = line.split_whitespace();
    let method = parts.next()?.to_string();
    let target = parts.next()?;
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    let (path, query) = (path.to_string(), query.to_string());
    let (mut host, mut origin, mut len) = (String::new(), String::new(), 0usize);
    loop {
        let mut h = String::new();
        if r.read_line(&mut h).ok()? == 0 || h.trim().is_empty() {
            break;
        }
        let Some((k, v)) = h.split_once(':') else { continue };
        match k.to_ascii_lowercase().as_str() {
            "host" => host = v.trim().to_string(),
            "origin" => origin = v.trim().to_string(),
            "content-length" => len = v.trim().parse().unwrap_or(0),
            _ => {}
        }
    }
    let mut body = vec![0; len.min(65536)];
    r.read_exact(&mut body).ok()?;
    let body = serde_json::from_slice(&body).unwrap_or(Value::Null);
    Some(Request { method, path, query, host, origin, body })
}

fn send(s: &mut TcpStream, code: u16, ctype: &str, body: &[u8]) -> std::io::Result<()> {
    write!(
        s,
        "HTTP/1.1 {code} OK\r\nContent-Type: {ctype}; charset=utf-8\r\nContent-Length: {}\r\n\
         Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    s.write_all(body)
}

fn send_json(s: &mut TcpStream, code: u16, v: &Value) -> std::io::Result<()> {
    send(s, code, "application/json", v.to_string().as_bytes())
}

/// No foreign site (DNS rebinding, cross-origin post) may read or steer the flight.
fn local(r: &Request) -> bool {
    let name = |h: &str| matches!(h.rsplit_once(':').map_or(h, |x| x.0), "127.0.0.1" | "localhost");
    name(&r.host) && (r.origin.is_empty() || r.origin.strip_prefix("http://") == Some(r.host.as_str()))
}

fn page() -> String {
    INDEX
        .replacen("</body>", "<link rel=\"stylesheet\" href=\"/app.css\">\n<script src=\"/app.js\"></script>\n</body>", 1)
}

fn handle(mut s: TcpStream, store: &Shared, shell: &Shell) -> std::io::Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(10)))?;
    s.set_write_timeout(Some(Duration::from_secs(10)))?;
    let Some(r) = read(&s) else { return Ok(()) };
    if !local(&r) {
        return send_json(&mut s, 403, &json!({"ok": false, "error": "forbidden"}));
    }
    match (r.method.as_str(), r.path.as_str()) {
        ("GET", "/" | "/index.html") => send(&mut s, 200, "text/html", page().as_bytes()),
        ("GET", "/app.css") => send(&mut s, 200, "text/css", CSS.as_bytes()),
        ("GET", "/app.js") => send(&mut s, 200, "text/javascript", JS.as_bytes()),
        ("GET", "/api/snapshot") => {
            let v = lock(store).snapshot(true);
            send_json(&mut s, 200, &v)
        }
        ("GET", "/api/stream") => stream(s, store, &r.query),
        ("GET", "/api/shell") => send_json(
            &mut s,
            200,
            &json!({"shell": true, "version": concat!(env!("CARGO_PKG_VERSION"), " (Rust)"),
                "autoupdate": false, "on_top": false}),
        ),
        ("GET", "/api/flights") => {
            let flights = lock(store).flights.clone();
            let secs: f64 = flights.iter().filter_map(|f| f["duration_s"].as_f64()).sum();
            let nm: f64 = flights.iter().filter_map(|f| f["distance_nm"].as_f64()).sum();
            let v = json!({"flights": flights, "routes": [], "earned": null, "version": "demo",
                "totals": {"flights": flights.len(), "seconds": secs, "distance_nm": nm}});
            send_json(&mut s, 200, &v)
        }
        ("GET", "/api/aircraft") => {
            let p = lock(store).profile.clone();
            send_json(&mut s, 200, &json!({"title": p["name"], "profile": p, "generic": false}))
        }
        ("GET", "/api/logs") => send_json(&mut s, 200, &json!({"atc": [], "intercom": []})),
        ("POST", "/api/shell") => {
            shell(r.body["cmd"].as_str().unwrap_or(""));
            send_json(&mut s, 200, &json!({"ok": true}))
        }
        ("POST", "/api/command") => {
            let name = r.body["name"].as_str().unwrap_or("").to_string();
            let res = lock(store).push_command(&name, r.body["value"].clone());
            match res {
                Ok(()) => send_json(&mut s, 200, &json!({"ok": true})),
                Err(e) => send_json(&mut s, 400, &json!({"ok": false, "error": e})),
            }
        }
        // the demo has no game to press keys in
        ("POST", "/api/manual") => send_json(&mut s, 409, &json!({"ok": false, "error": "demo"})),
        _ => send_json(&mut s, 404, &json!({"ok": false, "error": "not found"})),
    }
}

/// Server-sent events, five per second, only what is new.
fn stream(mut s: TcpStream, store: &Shared, query: &str) -> std::io::Result<()> {
    let arg = |k: &str| {
        query.split('&').filter_map(|p| p.split_once('=')).find(|p| p.0 == k).and_then(|p| p.1.parse::<u64>().ok())
    };
    let (mut ev, mut sa) = {
        let st = lock(store);
        (arg("since_event").unwrap_or(st.event_seq), arg("since_sample").unwrap_or(st.sample_seq))
    };
    let mut trk = arg("since_track").unwrap_or(0);
    let (mut route_rev, mut plan_rev) = (u64::MAX, u64::MAX);
    write!(s, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\n\r\n")?;
    loop {
        let msg = {
            let st = lock(store);
            let mut msg = json!({"snap": st.snapshot(false)});
            let events = st.events_since(ev);
            if let Some(last) = events.last() {
                ev = last["seq"].as_u64().unwrap_or(ev);
                msg["events"] = Value::Array(events);
            }
            let samples = st.samples_since(sa);
            if let Some(last) = samples.last() {
                sa = last["seq"].as_u64().unwrap_or(sa);
                msg["samples"] = Value::Array(samples);
            }
            if st.track_seq < trk {
                trk = 0;
            }
            let track = st.track_since(trk);
            if let Some(last) = track.last() {
                trk = last[0].as_u64().unwrap_or(trk);
                msg["track"] = Value::Array(track);
            }
            if st.route_rev != route_rev {
                route_rev = st.route_rev;
                msg["route"] = st.route();
            }
            if st.plan_rev != plan_rev {
                plan_rev = st.plan_rev;
                msg["plan"] = st.plan();
            }
            msg
        };
        write!(s, "data: {msg}\n\n")?;
        s.flush()?;
        std::thread::sleep(Duration::from_millis(200));
    }
}
