#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod updater;

use std::collections::VecDeque;
use std::io::{BufRead, BufReader};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::json;
use tauri::menu::{Menu, MenuItem};
use tauri::tray::{TrayIconBuilder, TrayIconEvent};
use tauri::{AppHandle, Emitter, Manager, PhysicalPosition, PhysicalSize, RunEvent, WindowEvent};
use tauri_plugin_global_shortcut::{Code, GlobalShortcutExt, Modifiers, Shortcut, ShortcutState};
use tauri_plugin_notification::NotificationExt;

const LOG_MAX: usize = 800;
const PY_CHECK: &str = "import importlib.util as u,sys;\
sys.exit(0 if all(u.find_spec(m) for m in ('numpy','SimConnect','mss','win32api','rapidocr_onnxruntime','paho','cryptography')) else 1)";

#[derive(Clone)]
struct Step {
    id: &'static str,
    label: &'static str,
    state: &'static str, // pending | run | ok | warn | fail
    detail: String,
}

fn fresh_steps() -> Vec<Step> {
    [
        ("root", "Projektordner"),
        ("admin", "Administratorrechte"),
        ("python", "Python 3.11+"),
        ("venv", "Virtuelle Umgebung (.venv)"),
        ("pkgs", "Python-Pakete"),
        ("backend", "Pilot-Backend"),
        ("msfs", "MSFS gefunden"),
        ("conn", "SimConnect verbunden"),
    ]
    .iter()
    .map(|(id, label)| Step { id, label, state: "pending", detail: String::new() })
    .collect()
}

struct Shared {
    child: Mutex<Option<Child>>,
    log: Mutex<VecDeque<String>>,
    quitting: AtomicBool,
    running: AtomicBool, // a supervisor thread is alive
    on_top: AtomicBool,
    port: AtomicU16,
    start_port: u16,
    demo: bool,
    steps: Mutex<Vec<Step>>,
    error: Mutex<Option<(String, String)>>,
    splash_url: Mutex<Option<tauri::Url>>,
}

fn parse_args() -> (u16, bool) {
    let a: Vec<String> = std::env::args().collect();
    let mut port = 8791;
    if let Some(i) = a.iter().position(|x| x == "--port") {
        if let Some(p) = a.get(i + 1).and_then(|v| v.parse().ok()) {
            port = p;
        }
    }
    (port, a.iter().any(|x| x == "--demo"))
}

/// Walk up from the exe / cwd / build dir until pyproject.toml is found.
fn find_root() -> Option<PathBuf> {
    let mut starts: Vec<PathBuf> = Vec::new();
    if let Ok(e) = std::env::current_exe() {
        starts.push(e);
    }
    if let Ok(c) = std::env::current_dir() {
        starts.push(c);
    }
    #[cfg(debug_assertions)] // keep build-machine paths out of the shipped exe
    starts.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")));
    for s in starts {
        let mut p = Some(s.as_path());
        while let Some(d) = p {
            if d.join("pyproject.toml").is_file() && d.join("mfs_pilot").is_dir() {
                return Some(d.to_path_buf());
            }
            p = d.parent();
        }
    }
    None
}

fn quiet(cmd: &mut Command) -> &mut Command {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000); // CREATE_NO_WINDOW
    }
    cmd
}

/// Returns the version string if this interpreter is >= 3.11.
fn probe_python(prog: &str, lead: &[&str]) -> Option<String> {
    let mut c = Command::new(prog);
    quiet(c.args(lead).args([
        "-c",
        "import sys;print('%d.%d.%d'%sys.version_info[:3]);sys.exit(0 if sys.version_info>=(3,11) else 3)",
    ]));
    let out = c.stdin(Stdio::null()).stderr(Stdio::null()).output().ok()?;
    if out.status.success() {
        Some(String::from_utf8_lossy(&out.stdout).trim().to_string())
    } else {
        None
    }
}

fn emit_state(app: &AppHandle, sh: &Shared) {
    let steps: Vec<_> = sh
        .steps
        .lock()
        .unwrap()
        .iter()
        .map(|s| json!({"id": s.id, "label": s.label, "state": s.state, "detail": s.detail}))
        .collect();
    let err = sh.error.lock().unwrap().clone().map(|(t, h)| json!({"title": t, "hint": h}));
    let _ = app.emit("setup-state", json!({"steps": steps, "error": err}));
}

fn set_step(app: &AppHandle, sh: &Shared, id: &str, state: &'static str, detail: &str) {
    {
        let mut g = sh.steps.lock().unwrap();
        if let Some(s) = g.iter_mut().find(|s| s.id == id) {
            if s.state == state && s.detail == detail {
                return;
            }
            s.state = state;
            s.detail = detail.to_string();
        }
    }
    emit_state(app, sh);
}

fn fail(app: &AppHandle, sh: &Shared, id: &str, detail: &str, title: &str, hint: &str) {
    *sh.error.lock().unwrap() = Some((title.to_string(), hint.to_string()));
    set_step(app, sh, id, "fail", detail);
    emit_state(app, sh);
    status(app, title);
}

fn push_log(app: &AppHandle, sh: &Shared, line: String) {
    {
        let mut l = sh.log.lock().unwrap();
        if l.len() >= LOG_MAX {
            l.pop_front();
        }
        l.push_back(line.clone());
    }
    let _ = app.emit("backend-log", line);
}

fn status(app: &AppHandle, s: &str) {
    let _ = app.emit("backend-status", s.to_string());
}

fn free_port(start: u16) -> Option<u16> {
    (start..start.saturating_add(40)).find(|p| TcpListener::bind(("127.0.0.1", *p)).is_ok())
}

/// What the settings page asks of the shell; the backend prints it on its output.
fn shell_command(app: &AppHandle, sh: &Arc<Shared>, cmd: &str) {
    match cmd {
        "check_update" => updater::check_now(app.clone(), sh.clone()),
        "autoupdate:1" => updater::set_enabled(app, true),
        "autoupdate:0" => updater::set_enabled(app, false),
        "on_top:1" => set_on_top(app, sh, true),
        "on_top:0" => set_on_top(app, sh, false),
        "fullscreen" => toggle_fullscreen(app.clone()),
        _ => {}
    }
}

fn set_on_top(app: &AppHandle, sh: &Shared, v: bool) {
    sh.on_top.store(v, Ordering::SeqCst);
    if let Some(w) = app.get_webview_window("main") {
        let _ = w.set_always_on_top(v);
    }
    updater::save(app, "on_top", serde_json::json!(v));
}

/// Spawn `cmd`, stream its output into the log, return the exit success.
/// The child lives in `sh.child` so Quit / kill_child can stop it.
fn run_logged(app: &AppHandle, sh: &Arc<Shared>, mut cmd: Command) -> (bool, Duration) {
    quiet(&mut cmd);
    cmd.stdout(Stdio::piped()).stderr(Stdio::piped()).stdin(Stdio::null()).env("PYTHONIOENCODING", "utf-8");
    let started = Instant::now();
    let mut child = match cmd.spawn() {
        Ok(c) => c,
        Err(e) => {
            push_log(app, sh, format!("Start fehlgeschlagen: {e}"));
            return (false, started.elapsed());
        }
    };
    let streams: Vec<Box<dyn std::io::Read + Send>> = [
        child.stdout.take().map(|o| Box::new(o) as Box<dyn std::io::Read + Send>),
        child.stderr.take().map(|o| Box::new(o) as Box<dyn std::io::Read + Send>),
    ]
    .into_iter()
    .flatten()
    .collect();
    *sh.child.lock().unwrap() = Some(child);
    let hs: Vec<_> = streams
        .into_iter()
        .map(|r| {
            let (a, s) = (app.clone(), sh.clone());
            std::thread::spawn(move || {
                for line in BufReader::new(r).lines().map_while(Result::ok) {
                    if let Some(cmd) = line.trim().strip_prefix("MFS_SHELL:") {
                        shell_command(&a, &s, cmd);
                        continue;
                    }
                    push_log(&a, &s, line);
                }
            })
        })
        .collect();
    let ok = loop {
        std::thread::sleep(Duration::from_millis(300));
        let mut g = sh.child.lock().unwrap();
        match g.as_mut().map(|c| c.try_wait()) {
            Some(Ok(None)) => {}
            Some(Ok(Some(st))) => {
                *g = None;
                break st.success();
            }
            _ => {
                *g = None;
                break false;
            }
        }
    };
    for h in hs {
        let _ = h.join();
    }
    (ok, started.elapsed())
}

struct RunGuard(Arc<Shared>);
impl Drop for RunGuard {
    fn drop(&mut self) {
        self.0.running.store(false, Ordering::SeqCst);
    }
}

/// Environment checks; returns (root, python program, leading args) or None after reporting an error.
fn prepare(app: &AppHandle, sh: &Arc<Shared>) -> Option<(PathBuf, String, Vec<String>)> {
    *sh.steps.lock().unwrap() = fresh_steps();
    *sh.error.lock().unwrap() = None;
    emit_state(app, sh);

    set_step(app, sh, "root", "run", "");
    let Some(root) = find_root() else {
        fail(app, sh, "root", "pyproject.toml nicht gefunden", "Projektordner nicht gefunden",
            "Die App muss aus dem mfs-pilot-Ordner laufen (Start-Desktop.cmd oder MFS-Pilot.exe im Repo-Root).");
        return None;
    };
    set_step(app, sh, "root", "ok", &root.to_string_lossy());

    #[cfg(windows)]
    {
        if is_elevated() {
            set_step(app, sh, "admin", "ok", "ja (SimConnect darf sich verbinden)");
        } else {
            set_step(app, sh, "admin", "ok",
                "nicht noetig (nur wenn MSFS selbst als Administrator laeuft)");
        }
    }
    #[cfg(not(windows))]
    set_step(app, sh, "admin", "ok", "nicht noetig");

    // Python: the venv one if present, otherwise a system one (only needed to create the venv).
    set_step(app, sh, "python", "run", "");
    let venv_py = root.join(".venv").join("Scripts").join("python.exe");
    let venv_ok = venv_py.is_file();
    let sys_py: Option<(String, Vec<String>, String)> = if venv_ok {
        None
    } else {
        probe_python("py", &["-3"])
            .map(|v| ("py".to_string(), vec!["-3".to_string()], v))
            .or_else(|| probe_python("python", &[]).map(|v| ("python".to_string(), vec![], v)))
    };
    if venv_ok {
        match probe_python(&venv_py.to_string_lossy(), &[]) {
            Some(v) => set_step(app, sh, "python", "ok", &format!("{v} (.venv)")),
            None => {
                fail(app, sh, "python", ".venv-Python defekt oder < 3.11", ".venv ist unbrauchbar",
                    "Ordner .venv loeschen und Wiederholen - die App legt ihn neu an (Python 3.11+ noetig).");
                return None;
            }
        }
    } else if let Some((_, _, v)) = &sys_py {
        set_step(app, sh, "python", "ok", &format!("{v} (System)"));
    } else {
        fail(app, sh, "python", "kein Python 3.11+ gefunden", "Python 3.11 oder neuer fehlt",
            "Python von python.org installieren (Haken bei \"Add python.exe to PATH\"), danach Wiederholen.");
        return None;
    }

    // venv
    if !venv_ok {
        let (prog, lead, _) = sys_py.unwrap();
        set_step(app, sh, "venv", "run", "wird angelegt ...");
        push_log(app, sh, "$ python -m venv .venv".into());
        let mut c = Command::new(&prog);
        c.current_dir(&root).args(&lead).args(["-m", "venv", ".venv"]);
        let (ok, _) = run_logged(app, sh, c);
        if !ok || !venv_py.is_file() {
            fail(app, sh, "venv", "venv konnte nicht erstellt werden", ".venv konnte nicht angelegt werden",
                "Schreibrechte im Projektordner pruefen (OneDrive-Sync pausieren?) und Wiederholen. Details im Log.");
            return None;
        }
        set_step(app, sh, "venv", "ok", "neu angelegt");
    } else {
        set_step(app, sh, "venv", "ok", "vorhanden");
    }
    let py = venv_py.to_string_lossy().into_owned();

    // packages
    set_step(app, sh, "pkgs", "run", "pruefe ...");
    let have = {
        let mut c = Command::new(&py);
        quiet(c.current_dir(&root).args(["-c", PY_CHECK]));
        c.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null())
            .status().map(|s| s.success()).unwrap_or(false)
    };
    if have {
        set_step(app, sh, "pkgs", "ok", "vollstaendig");
    } else {
        set_step(app, sh, "pkgs", "run", "pip install -e .[ocr,dev] (kann einige Minuten dauern)");
        push_log(app, sh, "$ pip install -e .[ocr,dev]".into());
        let mut c = Command::new(&py);
        c.current_dir(&root).args(["-m", "pip", "install", "--disable-pip-version-check", "-e", ".[ocr,dev]"]);
        let (ok, _) = run_logged(app, sh, c);
        if !ok {
            if sh.quitting.load(Ordering::SeqCst) {
                return None;
            }
            fail(app, sh, "pkgs", "pip install fehlgeschlagen", "Python-Pakete konnten nicht installiert werden",
                "Internetverbindung pruefen und Wiederholen. Details im Log (unten rechts).");
            return None;
        }
        set_step(app, sh, "pkgs", "ok", "installiert");
    }
    Some((root, py, vec![]))
}

fn supervise(app: AppHandle, sh: Arc<Shared>) {
    let _guard = RunGuard(sh.clone());
    let Some((root, py, lead)) = prepare(&app, &sh) else { return };
    let Some(port) = free_port(sh.start_port) else {
        fail(&app, &sh, "backend", "kein freier Port", "Kein freier Port gefunden",
            "Ein anderes Programm blockiert die Ports ab 8791. Beenden und Wiederholen.");
        return;
    };
    sh.port.store(port, Ordering::SeqCst);
    let mut backoff = 1u64;
    let mut quick_fails = 0;
    while !sh.quitting.load(Ordering::SeqCst) {
        set_step(&app, &sh, "backend", "run", &format!("startet auf Port {port} ..."));
        let mut cmd = Command::new(&py);
        cmd.current_dir(&root).args(&lead).args(["-u", "-m", "mfs_pilot.cli"]);
        // No --no-browser flag exists: the browser only opens with --open, which we never pass.
        if sh.demo {
            cmd.args(["ui-demo", "--port", &port.to_string()]);
        } else {
            cmd.args(["auto", "--port", &port.to_string()]);
        }
        push_log(&app, &sh, format!("$ mfs_pilot.cli {} --port {port}", if sh.demo { "ui-demo" } else { "auto" }));
        let (_, dur) = run_logged(&app, &sh, cmd);
        if sh.quitting.load(Ordering::SeqCst) {
            break;
        }
        if dur > Duration::from_secs(30) {
            backoff = 1;
            quick_fails = 0;
        } else if dur < Duration::from_secs(10) {
            quick_fails += 1;
        }
        if quick_fails >= 3 {
            fail(&app, &sh, "backend", "stuerzt beim Start ab", "Das Pilot-Backend startet nicht",
                "Die letzten Log-Zeilen zeigen den Fehler (Log anzeigen). Danach Wiederholen.");
            return;
        }
        set_step(&app, &sh, "backend", "warn", &format!("beendet - Neustart in {backoff}s"));
        status(&app, &format!("Backend beendet. Neustart in {backoff}s (siehe Log)."));
        std::thread::sleep(Duration::from_secs(backoff));
        backoff = (backoff * 2).min(15);
    }
}

fn start_supervisor(app: &AppHandle, sh: &Arc<Shared>) {
    if sh.running.swap(true, Ordering::SeqCst) {
        return;
    }
    sh.quitting.store(false, Ordering::SeqCst);
    let (a, s) = (app.clone(), sh.clone());
    std::thread::spawn(move || supervise(a, s));
}

fn msfs_running() -> bool {
    let mut c = Command::new("tasklist");
    quiet(c.args(["/FO", "CSV", "/NH"]));
    c.stdin(Stdio::null()).stderr(Stdio::null()).output()
        .map(|o| String::from_utf8_lossy(&o.stdout).to_lowercase().contains("flightsimulator"))
        .unwrap_or(false)
}

fn dig(v: &serde_json::Value, keys: &[&str]) -> Option<f64> {
    for sect in ["progress", "state", "controller", "extra", "setup", "career"] {
        if let Some(o) = v.get(sect).and_then(|x| x.as_object()) {
            for k in keys {
                if let Some(n) = o.get(*k).and_then(|x| x.as_f64()) {
                    return Some(n);
                }
            }
        }
    }
    None
}

fn poll(app: AppHandle, sh: Arc<Shared>) {
    let agent = ureq::AgentBuilder::new().timeout(Duration::from_secs(3)).build();
    let mut shown = false;
    let mut fails = 0u32;
    let mut last_ev: Option<i64> = None;
    let mut last_phase = String::new();
    let mut last_msfs = Instant::now() - Duration::from_secs(60);
    loop {
        if sh.quitting.load(Ordering::SeqCst) && !sh.running.load(Ordering::SeqCst) {
            std::thread::sleep(Duration::from_secs(1));
            continue;
        }
        if last_msfs.elapsed() > Duration::from_secs(5) {
            last_msfs = Instant::now();
            if msfs_running() {
                set_step(&app, &sh, "msfs", "ok", "laeuft");
            } else {
                set_step(&app, &sh, "msfs", "warn", "nicht gestartet - MSFS starten und Flug laden");
            }
        }
        let port = sh.port.load(Ordering::SeqCst);
        let base = format!("http://127.0.0.1:{port}");
        let r = if port == 0 {
            None
        } else {
            agent.get(&format!("{base}/api/snapshot")).call().ok().and_then(|r| r.into_json::<serde_json::Value>().ok())
        };
        let Some(v) = r else {
            if port != 0 {
                fails += 1;
                if shown && fails >= 6 {
                    // Backend gone: go back to the splash so the user sees what happens.
                    shown = false;
                    if let (Some(w), Some(u)) = (app.get_webview_window("main"), sh.splash_url.lock().unwrap().clone()) {
                        let _ = w.navigate(u);
                    }
                    set_step(&app, &sh, "backend", "warn", "antwortet nicht mehr");
                    status(&app, "Backend antwortet nicht mehr ...");
                }
            }
            std::thread::sleep(Duration::from_secs(1));
            continue;
        };
        fails = 0;
        set_step(&app, &sh, "backend", "ok", &format!("laeuft auf Port {port}"));
        let connected = v.get("connected").and_then(|c| c.as_bool()).unwrap_or(false);
        if connected {
            set_step(&app, &sh, "conn", "ok", "Pilot ist mit dem Simulator verbunden");
        } else {
            set_step(&app, &sh, "conn", "run", "wartet auf SimConnect (MSFS starten und Flug laden)");
        }
        if !shown {
            shown = true;
            status(&app, "Backend bereit - Dashboard wird geladen ...");
            if let Some(w) = app.get_webview_window("main") {
                if let Ok(u) = base.parse() {
                    let _ = w.navigate(u);
                }
            }
        }
        let phase = v.get("phase").and_then(|p| p.as_str()).unwrap_or("").to_string();
        let pct = dig(&v, &["overall_pct", "progress_pct", "percent", "pct", "progress"])
            .map(|p| if p <= 1.0 { p * 100.0 } else { p });
        let mut label = if phase.is_empty() { "idle".to_string() } else { phase.clone() };
        if let Some(p) = pct {
            label = format!("{label} {:.0}%", p);
        }
        let title = format!("MFS Pilot - {label}");
        if let Some(w) = app.get_webview_window("main") {
            let _ = w.set_title(&title);
        }
        if let Some(t) = app.tray_by_id("tray") {
            let _ = t.set_tooltip(Some(&title));
        }

        let notify = |t: &str, b: &str| {
            let _ = app.notification().builder().title(t).body(b).show();
        };
        let seq = v.get("event_seq").and_then(|x| x.as_i64()).unwrap_or(0);
        if let Some(prev) = last_ev {
            if let Some(evs) = v.get("events").and_then(|e| e.as_array()) {
                for e in evs {
                    if e.get("seq").and_then(|s| s.as_i64()).unwrap_or(0) <= prev {
                        continue;
                    }
                    let lvl = e.get("level").and_then(|s| s.as_str()).unwrap_or("");
                    let txt = e.get("text").and_then(|s| s.as_str()).unwrap_or("");
                    if matches!(lvl, "alarm" | "alert" | "error" | "crit" | "critical") {
                        notify("MFS Pilot Alarm", txt);
                    }
                }
            }
        }
        last_ev = Some(seq);
        if phase != last_phase {
            if !last_phase.is_empty()
                && matches!(phase.as_str(), "done" | "complete" | "completed" | "parked" | "shutdown")
            {
                notify("MFS Pilot", "Flug abgeschlossen.");
            }
            last_phase = phase;
        }
        std::thread::sleep(Duration::from_secs(2));
    }
}

/// Emergency stop: POST the `kill` command straight to the backend, independent of the page.
fn send_kill(app: &AppHandle) {
    let sh = app.state::<Arc<Shared>>();
    let port = sh.port.load(Ordering::SeqCst);
    let app = app.clone();
    std::thread::spawn(move || {
        let msg = if port == 0 {
            "Backend laeuft noch nicht - nichts zu stoppen.".to_string()
        } else {
            let url = format!("http://127.0.0.1:{port}/api/command");
            match ureq::post(&url).timeout(Duration::from_secs(3)).send_json(json!({"name": "kill"})) {
                Ok(_) => "Kill-Befehl gesendet.".to_string(),
                Err(e) => format!("Kill-Befehl fehlgeschlagen: {e}"),
            }
        };
        let _ = app.notification().builder().title("MFS Pilot NOTAUS").body(&msg).show();
    });
}

#[tauri::command]
fn get_log(sh: tauri::State<Arc<Shared>>) -> Vec<String> {
    sh.log.lock().unwrap().iter().cloned().collect()
}

#[tauri::command]
fn get_state(sh: tauri::State<Arc<Shared>>) -> serde_json::Value {
    let steps: Vec<_> = sh
        .steps
        .lock()
        .unwrap()
        .iter()
        .map(|s| json!({"id": s.id, "label": s.label, "state": s.state, "detail": s.detail}))
        .collect();
    let err = sh.error.lock().unwrap().clone().map(|(t, h)| json!({"title": t, "hint": h}));
    json!({"steps": steps, "error": err})
}

#[tauri::command]
fn retry(app: AppHandle, sh: tauri::State<Arc<Shared>>) {
    let sh: Arc<Shared> = sh.inner().clone();
    kill_child(&sh);
    // Give a still-running supervisor a moment to notice and exit, then start a fresh one.
    std::thread::spawn(move || {
        for _ in 0..40 {
            if !sh.running.load(Ordering::SeqCst) {
                break;
            }
            std::thread::sleep(Duration::from_millis(250));
        }
        start_supervisor(&app, &sh);
    });
}

#[tauri::command]
fn toggle_fullscreen(app: AppHandle) {
    if let Some(w) = app.get_webview_window("main") {
        let f = w.is_fullscreen().unwrap_or(false);
        let _ = w.set_fullscreen(!f);
    }
}

#[tauri::command]
fn toggle_on_top(app: AppHandle, sh: tauri::State<Arc<Shared>>) -> bool {
    let v = !sh.on_top.load(Ordering::SeqCst);
    set_on_top(&app, &sh, v);
    v
}

#[cfg(windows)]
fn is_elevated() -> bool {
    use windows_sys::Win32::Foundation::CloseHandle;
    use windows_sys::Win32::Security::{GetTokenInformation, TokenElevation, TOKEN_ELEVATION, TOKEN_QUERY};
    use windows_sys::Win32::System::Threading::{GetCurrentProcess, OpenProcessToken};
    unsafe {
        let mut tok = std::ptr::null_mut();
        if OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &mut tok) == 0 {
            return false;
        }
        let mut e = TOKEN_ELEVATION { TokenIsElevated: 0 };
        let mut ret = 0u32;
        let ok = GetTokenInformation(
            tok,
            TokenElevation,
            &mut e as *mut _ as *mut _,
            std::mem::size_of::<TOKEN_ELEVATION>() as u32,
            &mut ret,
        );
        CloseHandle(tok);
        ok != 0 && e.TokenIsElevated != 0
    }
}

#[cfg(windows)]
fn relaunch_elevated() -> bool {
    use windows_sys::Win32::UI::Shell::ShellExecuteW;
    let wide = |s: &str| -> Vec<u16> { s.encode_utf16().chain(Some(0)).collect() };
    let Ok(exe) = std::env::current_exe() else { return false };
    let args: Vec<String> = std::env::args().skip(1).map(|a| format!("\"{a}\"")).collect();
    let r = unsafe {
        ShellExecuteW(std::ptr::null_mut(), wide("runas").as_ptr(), wide(&exe.to_string_lossy()).as_ptr(),
                      wide(&args.join(" ")).as_ptr(), std::ptr::null(), 1)
    };
    (r as isize) > 32
}
#[cfg(not(windows))]
fn relaunch_elevated() -> bool { false }

#[tauri::command]
fn relaunch_admin(app: AppHandle, sh: tauri::State<Arc<Shared>>) -> bool {
    // Free the port first so the elevated instance can bind it.
    sh.quitting.store(true, Ordering::SeqCst);
    kill_child(&sh);
    if relaunch_elevated() {
        app.exit(0);
        true
    } else {
        sh.quitting.store(false, Ordering::SeqCst);
        false
    }
}

fn kill_child(sh: &Shared) {
    if let Some(mut c) = sh.child.lock().unwrap().take() {
        #[cfg(windows)]
        {
            let _ = Command::new("taskkill").args(["/F", "/T", "/PID", &c.id().to_string()])
                .stdout(Stdio::null()).stderr(Stdio::null()).status();
        }
        let _ = c.kill();
        let _ = c.wait();
    }
}

fn show_main(app: &AppHandle) {
    if let Some(w) = app.get_webview_window("main") {
        let _ = w.show();
        let _ = w.unminimize();
        let _ = w.set_focus();
    }
}

fn main() {
    let (start_port, demo) = parse_args();
    let shared = Arc::new(Shared {
        child: Mutex::new(None),
        log: Mutex::new(VecDeque::new()),
        quitting: AtomicBool::new(false),
        running: AtomicBool::new(false),
        on_top: AtomicBool::new(false),
        port: AtomicU16::new(0),
        start_port,
        demo,
        steps: Mutex::new(fresh_steps()),
        error: Mutex::new(None),
        splash_url: Mutex::new(None),
    });
    let sh_run = shared.clone();

    let kill_sc = Shortcut::new(Some(Modifiers::CONTROL | Modifiers::ALT), Code::KeyK);
    let f11 = Shortcut::new(None, Code::F11);
    let f12 = Shortcut::new(None, Code::F12);

    let app = tauri::Builder::default()
        .plugin(tauri_plugin_single_instance::init(|app, _, _| show_main(app)))
        .plugin(tauri_plugin_notification::init())
        .plugin(tauri_plugin_window_state::Builder::default().build())
        .plugin(
            tauri_plugin_global_shortcut::Builder::new()
                .with_handler(move |app, sc, ev| {
                    if ev.state() != ShortcutState::Pressed {
                        return;
                    }
                    if *sc == kill_sc || *sc == f12 {
                        send_kill(app);
                    } else if *sc == f11 {
                        toggle_fullscreen(app.clone());
                    }
                })
                .build(),
        )
        .manage(shared.clone())
        .invoke_handler(tauri::generate_handler![
            get_log, get_state, retry, relaunch_admin, toggle_fullscreen, toggle_on_top
        ])
        .setup(move |app| {
            let open = MenuItem::with_id(app, "open", "Oeffnen", true, None::<&str>)?;
            let full = MenuItem::with_id(app, "full", "Vollbild (F11)", true, None::<&str>)?;
            let top = MenuItem::with_id(app, "top", "Immer im Vordergrund", true, None::<&str>)?;
            let kill = MenuItem::with_id(app, "kill", "NOTAUS (Strg+Alt+K)", true, None::<&str>)?;
            let quit = MenuItem::with_id(app, "quit", "Beenden", true, None::<&str>)?;
            let menu = Menu::with_items(app, &[&open, &full, &top, &kill, &quit])?;
            // the settings page reads these through the backend, which inherits them
            std::env::set_var("MFS_SHELL_VERSION", env!("CARGO_PKG_VERSION"));
            if let Ok(dir) = app.path().app_config_dir() {
                std::env::set_var("MFS_SHELL_CONFIG", dir);
            }
            if updater::on_top(app.handle()) {
                set_on_top(app.handle(), &app.state::<Arc<Shared>>(), true);
            }
            TrayIconBuilder::with_id("tray")
                .icon(app.default_window_icon().unwrap().clone())
                .tooltip("MFS Pilot")
                .menu(&menu)
                .show_menu_on_left_click(false)
                .on_menu_event(move |app, e| match e.id.as_ref() {
                    "open" => show_main(app),
                    "full" => { show_main(app); toggle_fullscreen(app.clone()) }
                    "top" => {
                        let sh = app.state::<Arc<Shared>>();
                        toggle_on_top(app.clone(), sh);
                    }
                    "kill" => send_kill(app),
                    "quit" => app.exit(0),
                    _ => {}
                })
                .on_tray_icon_event(|t, e| {
                    if let TrayIconEvent::DoubleClick { .. } = e { show_main(t.app_handle()); }
                })
                .build(app)?;

            if let Err(e) = app.global_shortcut().register(kill_sc) {
                push_log(app.handle(), &sh_run, format!("Hotkey Strg+Alt+K nicht registriert: {e}"));
            }

            if let Some(w) = app.get_webview_window("main") {
                *sh_run.splash_url.lock().unwrap() = w.url().ok();
                // First run (no saved window state): open maximised on the secondary monitor if there is one.
                let first = app.path().app_config_dir().map(|d| !d.join(".window-state.json").exists()).unwrap_or(true);
                if first {
                    if let (Ok(mons), Ok(Some(prim))) = (w.available_monitors(), w.primary_monitor()) {
                        if let Some(m) = mons.iter().find(|m| m.position() != prim.position()) {
                            let (p, s) = (m.position(), m.size());
                            let _ = w.set_size(PhysicalSize::new(s.width.saturating_sub(120), s.height.saturating_sub(160)));
                            let _ = w.set_position(PhysicalPosition::new(p.x + 60, p.y + 60));
                            let _ = w.maximize();
                        }
                    }
                }
            }
            start_supervisor(app.handle(), &sh_run);
            let (a2, s2) = (app.handle().clone(), sh_run.clone());
            std::thread::spawn(move || poll(a2, s2));
            updater::spawn(app.handle().clone(), sh_run.clone());
            Ok(())
        })
        .on_window_event(move |w, e| match e {
            // Closing hides to tray so the flight keeps running; use tray Quit to exit.
            WindowEvent::CloseRequested { api, .. } => {
                api.prevent_close();
                let _ = w.hide();
            }
            // F11 / F12 are only grabbed while this window has focus.
            WindowEvent::Focused(focused) => {
                let gs = w.app_handle().global_shortcut();
                if *focused {
                    let _ = gs.register(f11);
                    let _ = gs.register(f12);
                } else {
                    let _ = gs.unregister(f11);
                    let _ = gs.unregister(f12);
                }
            }
            _ => {}
        })
        .build(tauri::generate_context!())
        .expect("failed to build app");

    app.run(move |_, ev| {
        if let RunEvent::Exit = ev {
            shared.quitting.store(true, Ordering::SeqCst);
            kill_child(&shared);
        }
    });
}
