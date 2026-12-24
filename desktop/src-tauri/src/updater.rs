//! Auto-update from GitHub releases (pre-releases included while we are in beta).
//! Only installed copies update themselves; every failure is logged and otherwise ignored.

use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use tauri::{AppHandle, Manager};
use tauri_plugin_notification::NotificationExt;

use crate::{find_root, push_log, Shared};

const RELEASES: &str = "https://api.github.com/repos/B1progame/mfs-pilot/releases?per_page=20";
const DOWNLOAD_PREFIX: &str = "https://github.com/B1progame/mfs-pilot/releases/download/";
const CHECK_EVERY: Duration = Duration::from_secs(15 * 60);
const BUSY_RETRY: Duration = Duration::from_secs(5 * 60);
/// A version that was installed but did not stick is not retried for this long.
const RETRY_SAME_AFTER: u64 = 24 * 3600;
const MAX_BYTES: u64 = 500 * 1024 * 1024;

/// (major, minor, patch, beta number); a final release sorts after all its betas.
type Version = (u64, u64, u64, u64);

fn parse_version(s: &str) -> Option<Version> {
    let s = s.trim().trim_start_matches('v');
    let (core, pre) = match s.split_once('-') {
        Some((c, p)) => (c, Some(p)),
        None => (s, None),
    };
    let mut it = core.split('.').map(|x| x.parse::<u64>().ok());
    let (a, b, c) = (it.next()??, it.next()??, it.next()??);
    let pre = match pre {
        Some(p) => p.strip_prefix("beta.")?.parse().ok()?,
        None => u64::MAX,
    };
    Some((a, b, c, pre))
}

struct Release {
    version: String,
    exe: String,
    sha: String,
}

/// Highest release newer than `current` that carries both the setup and its checksum.
fn pick(list: &Value, current: Version) -> Option<Release> {
    list.as_array()?
        .iter()
        .filter(|r| r["draft"].as_bool() != Some(true))
        .filter_map(|r| {
            let tag = r["tag_name"].as_str()?;
            let v = parse_version(tag)?;
            let version = tag.trim_start_matches('v').to_string();
            let asset = |name: String| {
                r["assets"].as_array()?.iter().find(|a| a["name"].as_str() == Some(name.as_str()))?
                    ["browser_download_url"]
                    .as_str()
                    .filter(|u| u.starts_with(DOWNLOAD_PREFIX))
                    .map(str::to_string)
            };
            let exe = asset(format!("MFS-Pilot-Setup-{version}.exe"))?;
            let sha = asset(format!("MFS-Pilot-Setup-{version}.exe.sha256"))?;
            (v > current).then_some((v, Release { version, exe, sha }))
        })
        .max_by_key(|(v, _)| *v)
        .map(|(_, r)| r)
}

fn settings_path(app: &AppHandle) -> Option<PathBuf> {
    app.path().app_config_dir().ok().map(|d| d.join("update.json"))
}

fn settings(app: &AppHandle) -> Value {
    settings_path(app)
        .and_then(|p| std::fs::read(p).ok())
        .and_then(|b| serde_json::from_slice(&b).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}

pub(crate) fn save(app: &AppHandle, key: &str, val: Value) {
    let Some(p) = settings_path(app) else { return };
    let mut s = settings(app);
    s[key] = val;
    if let Some(d) = p.parent() {
        let _ = std::fs::create_dir_all(d);
    }
    let _ = std::fs::write(p, s.to_string());
}

pub fn enabled(app: &AppHandle) -> bool {
    settings(app)["enabled"].as_bool().unwrap_or(true)
}

pub fn on_top(app: &AppHandle) -> bool {
    settings(app)["on_top"].as_bool().unwrap_or(false)
}

pub fn set_enabled(app: &AppHandle, on: bool) {
    save(app, "enabled", json!(on));
}

/// Small notice inside the window (injected from the shell, works on every page) plus a system one.
fn notice(app: &AppHandle, text: &str) {
    if let Some(w) = app.get_webview_window("main") {
        let js = format!(
            "(()=>{{document.getElementById('mfs-upd')?.remove();const d=document.createElement('div');\
             d.id='mfs-upd';d.textContent={};d.style.cssText='position:fixed;right:16px;bottom:16px;\
             z-index:99999;max-width:340px;padding:10px 14px;border-radius:8px;background:#161b22;\
             color:#e6edf3;border:1px solid #30363d;font:13px system-ui,sans-serif';\
             document.body.appendChild(d);setTimeout(()=>d.remove(),12000)}})()",
            Value::from(text)
        );
        let _ = w.eval(&js);
    }
    let _ = app.notification().builder().title("MFS Pilot").body(text).show();
}

fn flying(snapshot: &Value) -> bool {
    let active = matches!(snapshot["session"]["status"].as_str(), Some("running" | "connecting" | "scanning"));
    let airborne = snapshot["connected"].as_bool() == Some(true)
        && snapshot["state"]["on_ground"].as_bool() == Some(false);
    active || airborne
}

/// True while an update would interrupt something: a flight, or the backend still being set up.
fn busy(sh: &Shared) -> bool {
    let alive = sh.child.lock().unwrap().is_some();
    let port = sh.port.load(Ordering::SeqCst);
    if port == 0 {
        return alive;
    }
    let snapshot = ureq::get(&format!("http://127.0.0.1:{port}/api/snapshot"))
        .timeout(Duration::from_secs(3))
        .call()
        .ok()
        .and_then(|r| r.into_json::<Value>().ok());
    // a live backend that does not answer counts as busy
    snapshot.map_or(alive, |v| flying(&v))
}

fn agent() -> ureq::Agent {
    ureq::AgentBuilder::new()
        .https_only(true)
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(60))
        .user_agent("mfs-pilot-updater")
        .build()
}

fn download(rel: &Release, dir: &Path) -> Result<PathBuf, String> {
    let e = |x: &dyn std::fmt::Display| x.to_string();
    let a = agent();
    let sums = a.get(&rel.sha).call().map_err(|x| e(&x))?.into_string().map_err(|x| e(&x))?;
    let want = sums.split_whitespace().next().unwrap_or("").to_lowercase();
    std::fs::create_dir_all(dir).map_err(|x| e(&x))?;
    let file = dir.join(format!("MFS-Pilot-Setup-{}.exe", rel.version));
    let mut body = a.get(&rel.exe).call().map_err(|x| e(&x))?.into_reader().take(MAX_BYTES);
    let mut out = std::fs::File::create(&file).map_err(|x| e(&x))?;
    std::io::copy(&mut body, &mut out).map_err(|x| e(&x))?;
    drop(out);
    let mut hash = Sha256::new();
    std::io::copy(&mut std::fs::File::open(&file).map_err(|x| e(&x))?, &mut hash).map_err(|x| e(&x))?;
    let got: String = hash.finalize().iter().map(|b| format!("{b:02x}")).collect();
    if got != want {
        let _ = std::fs::remove_file(&file);
        return Err("SHA-256 stimmt nicht, Download verworfen".into());
    }
    Ok(file)
}

/// One check; returns how long to wait before the next one.
fn check(app: &AppHandle, sh: &Arc<Shared>, manual: bool) -> Duration {
    // the button in the settings asks even with automatic updates switched off, and gets an answer
    let tell = |m: &str| {
        if manual {
            notice(app, m);
        }
    };
    if !manual && !enabled(app) {
        return CHECK_EVERY;
    }
    let log = |m: String| push_log(app, sh, format!("Update: {m}"));
    let Some(current) = parse_version(env!("CARGO_PKG_VERSION")) else { return CHECK_EVERY };
    let list = match agent().get(RELEASES).call().map_err(|e| e.to_string())
        .and_then(|r| r.into_json::<Value>().map_err(|e| e.to_string()))
    {
        Ok(v) => v,
        Err(e) => {
            log(format!("Pruefung fehlgeschlagen: {e}"));
            tell("Update-Prüfung fehlgeschlagen. Ist das Internet erreichbar?");
            return CHECK_EVERY;
        }
    };
    let Some(rel) = pick(&list, current) else {
        tell(&format!("Du hast die neueste Version ({}).", env!("CARGO_PKG_VERSION")));
        return CHECK_EVERY;
    };
    let now = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let s = settings(app);
    if !manual
        && s["tried"].as_str() == Some(rel.version.as_str())
        && now.saturating_sub(s["tried_at"].as_u64().unwrap_or(0)) < RETRY_SAME_AFTER
    {
        return CHECK_EVERY;
    }
    if busy(sh) {
        tell(&format!("Version {} ist da. Sie wird nach dem Flug installiert.", rel.version));
        return BUSY_RETRY;
    }
    tell(&format!("Version {} wird heruntergeladen ...", rel.version));
    let Ok(cache) = app.path().app_cache_dir() else { return CHECK_EVERY };
    let setup = match download(&rel, &cache.join("update")) {
        Ok(p) => p,
        Err(e) => {
            log(e);
            tell("Download fehlgeschlagen. Bitte gleich noch einmal versuchen.");
            return CHECK_EVERY;
        }
    };
    notice(app, &format!("Version {} wird installiert, die App startet gleich neu.", rel.version));
    std::thread::sleep(Duration::from_secs(6));
    // a flight may have started while downloading
    if busy(sh) || (!manual && !enabled(app)) {
        return BUSY_RETRY;
    }
    save(app, "tried", json!(rel.version));
    save(app, "tried_at", json!(now));
    match std::process::Command::new(&setup)
        .args(["/VERYSILENT", "/SUPPRESSMSGBOXES", "/NORESTART", "/RELAUNCH=1"])
        .spawn()
    {
        Ok(_) => app.exit(0),
        Err(e) => log(format!("Installer startet nicht: {e}")),
    }
    CHECK_EVERY
}

/// The "check for updates" button.
pub fn check_now(app: AppHandle, sh: Arc<Shared>) {
    static RUNNING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    if !find_root().is_some_and(|r| r.join("unins000.exe").is_file()) || sh.demo {
        notice(&app, "Updates gibt es nur in der installierten App.");
        return;
    }
    if RUNNING.swap(true, Ordering::SeqCst) {
        return;
    }
    std::thread::spawn(move || {
        notice(&app, "Suche nach Updates ...");
        check(&app, &sh, true);
        RUNNING.store(false, Ordering::SeqCst);
    });
}

pub fn spawn(app: AppHandle, sh: Arc<Shared>) {
    // source checkouts and demo runs never update themselves
    let installed = find_root().is_some_and(|r| r.join("unins000.exe").is_file());
    if !installed || sh.demo {
        return;
    }
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_secs(20));
        loop {
            let wait = check(&app, &sh, false);
            std::thread::sleep(wait);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn versions_order() {
        let v = |s| parse_version(s).unwrap();
        assert!(v("v0.3.0-beta.2") > v("0.3.0-beta.1"));
        assert!(v("0.3.0") > v("0.3.0-beta.9"));
        assert!(v("0.3.0-beta.1") > v("0.2.9"));
        assert!(parse_version("latest").is_none());
    }

    #[test]
    fn picks_newest_complete_release() {
        let rel = |tag: &str, sha: bool| {
            let n = format!("MFS-Pilot-Setup-{}.exe", &tag[1..]);
            let mut a = vec![json!({"name": n, "browser_download_url": format!("{DOWNLOAD_PREFIX}{tag}/{n}")})];
            if sha {
                a.push(json!({"name": format!("{n}.sha256"), "browser_download_url": format!("{DOWNLOAD_PREFIX}{tag}/{n}.sha256")}));
            }
            json!({"tag_name": tag, "draft": false, "assets": a})
        };
        let list = json!([rel("v0.3.0-beta.3", false), rel("v0.3.0-beta.2", true), rel("v0.1.1", true)]);
        let cur = parse_version("0.3.0-beta.1").unwrap();
        assert_eq!(pick(&list, cur).unwrap().version, "0.3.0-beta.2");
        assert!(pick(&list, parse_version("0.3.0").unwrap()).is_none());
    }

    #[test]
    fn flight_blocks_update() {
        assert!(flying(&json!({"session": {"status": "running"}})));
        assert!(flying(&json!({"connected": true, "state": {"on_ground": false}})));
        assert!(!flying(&json!({"connected": false, "session": {"status": "waiting_sim"}, "state": {}})));
    }
}
