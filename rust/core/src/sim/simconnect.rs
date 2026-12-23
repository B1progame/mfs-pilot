//! [`Backend`] on SimConnect.dll, loaded at run time (replaces Python's `PackageBackend`).
//!
//! Single-threaded: messages are pulled with `SimConnect_GetNextDispatch` whenever the caller waits
//! for data. UNVERIFIED live: nothing here has run against MSFS yet.

use std::collections::{BTreeMap, HashMap};
use std::ffi::{c_char, c_void, CString};
use std::path::PathBuf;
use std::ptr;
use std::time::{Duration, Instant};

use libloading::Library;

use super::msfs::{Backend, MsfsOptions, MsfsSim, SimConnectError};
use crate::types::SimResult;

type Handle = *mut c_void;
type Hresult = i32;

const RECV_EXCEPTION: u32 = 1;
const RECV_OPEN: u32 = 2;
const RECV_QUIT: u32 = 3;
const RECV_SIMOBJECT_DATA: u32 = 8;
const DATATYPE_FLOAT64: u32 = 4;
const DATATYPE_STRING256: u32 = 9;
const PERIOD_ONCE: u32 = 1;
const PERIOD_VISUAL_FRAME: u32 = 2;
const GROUP_PRIORITY_HIGHEST: u32 = 1;
const EVENT_FLAG_GROUPID_IS_PRIORITY: u32 = 16;
const UNUSED: u32 = u32::MAX;
/// Offset of the values in a SIMOBJECT_DATA message.
const DATA_OFFSET: usize = 40;

macro_rules! api {
    ($($field:ident = $symbol:literal: fn($($arg:ty),*);)*) => {
        struct Api {
            $($field: unsafe extern "system" fn($($arg),*) -> Hresult,)*
            _lib: Library, // keeps the function pointers valid
        }
        impl Api {
            fn load(path: &std::path::Path) -> Result<Api, libloading::Error> {
                // SAFETY: the signatures below are those of SimConnect.h.
                unsafe {
                    let lib = Library::new(path)?;
                    Ok(Api {
                        $($field: *lib.get(concat!($symbol, "\0").as_bytes())?,)*
                        _lib: lib,
                    })
                }
            }
        }
    };
}

api! {
    open = "SimConnect_Open": fn(*mut Handle, *const c_char, *mut c_void, u32, Handle, u32);
    close = "SimConnect_Close": fn(Handle);
    next = "SimConnect_GetNextDispatch": fn(Handle, *mut *const u8, *mut u32);
    add_def = "SimConnect_AddToDataDefinition": fn(Handle, u32, *const c_char, *const c_char, u32, f32, u32);
    request = "SimConnect_RequestDataOnSimObject": fn(Handle, u32, u32, u32, u32, u32, u32, u32, u32);
    set_data = "SimConnect_SetDataOnSimObject": fn(Handle, u32, u32, u32, u32, u32, *const c_void);
    map_event = "SimConnect_MapClientEventToSimEvent": fn(Handle, u32, *const c_char);
    transmit = "SimConnect_TransmitClientEvent": fn(Handle, u32, u32, u32, u32, u32);
}

type EnumInputFn = unsafe extern "system" fn(Handle, u32) -> Hresult;
type SetInputFn = unsafe extern "system" fn(Handle, u64, u32, *const c_void) -> Hresult;

/// SimConnect.dll paths to try, best first: the MSFS2024_SIMCONNECT_DLL / MSFS_SIMCONNECT_DLL
/// overrides, the SDK, a copy next to the executable, then the one of the Python SimConnect package
/// (older than MSFS 2024, so last).
pub fn dll_candidates() -> Vec<PathBuf> {
    let env = |n: &str| std::env::var_os(n).map(PathBuf::from);
    let mut all: Vec<PathBuf> = ["MSFS2024_SIMCONNECT_DLL", "MSFS_SIMCONNECT_DLL"].iter().filter_map(|n| env(n)).collect();
    all.push(r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll".into());
    all.push(r"C:\MSFS SDK\SimConnect SDK\lib\SimConnect.dll".into());
    if let Some(dir) = std::env::current_exe().ok().as_deref().and_then(|e| e.parent()) {
        all.push(dir.join("SimConnect.dll"));
    }
    let roots = [
        env("APPDATA").map(|p| (p.join("Python"), "site-packages")),
        env("LOCALAPPDATA").map(|p| (p.join(r"Programs\Python"), r"Lib\site-packages")),
    ];
    for (root, sub) in roots.into_iter().flatten() {
        let mut versions: Vec<PathBuf> = std::fs::read_dir(root).into_iter().flatten().flatten().map(|e| e.path()).collect();
        versions.sort();
        all.extend(versions.into_iter().rev().map(|v| v.join(sub).join(r"SimConnect\SimConnect.dll")));
    }
    let mut out: Vec<PathBuf> = Vec::new();
    for p in all {
        if p.is_file() && !out.contains(&p) {
            out.push(p);
        }
    }
    out
}

fn u32_at(b: &[u8], off: usize) -> u32 {
    b.get(off..off + 4).map_or(0, |s| u32::from_le_bytes(s.try_into().expect("4 bytes")))
}

/// The doubles of a SIMOBJECT_DATA message.
fn values_of(msg: &[u8]) -> Vec<f64> {
    let n = u32_at(msg, 36) as usize;
    msg.get(DATA_OFFSET..)
        .unwrap_or_default()
        .chunks_exact(8)
        .take(n)
        .map(|c| f64::from_le_bytes(c.try_into().expect("8 bytes")))
        .collect()
}

fn text_of(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&c| c == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).trim().to_string()
}

/// ENUMERATE_INPUT_EVENTS reply: header(12), requestId, arraySize, entryNumber, outOf, then
/// descriptors of 76 bytes (name[64], hash u64, type u32).
fn parse_input_events(msg: &[u8], out: &mut BTreeMap<String, u64>) {
    let size = u32_at(msg, 16) as usize;
    for d in msg.get(28..).unwrap_or_default().chunks_exact(76).take(size) {
        let name = text_of(&d[..64]);
        if !name.is_empty() {
            out.insert(name, u64::from_le_bytes(d[64..72].try_into().expect("8 bytes")));
        }
    }
}

/// What the dispatch collects.
#[derive(Default)]
struct Inbox {
    opened: bool,
    quit: bool,
    batch_request: Option<u32>,
    seq: i64,
    sample: Option<(i64, Vec<f64>)>,
    /// Replies to one-shot requests, raw.
    once: HashMap<u32, Vec<u8>>,
    input_request: Option<u32>,
    inputs: BTreeMap<String, u64>,
}

impl Inbox {
    fn dispatch(&mut self, msg: &[u8]) {
        match u32_at(msg, 8) {
            RECV_OPEN => self.opened = true,
            RECV_QUIT => self.quit = true,
            RECV_EXCEPTION => eprintln!("SimConnect exception {}", u32_at(msg, 12)),
            RECV_SIMOBJECT_DATA => {
                let request = u32_at(msg, 12);
                if self.batch_request == Some(request) {
                    self.seq += 1;
                    self.sample = Some((self.seq, values_of(msg)));
                } else {
                    self.once.insert(request, msg.to_vec());
                }
            }
            // MSFS 2024 input event list: identified by the request id at offset 12
            4 | 9 | 12 | 15 => {}
            _ => {
                if self.input_request == Some(u32_at(msg, 12)) && msg.len() >= 28 {
                    parse_input_events(msg, &mut self.inputs);
                }
            }
        }
    }
}

pub struct SimConnectBackend {
    pub app_name: String,
    pub open_timeout: f64,
    /// `None` = [`dll_candidates`].
    pub dll_candidates: Option<Vec<PathBuf>>,
    /// The DLL in use.
    pub dll_path: Option<PathBuf>,
    api: Option<Api>,
    handle: Handle,
    inbox: Inbox,
    next_id: u32,
    events: HashMap<String, u32>,
    defs: HashMap<(String, String), u32>,
    valid: Vec<bool>,
}

// SAFETY: the handle is only used through `&mut self`, so never from two threads at once.
unsafe impl Send for SimConnectBackend {}

impl Default for SimConnectBackend {
    fn default() -> Self {
        SimConnectBackend {
            app_name: "mfs-pilot".into(),
            open_timeout: 8.0,
            dll_candidates: None,
            dll_path: None,
            api: None,
            handle: ptr::null_mut(),
            inbox: Inbox::default(),
            next_id: 0,
            events: HashMap::new(),
            defs: HashMap::new(),
            valid: Vec::new(),
        }
    }
}

impl MsfsSim<SimConnectBackend> {
    /// The adapter for the running simulator; nothing is contacted until `connect()`.
    pub fn simconnect(options: MsfsOptions) -> Self {
        MsfsSim::new(SimConnectBackend::default(), options)
    }
}

fn cstring(s: &str) -> CString {
    CString::new(s.replace('\0', "")).expect("no NUL left")
}

impl SimConnectBackend {
    fn id(&mut self) -> u32 {
        self.next_id += 1;
        self.next_id
    }

    /// The API and handle while connected.
    fn link(&self) -> Option<(&Api, Handle)> {
        self.api.as_ref().filter(|_| !self.handle.is_null()).map(|a| (a, self.handle))
    }

    /// Takes every queued message.
    fn pump(&mut self) {
        let Some(api) = self.api.as_ref().filter(|_| !self.handle.is_null()) else { return };
        for _ in 0..10_000 {
            let (mut data, mut size) = (ptr::null::<u8>(), 0u32);
            // SAFETY: open handle; `data` stays valid until the next call, and is copied before.
            let hr = unsafe { (api.next)(self.handle, &mut data, &mut size) };
            if hr < 0 || data.is_null() || size < 12 {
                break;
            }
            // SAFETY: SimConnect guarantees `size` readable bytes.
            self.inbox.dispatch(unsafe { std::slice::from_raw_parts(data, size as usize) });
        }
    }

    /// Pumps until `done` or `timeout` seconds passed.
    fn wait(&mut self, timeout: f64, done: impl Fn(&Inbox) -> bool) -> bool {
        let end = Instant::now() + Duration::from_secs_f64(timeout.max(0.0));
        loop {
            self.pump();
            if done(&self.inbox) {
                return true;
            }
            if Instant::now() >= end || self.inbox.quit || self.handle.is_null() {
                return false;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    fn add_def(&mut self, vars: &[(&str, &str)], datatype: u32) -> Option<u32> {
        let def = self.id();
        let (api, handle) = self.link()?;
        for (name, unit) in vars {
            let (name, unit) = (cstring(name), (!unit.is_empty()).then(|| cstring(unit)));
            let unit = unit.as_ref().map_or(ptr::null(), |u| u.as_ptr());
            // SAFETY: open handle, NUL-terminated strings.
            let hr = unsafe { (api.add_def)(handle, def, name.as_ptr(), unit, datatype, 0.0, UNUSED) };
            if hr < 0 {
                return None;
            }
        }
        Some(def)
    }

    /// Cached one-variable definition.
    fn def_of(&mut self, name: &str, unit: &str, datatype: u32) -> Option<u32> {
        let key = (name.to_string(), unit.to_string());
        if let Some(&d) = self.defs.get(&key) {
            return Some(d);
        }
        let d = self.add_def(&[(name, unit)], datatype)?;
        self.defs.insert(key, d);
        Some(d)
    }

    fn request(&mut self, def: u32, period: u32) -> Option<u32> {
        let req = self.id();
        let (api, handle) = self.link()?;
        // SAFETY: open handle; object 0 is the user aircraft.
        let hr = unsafe { (api.request)(handle, req, def, 0, period, 0, 0, 0, 0) };
        (hr >= 0).then_some(req)
    }

    fn open_with(&mut self, path: &std::path::Path) -> Result<(), SimConnectError> {
        let api = Api::load(path).map_err(|e| {
            SimConnectError::new("dll", format!("cannot load SimConnect.dll {}: {e}", path.display()))
        })?;
        let name = cstring(&self.app_name);
        let mut handle: Handle = ptr::null_mut();
        // SAFETY: valid out pointer and name; no window or event handle.
        let hr = unsafe { (api.open)(&mut handle, name.as_ptr(), ptr::null_mut(), 0, ptr::null_mut(), 0) };
        if hr != 0 || handle.is_null() {
            return Err(SimConnectError::new("refused", format!("SimConnect_Open failed: HRESULT {:#x}", hr as u32)));
        }
        (self.api, self.handle) = (Some(api), handle);
        self.inbox = Inbox::default();
        self.events.clear();
        self.defs.clear();
        if !self.wait(self.open_timeout, |i| i.opened) {
            self.close();
            return Err(SimConnectError::new("no_open_reply", format!(
                "MSFS did not answer SimConnect_Open within {:.0} s (main menu/loading, other privilege level or DLL mismatch)",
                self.open_timeout)));
        }
        Ok(())
    }
}

impl Backend for SimConnectBackend {
    fn open(&mut self) -> Result<(), SimConnectError> {
        self.close();
        let mut last = SimConnectError::new("dll", "no SimConnect.dll candidate worked");
        for path in self.dll_candidates.clone().unwrap_or_else(dll_candidates) {
            match self.open_with(&path) {
                Ok(()) => {
                    self.dll_path = Some(path);
                    return Ok(());
                }
                // the DLL is fine, MSFS refused: other DLLs will not help
                Err(e) if e.code == "refused" => return Err(e),
                Err(e) => last = e,
            }
        }
        Err(last)
    }

    fn close(&mut self) {
        if let Some((api, handle)) = self.link() {
            // SAFETY: open handle, not used again.
            unsafe { (api.close)(handle) };
        }
        self.handle = ptr::null_mut();
    }

    fn alive(&mut self) -> bool {
        !self.handle.is_null() && !self.inbox.quit
    }

    /// Probes every var once (unknown names produce no data), then starts the periodic batch.
    fn define(&mut self, vars: &[(&str, &str)]) -> Result<Vec<bool>, SimConnectError> {
        let probes: Vec<Option<u32>> = vars
            .iter()
            .map(|&v| self.add_def(&[v], DATATYPE_FLOAT64).and_then(|d| self.request(d, PERIOD_ONCE)))
            .collect();
        self.wait(2.0, |i| probes.iter().flatten().all(|r| i.once.contains_key(r)));
        self.valid = probes.iter().map(|r| r.is_some_and(|r| self.inbox.once.contains_key(&r))).collect();
        let good: Vec<(&str, &str)> = vars.iter().zip(&self.valid).filter(|(_, ok)| **ok).map(|(v, _)| *v).collect();
        self.inbox.once.clear();
        if good.is_empty() {
            return Err(SimConnectError::new("not_in_flight", "no SimVar answered (MSFS is in the menu / no aircraft loaded)"));
        }
        // the batch definition holds only the valid vars; latest() maps back to full-length lists
        let failed = || SimConnectError::new("refused", "cannot start the SimVar stream");
        let def = self.add_def(&good, DATATYPE_FLOAT64).ok_or_else(failed)?;
        let req = self.next_id + 1;
        self.inbox.batch_request = Some(req);
        self.inbox.sample = None;
        self.request(def, PERIOD_VISUAL_FRAME).ok_or_else(failed)?;
        Ok(self.valid.clone())
    }

    fn latest(&mut self, after_seq: i64, timeout: f64) -> SimResult<Option<(i64, Vec<Option<f64>>)>> {
        let newer = move |i: &Inbox| i.sample.as_ref().is_some_and(|s| s.0 > after_seq);
        if !self.wait(timeout, newer) {
            return Ok(None);
        }
        Ok(self.inbox.sample.as_ref().map(|(seq, values)| {
            let mut values = values.iter().copied();
            (*seq, self.valid.iter().map(|&ok| if ok { values.next() } else { None }).collect())
        }))
    }

    fn send_event(&mut self, name: &str, value: u32) -> bool {
        let id = match self.events.get(name) {
            Some(&id) => id,
            None => {
                let id = self.id();
                let c = cstring(name);
                let Some((api, handle)) = self.link() else { return false };
                // SAFETY: open handle, NUL-terminated name.
                if unsafe { (api.map_event)(handle, id, c.as_ptr()) } < 0 {
                    return false;
                }
                self.events.insert(name.to_string(), id);
                id
            }
        };
        let Some((api, handle)) = self.link() else { return false };
        // SAFETY: open handle; object 0 is the user aircraft.
        let hr = unsafe {
            (api.transmit)(handle, 0, id, value, GROUP_PRIORITY_HIGHEST, EVENT_FLAG_GROUPID_IS_PRIORITY)
        };
        hr >= 0
    }

    fn set_var(&mut self, name: &str, unit: &str, value: f64) -> bool {
        let Some(def) = self.def_of(name, unit, DATATYPE_FLOAT64) else { return false };
        let Some((api, handle)) = self.link() else { return false };
        // SAFETY: open handle; 8 bytes of data as declared.
        let hr = unsafe { (api.set_data)(handle, def, 0, 0, 0, 8, (&value as *const f64).cast()) };
        hr >= 0
    }

    fn read_string(&mut self, name: &str) -> String {
        let Some(req) = self.def_of(name, "", DATATYPE_STRING256).and_then(|d| self.request(d, PERIOD_ONCE)) else {
            return String::new();
        };
        self.wait(0.5, |i| i.once.contains_key(&req));
        self.inbox.once.remove(&req).and_then(|m| m.get(DATA_OFFSET..).map(text_of)).unwrap_or_default()
    }

    fn read_var(&mut self, name: &str, unit: &str) -> Option<f64> {
        let def = self.def_of(name, unit, DATATYPE_FLOAT64)?;
        let req = self.request(def, PERIOD_ONCE)?;
        self.wait(0.5, |i| i.once.contains_key(&req));
        values_of(&self.inbox.once.remove(&req)?).first().copied()
    }

    fn list_input_events(&mut self) -> Vec<String> {
        let req = self.id();
        let Some((api, handle)) = self.link() else { return Vec::new() };
        // SAFETY: signature of SimConnect.h; the symbol is missing in DLLs older than MSFS 2024.
        let Ok(f) = (unsafe { api._lib.get::<EnumInputFn>(b"SimConnect_EnumerateInputEvents\0") }) else {
            return Vec::new();
        };
        // SAFETY: open handle.
        unsafe { f(handle, req) };
        self.inbox.input_request = Some(req);
        self.inbox.inputs.clear();
        self.wait(1.0, |_| false);
        self.inbox.inputs.keys().cloned().collect()
    }

    fn set_input_event(&mut self, name: &str, value: f64) -> bool {
        if !self.inbox.inputs.contains_key(name) {
            self.list_input_events();
        }
        let Some(&hash) = self.inbox.inputs.get(name) else { return false };
        let Some((api, handle)) = self.link() else { return false };
        // SAFETY: as above.
        let Ok(f) = (unsafe { api._lib.get::<SetInputFn>(b"SimConnect_SetInputEvent\0") }) else {
            return false;
        };
        // SAFETY: open handle; 8 bytes of data as declared.
        unsafe { f(handle, hash, 8, (&value as *const f64).cast()) == 0 }
    }
}

impl Drop for SimConnectBackend {
    fn drop(&mut self) {
        self.close();
    }
}

// Nothing here calls SimConnect_Open: tests never contact a simulator.
#[cfg(test)]
mod tests {
    use super::*;

    fn message(id: u32, request: u32, count: u32, body: &[u8]) -> Vec<u8> {
        let header = [0, 0, id, request, 0, 0, 0, 0, 0, count];
        let mut m: Vec<u8> = header.iter().flat_map(|w: &u32| w.to_le_bytes()).collect();
        m.extend_from_slice(body);
        m
    }

    #[test]
    fn dispatch_sorts_messages() {
        let mut inbox = Inbox { batch_request: Some(5), ..Inbox::default() };
        let body: Vec<u8> = [1.5f64, -2.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        inbox.dispatch(&message(RECV_SIMOBJECT_DATA, 5, 2, &body));
        inbox.dispatch(&message(RECV_SIMOBJECT_DATA, 7, 1, &body));
        assert_eq!(inbox.sample, Some((1, vec![1.5, -2.0])));
        assert_eq!(values_of(&inbox.once[&7]), [1.5]);
        inbox.dispatch(&message(RECV_OPEN, 0, 0, &[]));
        inbox.dispatch(&message(RECV_QUIT, 0, 0, &[]));
        assert!(inbox.opened && inbox.quit);
        assert_eq!(text_of(b"Cessna 172 \0junk"), "Cessna 172");
    }

    #[test]
    fn parses_input_event_list() {
        let mut m = vec![0u8; 28];
        m[16] = 1; // arraySize
        let mut d = [0u8; 76];
        d[..5].copy_from_slice(b"LIGHT");
        d[64..72].copy_from_slice(&42u64.to_le_bytes());
        m.extend_from_slice(&d);
        let mut out = BTreeMap::new();
        parse_input_events(&m, &mut out);
        assert_eq!(out.get("LIGHT"), Some(&42));
    }

    /// Loads an installed SimConnect.dll (if any) and resolves the symbols; does not connect.
    #[test]
    fn installed_dll_has_the_symbols() {
        for path in dll_candidates() {
            println!("checking {}", path.display());
            Api::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        }
    }

    #[test]
    fn missing_dll_is_reported() {
        let mut b = SimConnectBackend::default();
        b.dll_candidates = Some(vec!["no-such.dll".into()]);
        assert_eq!(b.open().unwrap_err().code, "dll");
        assert!(!b.alive());
        assert!(!b.send_event("GEAR_SET", 1));
    }
}
