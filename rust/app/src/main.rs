//! MFS Pilot, Rust UI. `--serve` runs only the local server (for tests), without a window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod demo;
mod server;
mod store;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tauri::{Manager, WebviewUrl, WebviewWindowBuilder};

fn main() {
    let store = store::Store::shared();
    let listener = server::bind(8791).expect("no local port");
    let port = listener.local_addr().expect("local address").port();
    demo::start(store.clone());

    if std::env::args().any(|a| a == "--serve") {
        println!("http://127.0.0.1:{port}/");
        server::serve(listener, store, Arc::new(|_: &str| {}));
        return;
    }

    tauri::Builder::default()
        .setup(move |app| {
            let handle = app.handle().clone();
            let on_top = AtomicBool::new(false);
            let shell: server::Shell = Arc::new(move |cmd: &str| {
                let Some(w) = handle.get_webview_window("main") else { return };
                match cmd {
                    "fullscreen" => {
                        let _ = w.set_fullscreen(!w.is_fullscreen().unwrap_or(false));
                    }
                    "on_top:1" | "on_top:0" => {
                        on_top.store(cmd.ends_with('1'), Ordering::Relaxed);
                        let _ = w.set_always_on_top(on_top.load(Ordering::Relaxed));
                    }
                    _ => {}
                }
            });
            std::thread::spawn(move || server::serve(listener, store, shell));
            let url = format!("http://127.0.0.1:{port}/").parse()?;
            WebviewWindowBuilder::new(app, "main", WebviewUrl::External(url))
                .title("MFS Pilot (Rust)")
                .inner_size(1280.0, 800.0)
                .min_inner_size(900.0, 560.0)
                .theme(Some(tauri::Theme::Dark))
                .background_color(tauri::window::Color(0, 0, 0, 255))
                .build()?;
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("error while running the app");
}
