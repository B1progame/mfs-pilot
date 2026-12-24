//! Find, focus and capture the MSFS window (Python: ui/window.py). Capture uses GDI; the process
//! should be DPI aware, or coordinates are scaled. Never tried against the game.

pub const TITLE_PART: &str = "microsoft flight simulator";

#[derive(Clone, Debug, Default, PartialEq)]
pub struct WindowInfo {
    pub hwnd: isize,
    pub title: String,
    /// Screen coordinates of the whole window (l, t, r, b).
    pub rect: (i32, i32, i32, i32),
    /// Screen coordinates of the client area (l, t, r, b).
    pub client: (i32, i32, i32, i32),
}

impl WindowInfo {
    pub fn width(&self) -> i32 {
        self.client.2 - self.client.0
    }
    pub fn height(&self) -> i32 {
        self.client.3 - self.client.1
    }
    /// Client-area pixel to absolute screen pixel.
    pub fn to_screen(&self, x: f64, y: f64) -> (i32, i32) {
        ((self.client.0 as f64 + x) as i32, (self.client.1 as f64 + y) as i32)
    }
}

#[cfg(windows)]
pub use win::{capture, capture_window, find_msfs_window, find_window, focus_window, is_covered, is_foreground};

#[cfg(windows)]
mod win {
    use windows::core::BOOL;
    use windows::Win32::Foundation::{HWND, LPARAM, POINT, RECT};
    use windows::Win32::Graphics::Gdi::{
        BitBlt, ClientToScreen, CreateCompatibleBitmap, CreateCompatibleDC, DeleteDC, DeleteObject, GetDC,
        GetDIBits, ReleaseDC, SelectObject, BITMAPINFO, BITMAPINFOHEADER, DIB_RGB_COLORS, SRCCOPY,
    };
    use windows::Win32::Storage::Xps::{PrintWindow, PRINT_WINDOW_FLAGS};
    use windows::Win32::System::Threading::{AttachThreadInput, GetCurrentThreadId};
    use windows::Win32::UI::Input::KeyboardAndMouse::{keybd_event, KEYBD_EVENT_FLAGS, KEYEVENTF_KEYUP};
    use windows::Win32::UI::WindowsAndMessaging::{
        BringWindowToTop, EnumWindows, GetAncestor, GetClientRect, GetForegroundWindow, GetWindowRect,
        GetWindowTextW, GetWindowThreadProcessId, IsIconic, IsWindowVisible, SetForegroundWindow, ShowWindow,
        WindowFromPoint, GA_ROOT, SW_RESTORE,
    };

    use super::{WindowInfo, TITLE_PART};
    use crate::ui::Image;

    fn handle(hwnd: isize) -> HWND {
        HWND(hwnd as *mut core::ffi::c_void)
    }

    struct Search {
        part: String,
        found: Option<(isize, String)>,
    }

    unsafe extern "system" fn visit(hwnd: HWND, data: LPARAM) -> BOOL {
        let search = &mut *(data.0 as *mut Search);
        if IsWindowVisible(hwnd).as_bool() {
            let mut text = [0u16; 512];
            let n = GetWindowTextW(hwnd, &mut text).max(0) as usize;
            let title = String::from_utf16_lossy(&text[..n]);
            if !title.is_empty() && title.to_lowercase().contains(&search.part) {
                search.found = Some((hwnd.0 as isize, title));
                return false.into();
            }
        }
        true.into()
    }

    /// The first visible top-level window whose title contains `title_part`.
    pub fn find_window(title_part: &str) -> Option<WindowInfo> {
        let mut search = Search { part: title_part.to_lowercase(), found: None };
        // stopping the enumeration early reports an error, so the result is ignored
        let _ = unsafe { EnumWindows(Some(visit), LPARAM(&mut search as *mut Search as isize)) };
        let (hwnd, title) = search.found?;
        let (mut rect, mut client) = (RECT::default(), RECT::default());
        let (mut tl, mut br) = (POINT::default(), POINT::default());
        unsafe {
            GetWindowRect(handle(hwnd), &mut rect).ok()?;
            GetClientRect(handle(hwnd), &mut client).ok()?;
            tl.x = client.left;
            tl.y = client.top;
            br.x = client.right;
            br.y = client.bottom;
            if !ClientToScreen(handle(hwnd), &mut tl).as_bool() || !ClientToScreen(handle(hwnd), &mut br).as_bool() {
                return None;
            }
        }
        Some(WindowInfo {
            hwnd,
            title,
            rect: (rect.left, rect.top, rect.right, rect.bottom),
            client: (tl.x, tl.y, br.x, br.y),
        })
    }

    pub fn find_msfs_window() -> Option<WindowInfo> {
        find_window(TITLE_PART)
    }

    pub fn is_foreground(win: &WindowInfo) -> bool {
        unsafe { GetForegroundWindow() == handle(win.hwnd) }
    }

    /// Bring the game to the front (Alt-key trick, then a borrowed input queue).
    pub fn focus_window(win: &WindowInfo) -> bool {
        let hwnd = handle(win.hwnd);
        unsafe {
            if IsIconic(hwnd).as_bool() {
                let _ = ShowWindow(hwnd, SW_RESTORE);
            }
            if is_foreground(win) {
                return true;
            }
            keybd_event(0x12, 0, KEYBD_EVENT_FLAGS(0), 0); // Alt down/up unlocks SetForegroundWindow
            keybd_event(0x12, 0, KEYEVENTF_KEYUP, 0);
            let _ = SetForegroundWindow(hwnd);
            if !is_foreground(win) {
                let other = GetWindowThreadProcessId(GetForegroundWindow(), None);
                let me = GetCurrentThreadId();
                let _ = AttachThreadInput(me, other, true);
                let _ = BringWindowToTop(hwnd);
                let _ = SetForegroundWindow(hwnd);
                let _ = AttachThreadInput(me, other, false);
            }
        }
        is_foreground(win)
    }

    /// True when something else lies over most of the game window.
    pub fn is_covered(win: &WindowInfo) -> bool {
        const GRID: [f64; 5] = [0.04, 0.27, 0.5, 0.73, 0.96];
        let mut hits = 0;
        for fy in GRID {
            for fx in GRID {
                let (x, y) = win.to_screen(fx * (win.width() - 1) as f64, fy * (win.height() - 1) as f64);
                unsafe {
                    let h = WindowFromPoint(POINT { x, y });
                    if !h.0.is_null() && GetAncestor(h, GA_ROOT) == handle(win.hwnd) {
                        hits += 1;
                    }
                }
            }
        }
        (hits as f64) < 0.9 * (GRID.len() * GRID.len()) as f64
    }

    /// Grab the client area from the screen as BGR.
    pub fn capture(win: &WindowInfo) -> Option<Image> {
        grab(win, false)
    }

    /// The game window's own picture (PrintWindow), even while other windows cover it. `None` when
    /// minimized or when the game does not hand one out.
    pub fn capture_window(win: &WindowInfo) -> Option<Image> {
        if unsafe { IsIconic(handle(win.hwnd)).as_bool() } {
            return None;
        }
        let image = grab(win, true)?;
        // one flat colour = no real picture
        let first = image.data.first().copied()?;
        image.data.iter().step_by(97).any(|&v| v.abs_diff(first) > 4).then_some(image)
    }

    fn grab(win: &WindowInfo, own: bool) -> Option<Image> {
        let (w, h) = (win.width(), win.height());
        if w <= 0 || h <= 0 {
            return None;
        }
        let mut bgra = vec![0u8; w as usize * h as usize * 4];
        let lines = unsafe {
            let screen = GetDC(None);
            let dc = CreateCompatibleDC(Some(screen));
            let bitmap = CreateCompatibleBitmap(screen, w, h);
            let old = SelectObject(dc, bitmap.into());
            // 3 = PW_CLIENTONLY | PW_RENDERFULLCONTENT (needed for DirectX windows)
            let copied = if own {
                PrintWindow(handle(win.hwnd), dc, PRINT_WINDOW_FLAGS(3)).as_bool()
            } else {
                BitBlt(dc, 0, 0, w, h, Some(screen), win.client.0, win.client.1, SRCCOPY).is_ok()
            };
            SelectObject(dc, old);
            let mut info = BITMAPINFO {
                bmiHeader: BITMAPINFOHEADER {
                    biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                    biWidth: w,
                    biHeight: -h, // top down
                    biPlanes: 1,
                    biBitCount: 32,
                    ..Default::default()
                },
                ..Default::default()
            };
            let lines = if copied {
                GetDIBits(dc, bitmap, 0, h as u32, Some(bgra.as_mut_ptr().cast()), &mut info, DIB_RGB_COLORS)
            } else {
                0
            };
            let _ = DeleteObject(bitmap.into());
            let _ = DeleteDC(dc);
            ReleaseDC(None, screen);
            lines
        };
        (lines == h).then(|| Image {
            width: w as usize,
            height: h as usize,
            data: bgra.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect(),
        })
    }
}
