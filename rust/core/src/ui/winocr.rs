//! Windows' built-in OCR (`Windows.Media.Ocr`) behind the `Ocr` trait. Python used RapidOCR, so
//! what gets read can differ. One item per recognised line, confidence 1.0 (Windows gives none).

use windows::Graphics::Imaging::{BitmapPixelFormat, SoftwareBitmap};
use windows::Media::Ocr::OcrEngine;
use windows::Storage::Streams::DataWriter;

use super::ocr::{Ocr, OcrItem};
use super::Image;

pub struct WindowsOcr {
    engine: OcrEngine,
}

impl WindowsOcr {
    /// Uses the OCR language of the user's profile; `Err` when Windows has none installed.
    pub fn new() -> windows::core::Result<Self> {
        Ok(WindowsOcr { engine: OcrEngine::TryCreateFromUserProfileLanguages()? })
    }

    fn recognise(&self, image: &Image) -> windows::core::Result<Vec<OcrItem>> {
        // Windows refuses images above this size: keep every n-th pixel
        let limit = OcrEngine::MaxImageDimension()?.max(1) as usize;
        let step = image.width.max(image.height).div_ceil(limit).max(1);
        let (w, h) = (image.width / step, image.height / step);
        let mut bgra = Vec::with_capacity(w * h * 4);
        for y in 0..h {
            for x in 0..w {
                let at = (y * step * image.width + x * step) * 3;
                bgra.extend_from_slice(&image.data[at..at + 3]);
                bgra.push(255);
            }
        }
        let writer = DataWriter::new()?;
        writer.WriteBytes(&bgra)?;
        let buffer = writer.DetachBuffer()?;
        let bitmap =
            SoftwareBitmap::CreateCopyFromBuffer(&buffer, BitmapPixelFormat::Bgra8, w as i32, h as i32)?;
        let result = self.engine.RecognizeAsync(&bitmap)?.join()?;
        let mut items = Vec::new();
        for line in result.Lines()? {
            let mut bbox = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
            for word in line.Words()? {
                let r = word.BoundingRect()?;
                let s = step as f64;
                bbox[0] = bbox[0].min(r.X as f64 * s);
                bbox[1] = bbox[1].min(r.Y as f64 * s);
                bbox[2] = bbox[2].max((r.X + r.Width) as f64 * s);
                bbox[3] = bbox[3].max((r.Y + r.Height) as f64 * s);
            }
            if bbox[0] <= bbox[2] {
                items.push(OcrItem { text: line.Text()?.to_string(), bbox, conf: 1.0 });
            }
        }
        Ok(items)
    }
}

impl Ocr for WindowsOcr {
    fn read(&mut self, image: &Image) -> Vec<OcrItem> {
        if image.width == 0 || image.height == 0 {
            return Vec::new();
        }
        self.recognise(image).unwrap_or_else(|e| {
            eprintln!("Windows OCR failed: {e}");
            Vec::new()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use windows::core::w;
    use windows::Win32::Graphics::Gdi::*;

    /// Black text on white, drawn into memory (no window is touched).
    fn draw(text: &str) -> Image {
        let (width, height) = (600i32, 120i32);
        let mut bgra = vec![0u8; (width * height * 4) as usize];
        let chars: Vec<u16> = text.encode_utf16().collect();
        unsafe {
            let dc = CreateCompatibleDC(None);
            let mut info = BITMAPINFO {
                bmiHeader: BITMAPINFOHEADER {
                    biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                    biWidth: width,
                    biHeight: -height,
                    biPlanes: 1,
                    biBitCount: 32,
                    ..Default::default()
                },
                ..Default::default()
            };
            let mut bits = std::ptr::null_mut();
            let bitmap = CreateDIBSection(Some(dc), &info, DIB_RGB_COLORS, &mut bits, None, 0).unwrap();
            let font = CreateFontW(48, 0, 0, 0, 400, 0, 0, 0, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, 0, w!("Arial"));
            let old_bitmap = SelectObject(dc, bitmap.into());
            let old_font = SelectObject(dc, font.into());
            let _ = PatBlt(dc, 0, 0, width, height, WHITENESS);
            let _ = TextOutW(dc, 20, 30, &chars);
            GetDIBits(dc, bitmap, 0, height as u32, Some(bgra.as_mut_ptr().cast()), &mut info, DIB_RGB_COLORS);
            SelectObject(dc, old_font);
            SelectObject(dc, old_bitmap);
            let _ = DeleteObject(font.into());
            let _ = DeleteObject(bitmap.into());
            let _ = DeleteDC(dc);
        }
        Image {
            width: width as usize,
            height: height as usize,
            data: bgra.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect(),
        }
    }

    #[test]
    fn reads_drawn_text() {
        let Ok(mut ocr) = WindowsOcr::new() else {
            eprintln!("skipped: no Windows OCR language installed");
            return;
        };
        let items = ocr.read(&draw("Request Taxi Clearance"));
        assert!(crate::ui::ocr::find_text(&items, "request taxi", 0.85).is_some(), "{items:?}");
    }
}
