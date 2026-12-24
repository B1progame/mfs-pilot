//! Screen reading and input (Python: mfs_pilot/ui/).
pub mod input;
#[cfg(windows)]
pub mod intercom;
pub mod mission;
pub mod ocr;
pub mod window;
#[cfg(windows)]
pub mod winocr;

/// A screen grab: tightly packed BGR, `width * height * 3` bytes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl Image {
    pub fn new(width: usize, height: usize) -> Self {
        Image { width, height, data: vec![0; width * height * 3] }
    }

    /// Like the numpy slice `img[y0:y1, x0:x1]`, clamped to the image.
    pub fn crop(&self, x0: i64, y0: i64, x1: i64, y1: i64) -> Image {
        let cx = |v: i64| v.clamp(0, self.width as i64) as usize;
        let cy = |v: i64| v.clamp(0, self.height as i64) as usize;
        let (x0, y0) = (cx(x0), cy(y0));
        let (x1, y1) = (cx(x1).max(x0), cy(y1).max(y0));
        let mut out = Image::new(x1 - x0, y1 - y0);
        let n = out.width * 3;
        for row in 0..out.height {
            let src = ((y0 + row) * self.width + x0) * 3;
            out.data[row * n..(row + 1) * n].copy_from_slice(&self.data[src..src + n]);
        }
        out
    }
}
