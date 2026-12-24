//! OCR items and fuzzy text helpers (Python: ui/ocr.py). `similarity` reproduces difflib's ratio,
//! so match thresholds mean the same as in Python.

use std::collections::{BTreeSet, HashMap};
use unicode_normalization::{char::canonical_combining_class, UnicodeNormalization};

use super::Image;

#[derive(Clone, Debug, PartialEq)]
pub struct OcrItem {
    pub text: String,
    /// x0, y0, x1, y1 in image pixels.
    pub bbox: [f64; 4],
    pub conf: f64,
}

impl OcrItem {
    pub fn new(text: &str, bbox: [f64; 4], conf: f64) -> Self {
        OcrItem { text: text.to_string(), bbox, conf }
    }
    pub fn cx(&self) -> f64 {
        (self.bbox[0] + self.bbox[2]) / 2.0
    }
    pub fn cy(&self) -> f64 {
        (self.bbox[1] + self.bbox[3]) / 2.0
    }
}

/// Anything that reads text from an image. An engine that is missing returns nothing.
pub trait Ocr {
    fn read(&mut self, image: &Image) -> Vec<OcrItem>;
}

/// Lowercase, strip accents and punctuation noise, collapse whitespace.
pub fn normalize(text: &str) -> String {
    let t: String = text.nfkd().filter(|&c| canonical_combining_class(c) == 0).collect();
    let t = t.replace('\u{df}', "ss").to_lowercase();
    let t: String = t
        .chars()
        .map(|c| if c.is_alphanumeric() || "_.,:/%$\u{20ac}-".contains(c) { c } else { ' ' })
        .collect();
    t.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// `difflib.SequenceMatcher(None, a, b).ratio()`, including the "popular element" heuristic.
fn ratio(a: &[char], b: &[char]) -> f64 {
    if a.is_empty() && b.is_empty() {
        return 1.0;
    }
    let mut b2j: HashMap<char, Vec<usize>> = HashMap::new();
    for (j, &c) in b.iter().enumerate() {
        b2j.entry(c).or_default().push(j);
    }
    if b.len() >= 200 {
        let limit = b.len() / 100 + 1;
        b2j.retain(|_, v| v.len() <= limit);
    }
    let mut matched = 0;
    let mut queue = vec![(0, a.len(), 0, b.len())];
    while let Some((alo, ahi, blo, bhi)) = queue.pop() {
        let (mut bi, mut bj, mut size) = (alo, blo, 0);
        let mut j2len: HashMap<usize, usize> = HashMap::new();
        for i in alo..ahi {
            let mut next = HashMap::new();
            for &j in b2j.get(&a[i]).map(|v| v.as_slice()).unwrap_or(&[]) {
                if j < blo {
                    continue;
                }
                if j >= bhi {
                    break;
                }
                let k = j.checked_sub(1).and_then(|p| j2len.get(&p)).copied().unwrap_or(0) + 1;
                next.insert(j, k);
                if k > size {
                    (bi, bj, size) = (i + 1 - k, j + 1 - k, k);
                }
            }
            j2len = next;
        }
        while bi > alo && bj > blo && a[bi - 1] == b[bj - 1] {
            (bi, bj, size) = (bi - 1, bj - 1, size + 1);
        }
        while bi + size < ahi && bj + size < bhi && a[bi + size] == b[bj + size] {
            size += 1;
        }
        if size > 0 {
            matched += size;
            if alo < bi && blo < bj {
                queue.push((alo, bi, blo, bj));
            }
            if bi + size < ahi && bj + size < bhi {
                queue.push((bi + size, ahi, bj + size, bhi));
            }
        }
    }
    2.0 * matched as f64 / (a.len() + b.len()) as f64
}

/// 0..1 similarity, order-aware, tolerant to OCR noise.
pub fn similarity(a: &str, b: &str) -> f64 {
    let a: Vec<char> = normalize(a).chars().collect();
    let b: Vec<char> = normalize(b).chars().collect();
    if a.is_empty() || b.is_empty() {
        return 0.0;
    }
    ratio(&a, &b)
}

/// Best similarity of `needle` against any same-length-ish word window of `haystack`.
pub fn partial_similarity(needle: &str, haystack: &str) -> f64 {
    let (n, h) = (normalize(needle), normalize(haystack));
    if n.is_empty() || h.is_empty() {
        return 0.0;
    }
    if h.contains(&n) {
        return 1.0;
    }
    let nc: Vec<char> = n.chars().collect();
    let hc: Vec<char> = h.chars().collect();
    let hw: Vec<&str> = h.split_whitespace().collect();
    let mut best = if hc.len() as f64 <= nc.len() as f64 * 1.3 { ratio(&nc, &hc) } else { 0.0 };
    let k = n.split_whitespace().count();
    for size in BTreeSet::from([k.saturating_sub(1).max(1), k, k + 1]) {
        for i in 0..(hw.len() + 1).saturating_sub(size).max(1) {
            let window: Vec<char> = hw[i.min(hw.len())..(i + size).min(hw.len())].join(" ").chars().collect();
            best = f64::max(best, ratio(&nc, &window));
        }
    }
    best
}

pub fn fuzzy_contains(text: &str, query: &str, threshold: f64) -> bool {
    partial_similarity(query, text) >= threshold
}

/// The item best matching `query`: higher score, then shorter line, then higher confidence.
pub fn find_text<'a>(items: &'a [OcrItem], query: &str, threshold: f64) -> Option<&'a OcrItem> {
    let mut best: Option<((f64, usize, f64), &OcrItem)> = None;
    for it in items {
        let s = partial_similarity(query, &it.text);
        if s < threshold {
            continue;
        }
        let len = normalize(&it.text).chars().count();
        let better = match &best {
            None => true,
            Some(((bs, bl, bc), _)) => s > *bs || (s == *bs && (len < *bl || (len == *bl && it.conf > *bc))),
        };
        if better {
            best = Some(((s, len, it.conf), it));
        }
    }
    best.map(|(_, it)| it)
}

pub fn find_all<'a>(items: &'a [OcrItem], query: &str, threshold: f64) -> Vec<&'a OcrItem> {
    items.iter().filter(|it| partial_similarity(query, &it.text) >= threshold).collect()
}

/// Items in reading order, one line per visual row.
pub fn lines_text(items: &[OcrItem]) -> String {
    group_rows(items, 0.6).into_iter().map(|(_, t)| t).collect::<Vec<_>>().join("\n")
}

/// Group items into visual rows: `(cy, joined text)`, top to bottom. Python's default `tol` is 0.6.
pub fn group_rows(items: &[OcrItem], tol: f64) -> Vec<(f64, String)> {
    let mut its: Vec<&OcrItem> = items.iter().collect();
    its.sort_by(|a, b| a.cy().total_cmp(&b.cy()).then(a.bbox[0].total_cmp(&b.bbox[0])));
    let mut rows: Vec<(f64, Vec<&OcrItem>)> = Vec::new();
    for it in its {
        let h = f64::max(1.0, it.bbox[3] - it.bbox[1]);
        match rows.last_mut() {
            Some((cy, row)) if (*cy - it.cy()).abs() <= h * tol => {
                row.push(it);
                *cy = row.iter().map(|i| i.cy()).sum::<f64>() / row.len() as f64;
            }
            _ => rows.push((it.cy(), vec![it])),
        }
    }
    rows.into_iter()
        .map(|(cy, mut r)| {
            r.sort_by(|a, b| a.bbox[0].total_cmp(&b.bbox[0]));
            (cy, r.iter().map(|i| i.text.as_str()).collect::<Vec<_>>().join(" "))
        })
        .collect()
}
