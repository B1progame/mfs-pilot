"""OCR wrapper and fuzzy text helpers.

RapidOCR is an OPTIONAL dependency (``rapidocr`` 3.x or ``rapidocr_onnxruntime``). If neither
imports, ``OcrEngine.available`` is False and ``read`` returns [] so callers degrade gracefully.
Fuzzy matching uses difflib only (rapidfuzz is not required).
"""
from __future__ import annotations

import difflib
import re
import unicodedata
from typing import Callable, NamedTuple, Optional, Sequence

BBox = tuple  # (x0, y0, x1, y1) in image pixels


class OcrItem(NamedTuple):
    text: str
    bbox: tuple
    conf: float

    @property
    def cx(self) -> float:
        return (self.bbox[0] + self.bbox[2]) / 2.0

    @property
    def cy(self) -> float:
        return (self.bbox[1] + self.bbox[3]) / 2.0

    @property
    def center(self) -> tuple:
        return (self.cx, self.cy)


def normalize(text: str) -> str:
    """Lowercase, strip accents/punctuation noise, collapse whitespace (umlauts -> a/o/u)."""
    t = unicodedata.normalize("NFKD", text or "")
    t = "".join(c for c in t if not unicodedata.combining(c))
    t = t.replace("\u00df", "ss").lower()
    t = re.sub(r"[^\w\s.,:/%$\u20ac-]", " ", t)
    return re.sub(r"\s+", " ", t).strip()


def similarity(a: str, b: str) -> float:
    """0..1 similarity, order-aware, tolerant to OCR noise."""
    a, b = normalize(a), normalize(b)
    if not a or not b:
        return 0.0
    return difflib.SequenceMatcher(None, a, b).ratio()


def partial_similarity(needle: str, haystack: str) -> float:
    """Best similarity of ``needle`` against any same-length-ish word window of haystack.

    1.0 when needle is an exact substring (normalised)."""
    n, h = normalize(needle), normalize(haystack)
    if not n or not h:
        return 0.0
    if n in h:
        return 1.0
    nw = n.split()
    hw = h.split()
    best = difflib.SequenceMatcher(None, n, h).ratio() if len(h) <= len(n) * 1.3 else 0.0
    k = len(nw)
    for size in {max(1, k - 1), k, k + 1}:
        for i in range(0, max(1, len(hw) - size + 1)):
            window = " ".join(hw[i:i + size])
            best = max(best, difflib.SequenceMatcher(None, n, window).ratio())
    return best


def fuzzy_contains(text: str, query: str, threshold: float = 0.8) -> bool:
    return partial_similarity(query, text) >= threshold


def find_text(image_or_items, query: str, threshold: float = 0.8,
              engine: Optional["OcrEngine"] = None) -> Optional[OcrItem]:
    """Find the OCR item best matching ``query``.

    ``image_or_items`` may be a numpy image (OCR'd with ``engine``/default engine) or an already
    OCR'd list of OcrItem. Returns the best item (score >= threshold) or None. Exact substring
    matches beat fuzzy ones; shorter lines win ties (the label itself, not a paragraph)."""
    items = _as_items(image_or_items, engine)
    best, best_key = None, None
    for it in items:
        s = partial_similarity(query, it.text)
        if s < threshold:
            continue
        key = (s, -len(normalize(it.text)), it.conf)
        if best_key is None or key > best_key:
            best, best_key = it, key
    return best


def find_all(image_or_items, query: str, threshold: float = 0.8,
             engine: Optional["OcrEngine"] = None) -> list:
    items = _as_items(image_or_items, engine)
    return [it for it in items if partial_similarity(query, it.text) >= threshold]


def _as_items(image_or_items, engine) -> list:
    if isinstance(image_or_items, (list, tuple)):
        return [i if isinstance(i, OcrItem) else OcrItem(*i) for i in image_or_items]
    return (engine or default_engine()).read(image_or_items)


def lines_text(items: Sequence[OcrItem]) -> str:
    """Join items in reading order (top-to-bottom, left-to-right) with newlines per row."""
    return "\n".join(t for _, t in group_rows(items))


def group_rows(items: Sequence[OcrItem], tol: float = 0.6) -> list:
    """Group items into visual rows. Returns [(cy, 'joined text'), ...] top to bottom."""
    its = sorted(items, key=lambda i: (i.cy, i.bbox[0]))
    rows: list = []
    for it in its:
        h = max(1.0, it.bbox[3] - it.bbox[1])
        if rows and abs(rows[-1][0] - it.cy) <= h * tol:
            rows[-1][1].append(it)
            rows[-1][0] = sum(i.cy for i in rows[-1][1]) / len(rows[-1][1])
        else:
            rows.append([it.cy, [it]])
    return [(cy, " ".join(i.text for i in sorted(r, key=lambda x: x.bbox[0]))) for cy, r in rows]


class OcrEngine:
    """RapidOCR wrapper. ``backend`` may be injected (callable image -> list of (text,bbox,conf))."""

    def __init__(self, backend: Optional[Callable] = None, min_conf: float = 0.3):
        self.min_conf = min_conf
        self._backend = backend
        self._engine = None
        self._kind = "injected" if backend else None
        if backend is None:
            self._load()

    def _load(self) -> None:
        try:
            from rapidocr import RapidOCR  # type: ignore
            self._engine, self._kind = RapidOCR(), "rapidocr3"
            return
        except Exception:
            pass
        try:
            from rapidocr_onnxruntime import RapidOCR  # type: ignore
            try:            # game text is never upside down: skip the angle classifier
                self._engine = RapidOCR(use_angle_cls=False)
            except Exception:
                self._engine = RapidOCR()
            self._kind = "rapidocr_onnx"
        except Exception:
            self._engine, self._kind = None, None

    @property
    def available(self) -> bool:
        return self._backend is not None or self._engine is not None

    def read(self, image) -> list:
        """OCR a numpy image (BGR or RGB, HxWx3/4). Returns list[OcrItem]; [] if OCR unavailable."""
        if image is None:
            return []
        if self._backend is not None:
            raw = self._backend(image)
            return [OcrItem(str(t), tuple(b), float(c)) for t, b, c in raw if float(c) >= self.min_conf]
        if self._engine is None:
            return []
        img = image[..., :3] if getattr(image, "ndim", 0) == 3 and image.shape[2] == 4 else image
        try:
            res = self._engine(img)
        except Exception:
            return []
        out: list = []
        if self._kind == "rapidocr3":
            boxes = getattr(res, "boxes", None)
            txts = getattr(res, "txts", None)
            scores = getattr(res, "scores", None)
            if boxes is None or txts is None:
                return []
            for b, t, s in zip(boxes, txts, scores):
                out.append(OcrItem(str(t), _box_to_bbox(b), float(s)))
        else:
            result = res[0] if isinstance(res, tuple) else res
            for row in result or []:
                b, t, s = row[0], row[1], row[2]
                out.append(OcrItem(str(t), _box_to_bbox(b), float(s)))
        return [i for i in out if i.conf >= self.min_conf]


def _box_to_bbox(b) -> tuple:
    xs = [float(p[0]) for p in b]
    ys = [float(p[1]) for p in b]
    return (min(xs), min(ys), max(xs), max(ys))


_default: Optional[OcrEngine] = None


def default_engine() -> OcrEngine:
    global _default
    if _default is None:
        _default = OcrEngine()
    return _default
