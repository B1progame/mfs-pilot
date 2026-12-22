"""Draws the MFS Pilot mark: a swept jet on a rising flight path (writes SVG, PNG, ICO)."""
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter

ROOT = Path(__file__).resolve().parent.parent
# 64 x 64 design grid, jet pointing up; rotated 45 deg around its centre when drawn
JET = [(0, -19), (2.6, -15.5), (3, -5), (18, 4.5), (18, 8.5), (3, 4), (2.4, 12), (7.5, 16.5), (7.5, 19),
       (0, 16.8), (-7.5, 19), (-7.5, 16.5), (-2.4, 12), (-3, 4), (-18, 8.5), (-18, 4.5), (-3, -5), (-2.6, -15.5)]
CX, CY, K, A = 36.0, 28.0, 0.95, math.radians(45)
PTS = [(CX + K * (x * math.cos(A) - y * math.sin(A)), CY + K * (x * math.sin(A) + y * math.cos(A))) for x, y in JET]
P0, P1, P2 = (9.0, 55.0), (13.0, 41.0), (26.0, 37.5)      # contrail (quadratic)


def trail(n=60):
    for i in range(n + 1):
        t = i / n
        yield tuple((1 - t) ** 2 * a + 2 * (1 - t) * t * b + t * t * c for a, b, c in zip(P0, P1, P2)), t


def png(size=1024):
    S = size * 4
    u = S / 64.0
    bg = Image.new("RGBA", (S, S))
    d = ImageDraw.Draw(bg)
    for y in range(S):                                      # dark gray to near black
        v = int(30 - 22 * y / S)
        d.line([(0, y), (S, y)], fill=(v, v, v + 2, 255))
    mask = Image.new("L", (S, S), 0)
    ImageDraw.Draw(mask).rounded_rectangle([0, 0, S - 1, S - 1], radius=int(15 * u), fill=255)
    art = Image.new("RGBA", (S, S))
    a = ImageDraw.Draw(art)
    for (x, y), t in trail(220):
        r = (0.35 + 1.25 * t) * u
        a.ellipse([x * u - r, y * u - r, x * u + r, y * u + r], fill=(45, 212, 191, int(40 + 215 * t)))
    a.polygon([(x * u, y * u) for x, y in PTS], fill=(245, 248, 248, 255))
    glow = art.filter(ImageFilter.GaussianBlur(2.2 * u))
    out = Image.alpha_composite(Image.alpha_composite(bg, glow), art)
    edge = ImageDraw.Draw(out)
    edge.rounded_rectangle([int(.4 * u), int(.4 * u), S - int(.4 * u), S - int(.4 * u)], radius=int(14.6 * u),
                           outline=(70, 72, 76, 255), width=int(.55 * u))
    out.putalpha(mask)
    return out.resize((size, size), Image.LANCZOS)


def svg_inner():
    jet = "M" + " L".join(f"{x:.1f} {y:.1f}" for x, y in PTS) + "Z"
    return (f'<path d="M{P0[0]:g} {P0[1]:g} Q{P1[0]:g} {P1[1]:g} {P2[0]:g} {P2[1]:g}" fill="none" '
            f'stroke="var(--accent,#2dd4bf)" stroke-width="3.2" stroke-linecap="round"/>'
            f'<path d="{jet}" fill="#f5f8f8" stroke="#f5f8f8" stroke-width=".6" stroke-linejoin="round"/>')


if __name__ == "__main__":
    img = png(1024)
    img.resize((512, 512), Image.LANCZOS).save(ROOT / "desktop/src-tauri/icons/icon.png")
    img.save(ROOT / "desktop/src-tauri/icons/icon.ico", sizes=[(s, s) for s in (16, 24, 32, 48, 64, 128, 256)])
    img.save(ROOT / "assets/logo.png")
    print(svg_inner())
