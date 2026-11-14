"""Overlay rendering for the paper video (video/STYLE.md): cards, chapter cards, lower
thirds, HUD, captions and the PiP plot card, all as RGBA PIL images at 1920x1080 so that
ffmpeg can overlay them.  Inter 400/600 for UI text; math is rendered with LaTeX by
matplotlib (figstyle) to transparent PNGs.

Palette and sizes are the STYLE.md values.
"""
from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
W, H = 1920, 1080
NAVY = (11, 61, 145, 255)
TEXT = (51, 51, 51, 255)
TEXT2 = (122, 122, 122, 255)
RULE = (208, 212, 218, 255)
RED = (200, 30, 30, 255)
BG_TOP, BG_BOT = (247, 248, 250), (233, 236, 241)
MARGIN_X, MARGIN_Y = 80, 60
FONT_REG = str(HERE / "fonts/Inter-Regular.ttf")
FONT_SEMI = str(HERE / "fonts/Inter-SemiBold.ttf")


def font(size: int, weight: int = 400) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_SEMI if weight >= 600 else FONT_REG, size)


def ease(x: float) -> float:
    """cubic in-out on [0,1]"""
    x = min(1.0, max(0.0, x))
    return 4 * x ** 3 if x < 0.5 else 1 - (-2 * x + 2) ** 3 / 2


def background() -> Image.Image:
    img = Image.new("RGBA", (W, H))
    px = img.load()
    for y in range(H):
        a = y / (H - 1)
        c = tuple(int(BG_TOP[i] * (1 - a) + BG_BOT[i] * a) for i in range(3)) + (255,)
        for x in range(W):
            px[x, y] = c
    return img


_BG = None


def bg() -> Image.Image:
    global _BG
    if _BG is None:
        _BG = background()
    return _BG.copy()


def text_width(draw, s, f):
    return draw.textbbox((0, 0), s, font=f)[2]


def chip(draw, xy, label, f):
    x, y = xy
    w = text_width(draw, label, f) + 28
    h = f.size + 14
    draw.rounded_rectangle([x, y, x + w, y + h], radius=h // 2, fill=NAVY)
    draw.text((x + 14, y + 6), label, font=f, fill=(255, 255, 255, 255))
    return w, h


def logo_placeholder(draw, x, y, text):
    """Monochrome placeholder box, 72 px high (logos are not in the pack; flagged in the report)."""
    w = 220
    draw.rectangle([x, y, x + w, y + 72], outline=TEXT2, width=2)
    f = font(20, 600)
    draw.text((x + (w - text_width(draw, text, f)) / 2, y + 24), text, font=f, fill=TEXT2)


def title_card(title_lines: list[str], authors: str, affiliations: str, chip_text: str) -> Image.Image:
    img = bg(); d = ImageDraw.Draw(img)
    f_t = font(64, 600); f_a = font(30, 400); f_af = font(24, 400)
    y = 300
    for line in title_lines:
        d.text(((W - text_width(d, line, f_t)) / 2, y), line, font=f_t, fill=TEXT); y += 80
    y += 20
    if authors:
        d.text(((W - text_width(d, authors, f_a)) / 2, y), authors, font=f_a, fill=TEXT); y += 44
    d.text(((W - text_width(d, affiliations, f_af)) / 2, y), affiliations, font=f_af, fill=TEXT2); y += 70
    cw = text_width(d, chip_text, font(22, 600)) + 28
    chip(d, ((W - cw) / 2, y), chip_text, font(22, 600))
    logo_placeholder(d, MARGIN_X, H - MARGIN_Y - 72, "RAPTOR Lab")
    logo_placeholder(d, W - MARGIN_X - 220, H - MARGIN_Y - 72, "TAMIU")
    return img


def chapter_card(number: int, title: str, subtitle: str) -> Image.Image:
    img = bg(); d = ImageDraw.Draw(img)
    f_n = font(30, 600); f_t = font(48, 600); f_s = font(26, 400)
    y = 430
    d.text((MARGIN_X + 120, y - 50), f"{number:02d}", font=f_n, fill=NAVY)
    d.text((MARGIN_X + 120, y), title, font=f_t, fill=TEXT)
    d.rectangle([MARGIN_X + 120, y + 70, MARGIN_X + 360, y + 72], fill=NAVY)
    d.text((MARGIN_X + 120, y + 90), subtitle, font=f_s, fill=TEXT2)
    return img


def end_card(repo: str, paper: str, contact: str) -> Image.Image:
    img = bg(); d = ImageDraw.Draw(img)
    f1 = font(36, 600); f2 = font(26, 400)
    y = 380
    d.text(((W - text_width(d, "Code and data", f1)) / 2, y), "Code and data", font=f1, fill=TEXT); y += 56
    d.text(((W - text_width(d, repo, f2)) / 2, y), repo, font=f2, fill=NAVY); y += 70
    for line in paper.split("\n"):
        d.text(((W - text_width(d, line, f2)) / 2, y), line, font=f2, fill=TEXT); y += 38
    y += 20
    d.text(((W - text_width(d, contact, f2)) / 2, y), contact, font=f2, fill=TEXT2)
    logo_placeholder(d, MARGIN_X, H - MARGIN_Y - 72, "RAPTOR Lab")
    logo_placeholder(d, W - MARGIN_X - 220, H - MARGIN_Y - 72, "TAMIU")
    return img


PLATE = (255, 255, 255, 232)


def plate(d, box, radius=8):
    """Label plate shared by every on-scene label (same look as the PiP plot card):
    white, 1 px rule border, 8 px radius; dark text goes on top, no outline or shadow."""
    d.rounded_rectangle(box, radius=radius, fill=PLATE, outline=RULE, width=1)


def lower_third(name: str, desc: str, progress: float) -> Image.Image:
    """Transparent layer; progress in [0,1] slides it in from the left (eased)."""
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(img)
    f1 = font(30, 600); f2 = font(24, 400)
    w = max(text_width(d, name, f1), text_width(d, desc, f2)) + 60
    x = -w + (MARGIN_X + w) * ease(progress)
    y = H - MARGIN_Y - 230
    plate(d, [x, y, x + w, y + 96])
    d.rounded_rectangle([x + 12, y + 16, x + 16, y + 80], radius=2, fill=NAVY)
    d.text((x + 32, y + 14), name, font=f1, fill=TEXT)
    d.text((x + 32, y + 54), desc, font=f2, fill=TEXT2)
    return img


def hud(t_sim: float, speed: str, controller: str, disturbance: bool, altitude: float | None = None) -> Image.Image:
    """Top-right plate: controller, sim clock (fixed-width digits), playback speed, altitude, disturbance flag."""
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(img)
    f = font(22, 400); fb = font(22, 600)
    rows = [(controller, fb, TEXT), (f"t = {t_sim:.2f} s", f, TEXT), (f"playback {speed}", f, NAVY)]
    if altitude is not None:
        rows.append((f"h = {altitude:.1f} m", f, TEXT))
    rows.append(("disturbance on" if disturbance else "", f, RED))
    w = 236; pad = 16; lh = 31
    n = len(rows) if rows[-1][0] or _hud_reserve(controller) else len(rows) - 1
    x1 = W - MARGIN_X; x0 = x1 - w; y0 = MARGIN_Y
    plate(d, [x0, y0, x1, y0 + 2 * pad + n * lh - 6])
    y = y0 + pad - 2
    for s, fnt, col in rows[:n]:
        if s:
            d.text((x0 + pad, y), s, font=fnt, fill=col)
        y += lh
    return img


_HUD_KEEP_ROW: set = set()


def _hud_reserve(controller: str) -> bool:
    """Keep the (empty) disturbance row so the plate does not change height during a shot."""
    return controller in _HUD_KEEP_ROW


def hud_reserve_disturbance_row(controller: str, on: bool = True):
    (_HUD_KEEP_ROW.add if on else _HUD_KEEP_ROW.discard)(controller)


def tile_label(text: str) -> Image.Image:
    img = Image.new("RGBA", (940, 520), (0, 0, 0, 0)); d = ImageDraw.Draw(img)
    f = font(24, 600)
    plate(d, [14, 14, 14 + text_width(d, text, f) + 28, 14 + 44])
    d.text((28, 21), text, font=f, fill=TEXT)
    return img


def pip_card(plot_png: Path) -> Image.Image:
    """560x300 white card, 1 px #d0d4da border, 8 px radius, 90 % opacity, with the plot inside."""
    card = Image.new("RGBA", (560, 300), (0, 0, 0, 0)); d = ImageDraw.Draw(card)
    d.rounded_rectangle([0, 0, 559, 299], radius=8, fill=(255, 255, 255, 230), outline=RULE)
    plot = Image.open(plot_png).convert("RGBA")
    plot.thumbnail((540, 280))
    card.alpha_composite(plot, (10 + (540 - plot.width) // 2, 10 + (280 - plot.height) // 2))
    return card


def wrap_caption(text: str, width: int = 42) -> list[str]:
    """Split narration text into caption chunks of <= 2 lines x width chars."""
    words = text.split(); chunks, cur = [], ""
    lines = []
    for w in words:
        if len(cur) + len(w) + 1 > width:
            lines.append(cur); cur = w
        else:
            cur = (cur + " " + w).strip()
    if cur:
        lines.append(cur)
    for i in range(0, len(lines), 2):
        chunks.append("\n".join(lines[i:i + 2]))
    return chunks
