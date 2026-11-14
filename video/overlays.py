"""Drawing of the video: cover, section cards, end card, name tags, readout bars, lower
thirds and plot panels, as RGBA PIL images at 1920x1080.

Typography and layout of the lab's other supplementary videos (Carlito, a metric clone of
Calibri; left-aligned text; the paper's blue as accent) on white: white cover, section cards
and end card, and white panels with dark ink over the footage.
"""
from __future__ import annotations

import functools
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
W, H = 1920, 1080
FONTS = {"sans": HERE / "fonts/Carlito-Regular.ttf", "bold": HERE / "fonts/Carlito-Bold.ttf",
         "oblique": HERE / "fonts/Carlito-Italic.ttf"}
LOGOS = [HERE / "assets/logos" / n for n in ("tamiu.png", "raptor_lab.png", "cinvestav.png")]  # skipped if missing
DARK, ACCENT, LIGHT, GREY = (20, 22, 26), (90, 170, 255), (245, 245, 245), (185, 190, 198)
WHITE, INK, INK_GREY, PAPER_BLUE = (255, 255, 255), (28, 30, 36), (95, 100, 110), (0, 114, 189)
ALERT = (200, 30, 30)        # disturbance captions
PANEL = (255, 255, 255)      # plot panels
RULE = (205, 209, 216)       # hairline around the white panels (they sit on light footage)
# controller colours of the video (name tags and comparison plots)
CTRL_RGB = {"lipschitz": (0, 114, 189), "lipschitz_ff1": (0, 114, 189), "lipschitz_ff0": (0, 114, 189),
            "ftsmc": (217, 83, 25), "pd": (20, 20, 20), "native": (125, 125, 125)}


@functools.lru_cache(maxsize=None)
def font(key: str, size: float) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(FONTS[key]), int(size))


def ease(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return 4 * x ** 3 if x < 0.5 else 1 - (-2 * x + 2) ** 3 / 2


def window_alpha(t, t0, t1, ramp=0.3):
    """1 inside [t0, t1] with linear fades of `ramp` seconds, 0 outside."""
    return float(np.clip(min((t - t0) / ramp, (t1 - t) / ramp), 0.0, 1.0))


# ───────────────────────────── text with italic symbols ─────────────────────────────
def _run_font(key, size):
    if key == "sub":       # italic subscript
        return font("oblique", 0.62 * size), 0.2 * size
    return font(key, size), 0.0


def rich(draw, xy, parts, size, fill=INK):
    """One line of (string, font key) runs on a common baseline; returns its width."""
    x, y = xy
    base = y + font("sans", size).getmetrics()[0]
    for txt, key in parts:
        f, dy = _run_font(key, size)
        draw.text((x, base + dy), txt, font=f, fill=fill, anchor="ls")
        x += draw.textlength(txt, font=f)
    return x - xy[0]


def rich_width(draw, parts, size):
    return sum(draw.textlength(txt, font=_run_font(key, size)[0]) for txt, key in parts)


QE = [("‖", "sans"), ("q", "oblique"), ("e", "sub"), ("‖", "sans")]
TAU = [("‖τ‖", "sans")]


# ───────────────────────────── panels ─────────────────────────────
def panel(im, box, rgba, outline=RULE):
    """Alpha-blended rectangle on an RGBA image, with a hairline border."""
    layer = Image.new("RGBA", im.size, (0, 0, 0, 0))
    ImageDraw.Draw(layer).rectangle(box, fill=rgba, outline=outline, width=1 if outline else 0)
    im.alpha_composite(layer)


def name_tag(im, name, rgb, x, y, size=32, h=56):
    """Name of a controller on a white panel, a ringed dot of its colour before it."""
    r = size * 0.28
    w = ImageDraw.Draw(im).textlength(name, font=font("sans", size)) + 2 * r + 62
    panel(im, (x, y, x + w, y + h), (*WHITE, 235))
    d = ImageDraw.Draw(im)
    cy = y + h / 2
    d.ellipse((x + 22, cy - r, x + 22 + 2 * r, cy + r), fill=rgb, outline=INK, width=2)
    d.text((x + 22 + 2 * r + 14, cy), name, font=font("sans", size), fill=INK, anchor="lm")
    return w


def readout(im, parts, x, y, size=28, right=None):
    """Values in a white bar; at x, or right-aligned at `right`."""
    w = rich_width(ImageDraw.Draw(im), parts, size) + 44
    if right is not None:
        x = right - w
    panel(im, (x, y, x + w, y + size + 30), (*WHITE, 235))
    rich(ImageDraw.Draw(im), (x + 22, y + 12), parts, size, fill=INK)
    return w


def lower_third(im, kicker, title, left=40, bottom=H - 150, alpha=1.0, accent=PAPER_BLUE):
    """White caption band: a short label in the accent colour over a title."""
    if alpha <= 0:
        return
    layer = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    w = max(d.textlength(title, font=font("sans", 40)), 300) + 76
    y = bottom - 128
    d.rectangle((left, y, left + w, bottom), fill=(*WHITE, 235), outline=RULE)
    d.text((left + 34, y + 18), kicker, font=font("sans", 27), fill=accent)
    d.text((left + 34, y + 56), title, font=font("sans", 40), fill=INK)
    if alpha < 1:
        a = np.asarray(layer).copy()
        a[..., 3] = (a[..., 3] * alpha).astype(np.uint8)
        layer = Image.fromarray(a)
    im.alpha_composite(layer)


def plot_panel(im, plots, x, y, cursor_frac=None):
    """Light panel with the plot images stacked; a time cursor at cursor_frac of each axes.
    plots: [(RGBA image, (x0, x1, y0, y1) axes box in image fractions, origin top-left)]."""
    if not plots:
        return y
    w = max(p[0].width for p in plots) + 20
    h = sum(p[0].height for p in plots) + 10 * (len(plots) + 1)
    panel(im, (x, y, x + w, y + h), (*PANEL, 255))
    d = ImageDraw.Draw(im)
    yy = y + 10
    for img, (ax0, ax1, ay0, ay1) in plots:
        im.alpha_composite(img, (x + 10, yy))
        if cursor_frac is not None:
            cx = x + 10 + img.width * (ax0 + (ax1 - ax0) * min(1.0, max(0.0, cursor_frac)))
            d.line([cx, yy + img.height * ay0, cx, yy + img.height * ay1], fill=(110, 110, 110), width=2)
        yy += img.height + 10
    return y + h


def logo_row(im, x, y, height, gap=70):
    """Logos side by side at a common height, top-left corner at (x, y); missing files are skipped."""
    for path in LOGOS:
        if not path.exists():
            continue
        logo = Image.open(path)
        if logo.mode == "RGB":  # opaque white background: make the white connected to the border transparent
            from scipy import ndimage
            a = np.asarray(logo)
            labels, _ = ndimage.label((a > 235).all(axis=2))
            border = np.unique(np.r_[labels[0], labels[-1], labels[:, 0], labels[:, -1]])
            alpha = np.where(np.isin(labels, border[border > 0]), 0, 255).astype(np.uint8)
            logo = Image.fromarray(np.dstack([a, alpha]))
        logo = logo.convert("RGBA")
        logo = logo.crop(logo.getbbox())
        logo = logo.resize((round(logo.width * height / logo.height), height), Image.LANCZOS)
        im.alpha_composite(logo, (int(x), int(y)))
        x += logo.width + gap


# ───────────────────────────── cards ─────────────────────────────
def cover(meta: dict, background: Path | None) -> Image.Image:
    """Cover: a frame of the vehicle under a white gradient, title, authors, institutions, logos."""
    im = Image.new("RGBA", (W, H), (*WHITE, 255))
    if background is not None and Path(background).exists():
        k = float(meta.get("cover_scale", 1.0)); dx, dy = meta.get("cover_shift", [0, 0])   # vehicle to the right half
        bg = Image.open(background).convert("RGBA").resize((int(W * k), int(H * k)), Image.LANCZOS)
        im.paste(bg, (int(dx), int(dy)))
    grad = np.zeros((H, W, 4), np.uint8)
    grad[..., :3] = WHITE
    grad[..., 3] = (np.clip(1.25 - np.linspace(0, 1.6, W), 0, 1) ** 1.2 * 255).astype(np.uint8)[None, :]
    im.alpha_composite(Image.fromarray(grad))
    d = ImageDraw.Draw(im)
    x, y = 120, 170
    d.text((x, y), meta.get("kicker", "Supplementary video"), font=font("sans", 30), fill=PAPER_BLUE); y += 50
    title = "\n".join(meta["title_lines"])
    d.multiline_text((x, y), title, font=font("sans", 58), fill=INK, spacing=14); y += 72 * len(meta["title_lines"]) + 44
    if meta.get("authors"):
        d.text((x, y), meta["authors"], font=font("bold", 38), fill=INK); y += 58
    d.multiline_text((x, y), "\n".join(meta["affiliation_lines"]), font=font("sans", 30), fill=INK_GREY, spacing=10)
    logo_row(im, x, 740, 150)
    return im


def card(kicker, title, body="", extra=None, light=True, logos=False) -> Image.Image:
    """Section card: kicker, title, body; `extra` in the accent colour. White (dark with light=False)."""
    bg, fg, sub, acc = (WHITE, INK, INK_GREY, PAPER_BLUE) if light else (DARK, LIGHT, GREY, ACCENT)
    im = Image.new("RGBA", (W, H), (*bg, 255))
    d = ImageDraw.Draw(im)
    x, y = 260, 240 if logos else 330
    d.text((x, y + 30), kicker, font=font("sans", 30), fill=acc)
    d.multiline_text((x, y + 80), title, font=font("sans", 64), fill=fg, spacing=16)
    y += 80 + 90 * (title.count("\n") + 1) + 20
    if extra:
        d.text((x, y), extra, font=font("sans", 40), fill=acc)
        y += 80
    if body:
        d.multiline_text((x, y), body, font=font("sans", 32), fill=sub, spacing=14)
    if logos:
        logo_row(im, x, H - 310, 150)
    return im


def header(im, kicker, headline, x=104):
    """Kicker and headline of a comparison segment (top-left, on the white background)."""
    d = ImageDraw.Draw(im)
    d.text((x, 28), kicker, font=font("sans", 27), fill=PAPER_BLUE)
    d.text((x, 58), headline, font=font("sans", 38), fill=INK)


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
