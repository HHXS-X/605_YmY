"""Generate the three textures used by the mini 3D gallery.

The textures are generated rather than downloaded so the project has no extra
texture-license obligations.  They are ordinary sRGB PNG images; the renderer
decodes them through stb_image and converts them to linear light.

Run:  python tools/make_textures.py
"""
from __future__ import annotations

import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "assets", "textures")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(20261231)


def fractal_noise(h: int, w: int, octaves: int = 5, persistence: float = 0.55) -> np.ndarray:
    """Small value-noise fBm in [0, 1]."""
    total = np.zeros((h, w), dtype=np.float32)
    amplitude = 1.0
    norm = 0.0
    for o in range(octaves):
        gh = max(2, h // (2 ** (octaves - 1 - o)) // 4)
        gw = max(2, w // (2 ** (octaves - 1 - o)) // 4)
        grid = rng.random((gh + 1, gw + 1)).astype(np.float32)
        img = Image.fromarray((grid * 255).astype(np.uint8), mode="L").resize((w, h), Image.Resampling.BICUBIC)
        total += np.asarray(img, dtype=np.float32) / 255.0 * amplitude
        norm += amplitude
        amplitude *= persistence
    total /= norm
    return (total - total.min()) / (total.max() - total.min() + 1e-7)


def make_floor() -> None:
    """Light terrazzo tiles with dark grout; readable shadow receiver."""
    size = 512
    n = fractal_noise(size, size, octaves=5)
    n2 = fractal_noise(size, size, octaves=3)

    base = np.array([0.43, 0.44, 0.45], dtype=np.float32)  # roughly sRGB mid grey
    warm = np.array([0.50, 0.46, 0.40], dtype=np.float32)
    cool = np.array([0.36, 0.40, 0.44], dtype=np.float32)

    img = base[None, None, :] + (warm - base)[None, None, :] * (n[..., None] ** 2) * 0.55
    img += (cool - base)[None, None, :] * ((1.0 - n2[..., None]) ** 2) * 0.25

    # fine aggregate chips (kept sparse so the shadow receiver does not look noisy)
    for _ in range(850):
        x = int(rng.integers(0, size))
        y = int(rng.integers(0, size))
        r = int(rng.integers(1, 3))
        tint = float(rng.choice([0.62, 0.74, 0.86, 0.30]))
        color = np.array([tint, tint * 0.97, tint * 0.92], dtype=np.float32)
        y0, y1 = max(0, y - r), min(size, y + r + 1)
        x0, x1 = max(0, x - r), min(size, x + r + 1)
        img[y0:y1, x0:x1, :] = img[y0:y1, x0:x1, :] * 0.80 + color * 0.20

    # tile grid: 4 x 4 tiles per texture, with dark grout
    tile = size // 4
    for k in range(5):
        p = min(size - 1, k * tile)
        img[max(0, p - 2):min(size, p + 2), :, :] *= 0.42
        img[:, max(0, p - 2):min(size, p + 2), :] *= 0.42

    # soft bevel/lighting at seams
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    seam = np.minimum.reduce([
        np.abs(((xx + tile / 2) % tile) - tile / 2),
        np.abs(((yy + tile / 2) % tile) - tile / 2),
    ])
    glow = np.clip(1.0 - seam / 5.0, 0.0, 1.0)[..., None] * 0.06
    img *= (1.0 - glow)

    # a tiny brass inlay dot in the middle of every tile
    for ty in range(4):
        for tx in range(4):
            cx, cy = tx * tile + tile // 2, ty * tile + tile // 2
            mask = (xx - cx) ** 2 + (yy - cy) ** 2 < 3.5 ** 2
            img[mask] = img[mask] * 0.3 + np.array([0.70, 0.58, 0.32]) * 0.7

    img = np.clip(img, 0.0, 1.0)
    Image.fromarray((img * 255.0 + 0.5).astype(np.uint8), "RGB").filter(ImageFilter.SMOOTH).save(
        os.path.join(OUT, "floor_terrazzo.png"), optimize=True
    )


def font(path: str, size: int) -> ImageFont.FreeTypeFont:
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def make_poster() -> None:
    """Wide title banner hung on the back wall."""
    w, h = 1536, 496
    # teal-to-navy vertical gradient
    yy = np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None]
    top = np.array([0.035, 0.105, 0.145], dtype=np.float32)
    bottom = np.array([0.012, 0.028, 0.050], dtype=np.float32)
    arr = top[None, None, :] * (1.0 - yy[..., None]) + bottom[None, None, :] * yy[..., None]
    arr = np.repeat(arr, w, axis=1)

    # soft radial light on the right
    xx = np.linspace(0.0, 1.0, w, dtype=np.float32)[None, :]
    rng_glow = np.exp(-(((xx - 0.82) / 0.28) ** 2 + ((yy - 0.28) / 0.55) ** 2))
    arr += rng_glow[..., None] * np.array([0.135, 0.072, 0.018])[None, None, :]

    img = Image.fromarray((np.clip(arr, 0, 1) * 255).astype(np.uint8), "RGB")
    draw = ImageDraw.Draw(img, "RGBA")

    # decorative rings / arcs
    gold = (224, 176, 92, 255)
    teal = (83, 203, 210, 255)
    draw.ellipse((1120, -190, 1700, 390), outline=gold, width=3)
    draw.ellipse((1180, -130, 1640, 330), outline=(224, 176, 92, 110), width=1)
    draw.arc((1190, -120, 1660, 350), 200, 330, fill=teal, width=6)
    draw.ellipse((1030, 270, 1102, 342), outline=(255, 255, 255, 150), width=2)
    draw.ellipse((1180, 500, 1700, 880), outline=(255, 255, 255, 40), width=2)

    # left marker
    draw.rectangle((82, 104, 92, 392), fill=(224, 176, 92, 255))
    draw.rectangle((112, 124, 122, 372), fill=(83, 203, 210, 150))

    f_title = font(r"C:\Windows\Fonts\segoeuib.ttf", 108)
    f_cn = font(r"C:\Windows\Fonts\msyhbd.ttc", 46)
    f_small = font(r"C:\Windows\Fonts\segoeui.ttf", 27)
    f_tiny = font(r"C:\Windows\Fonts\segoeui.ttf", 21)

    # title and subtitles
    draw.text((152, 118), "MINI 3D GALLERY", font=f_title, fill=(245, 247, 248, 255))
    draw.text((158, 248), "日常设计 · 光影展厅", font=f_cn, fill=(151, 232, 234, 255))
    draw.line((160, 322, 705, 322), fill=(224, 176, 92, 200), width=2)
    draw.text((160, 344), "L I G H T   ·   S U R F A C E   ·   S H A D O W", font=f_small,
              fill=(210, 224, 228, 225))
    draw.text((160, 408), "COMPUTER GRAPHICS  /  PBL  /  CPU RAY TRACING", font=f_tiny,
              fill=(139, 170, 184, 210))
    draw.text((1310, 420), "01", font=f_small, fill=(224, 176, 92, 210))

    img.save(os.path.join(OUT, "poster_gallery.png"), optimize=True)


def make_canopy() -> None:
    """Warm radial "floating lantern" pattern for the Bezier canopy underside."""
    size = 768
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    u = (xx / (size - 1) - 0.5) * 2.0
    v = (yy / (size - 1) - 0.5) * 2.0
    r = np.sqrt(u * u + v * v)
    theta = np.arctan2(v, u)

    # base: dark teal, with amber rings and radial rays
    base = np.array([0.020, 0.085, 0.105], dtype=np.float32)
    amber = np.array([0.94, 0.55, 0.16], dtype=np.float32)
    cream = np.array([0.98, 0.86, 0.58], dtype=np.float32)
    cyan = np.array([0.10, 0.55, 0.58], dtype=np.float32)

    img = np.empty((size, size, 3), dtype=np.float32)
    img[:] = base

    rings = 0.5 + 0.5 * np.cos(r * math.pi * 13.0)
    rays = 0.5 + 0.5 * np.cos(theta * 16.0 + r * 2.0)
    glow = np.exp(-((r - 0.18) / 0.30) ** 2)

    img += amber[None, None, :] * (rings ** 4)[..., None] * 0.34
    img += cream[None, None, :] * (glow * (0.55 + 0.25 * rays))[..., None]
    img += cyan[None, None, :] * ((rays ** 5) * glow * 0.30)[..., None]

    # concentric "lantern" bands in the outer ring
    band = (np.abs(r - 0.72) < 0.045).astype(np.float32) * 0.65
    img += amber[None, None, :] * band[..., None]
    band2 = (np.abs(r - 0.84) < 0.022).astype(np.float32) * 0.5
    img += cream[None, None, :] * band2[..., None]

    # painterly noise
    noise = fractal_noise(size, size, octaves=4)
    img *= 0.78 + 0.34 * noise[..., None]

    # darken centre slightly so the light below reads as the source
    img *= 0.82 + 0.18 * np.clip(r, 0.0, 1.0)[..., None]

    img = np.clip(img, 0.0, 1.0)
    Image.fromarray((img * 255.0 + 0.5).astype(np.uint8), "RGB").filter(ImageFilter.GaussianBlur(0.6)).save(
        os.path.join(OUT, "canopy_lantern.png"), optimize=True
    )


if __name__ == "__main__":
    make_floor()
    make_poster()
    make_canopy()
    print("textures written to", OUT)
