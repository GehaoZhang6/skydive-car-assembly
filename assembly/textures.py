"""Procedural textures (wood, ESD mat, concrete, PCB), written as PNG once and reused.

Made here so the project needs no downloaded texture packs.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

TEX_DIR = Path(__file__).resolve().parent.parent / "assets" / "textures"


def _noise(h, w, scale, rng, octaves=4):
    """Smooth value noise in [0, 1]."""
    out = np.zeros((h, w))
    amp, total = 1.0, 0.0
    for o in range(octaves):
        s = max(2, int(scale * 2 ** o))
        g = rng.random((s + 1, s + 1))
        img = Image.fromarray((g * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC)
        out += amp * np.asarray(img, float) / 255
        total += amp
        amp *= 0.5
    return out / total


def _streaks(h, w, rows, cols, rng):
    """Noise stretched along x: long grain streaks."""
    g = rng.random((rows, cols))
    return np.asarray(Image.fromarray((g * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC), float) / 255


def wood(path, size=1024, seed=1):
    """Oak worktop: long straight grain along x, four planks."""
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[0:size, 0:size] / size
    warp = _streaks(size, size, 6, 3, rng) * 0.035 + _streaks(size, size, 40, 6, rng) * 0.006
    grain = np.sin((y + warp) * 2 * np.pi * 70) * 0.5 + 0.5
    grain = grain ** 3
    fibres = _streaks(size, size, 300, 12, rng)
    tone = _streaks(size, size, 8, 2, rng)
    plank = (np.floor(y * 4) % 2) * 0.06
    t = 0.35 * grain + 0.35 * fibres + 0.2 * tone + plank
    light = np.array([0.80, 0.66, 0.48])
    dark = np.array([0.62, 0.47, 0.31])
    rgb = light[None, None] * (1 - t[..., None]) + dark[None, None] * t[..., None]
    seam = np.abs(((y * 4 + 0.5) % 1) - 0.5) > 0.4975
    rgb[seam] *= 0.6
    Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(path)


def esd_mat(path, size=512, seed=2):
    rng = np.random.default_rng(seed)
    base = np.array([0.36, 0.45, 0.52])
    n = _noise(size, size, 40, rng, octaves=3) * 0.08 - 0.04
    speck = (rng.random((size, size)) > 0.995) * 0.08
    rgb = base[None, None] + (n + speck)[..., None]
    Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(path)


def concrete(path, size=1024, seed=3):
    rng = np.random.default_rng(seed)
    n = 0.6 * _noise(size, size, 6, rng) + 0.4 * _noise(size, size, 80, rng, octaves=3)
    pores = (rng.random((size, size)) > 0.997).astype(float)
    pores = np.asarray(Image.fromarray((pores * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(3)), float) / 255
    v = 0.52 + (n - 0.5) * 0.16 - pores * 0.12
    rgb = np.stack([v * 0.98, v * 0.98, v * 1.0], -1)
    Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(path)


def pcb(path, w=700, h=540, seed=4, base=(18, 92, 52), silk=(235, 235, 225)):
    """Green board with copper traces, pads and silkscreen boxes (top view, x to the right)."""
    rng = np.random.default_rng(seed)
    img = Image.new("RGB", (w, h), base)
    d = ImageDraw.Draw(img)
    trace = tuple(int(c * 0.75) for c in base)
    for _ in range(140):  # traces: horizontal then vertical segments
        x0, y0 = rng.integers(20, w - 20), rng.integers(20, h - 20)
        x1 = int(np.clip(x0 + rng.integers(-180, 180), 20, w - 20))
        y1 = int(np.clip(y0 + rng.integers(-140, 140), 20, h - 20))
        d.line([(x0, y0), (x1, y0), (x1, y1)], fill=trace, width=int(rng.integers(3, 7)))
    for _ in range(60):   # vias
        x, y = rng.integers(15, w - 15), rng.integers(15, h - 15)
        d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(196, 160, 80))
    for i in range(0, w - 60, 26):  # header pad rows along both long edges
        for yy in (22, h - 22):
            d.rectangle([30 + i - 7, yy - 7, 30 + i + 7, yy + 7], fill=(205, 170, 90))
    for (x0, y0, x1, y1) in [(250, 160, 470, 330), (90, 360, 200, 470), (520, 380, 640, 480)]:
        d.rectangle([x0, y0, x1, y1], outline=silk, width=4)
    for x, y in [(12, 12), (w - 28, 12), (12, h - 28), (w - 28, h - 28)]:  # mounting holes
        d.ellipse([x, y, x + 16, y + 16], fill=(200, 200, 200))
    img.save(path)


def ensure_textures() -> dict:
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    makers = {
        "wood": (wood, "wood_oak.png"),
        "esd": (esd_mat, "esd_mat.png"),
        "concrete": (concrete, "concrete.png"),
        "pcb_green": (pcb, "pcb_green.png"),
        "pcb_blue": (lambda p: pcb(p, w=450, h=200, seed=5, base=(20, 70, 150)), "pcb_blue.png"),
    }
    out = {}
    for key, (fn, name) in makers.items():
        p = TEX_DIR / name
        if not p.exists():
            fn(p)
        out[key] = p
    return out


if __name__ == "__main__":
    for k, v in ensure_textures().items():
        print(k, v)
