#!/usr/bin/env python3
"""Перевірка обробки тепловізора на синтетичних кадрах трьох форматів."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from road_follow.thermal import ThermalProcessor, colorize

BASE = dict(enabled=True, agc_low_pct=1, agc_high_pct=99, agc_min_span=20, agc_smooth=1.0,
            clahe=True, clahe_clip=2.0, invert=False, denoise=True, palette="inferno")


def scene16(h=192, w=256):
    """«Тепла» дорога (світла смуга) на холодному полі, сирі 16-бітні значення."""
    y, x = np.mgrid[0:h, 0:w]
    raw = 29000 + (np.random.default_rng(0).normal(0, 30, (h, w)))
    road = np.abs(x - w / 2) < (10 + 0.5 * y)
    raw[road] += 600
    return raw.astype(np.uint16), road


ok_all = True
raw, road = scene16()
cases = {}
cases["y16 (uint16 HxW)"] = ("y16", raw, raw.shape[1], raw.shape[0])
cases["y16 (пласкі байти)"] = ("y16", raw.view(np.uint8).reshape(1, -1), raw.shape[1], raw.shape[0])
img = np.zeros((raw.shape[0], raw.shape[1], 2), np.uint8)          # верхня половина TC001 — картинка
th = np.dstack([(raw & 0xFF).astype(np.uint8), (raw >> 8).astype(np.uint8)])
cases["tc001 (256x384 YUYV)"] = ("tc001", np.vstack([img, th]), raw.shape[1], raw.shape[0] * 2)
pal = np.dstack([np.where(road, 200, 60)] * 3).astype(np.uint8)
cases["palette (BGR)"] = ("palette", pal, pal.shape[1], pal.shape[0])
for name, (fmt, frame, w, h) in cases.items():
    tp = ThermalProcessor(dict(BASE, format=fmt))
    out = tp.process(frame, w, h)
    g = out[..., 0].astype(float)
    contrast = g[road].mean() - g[~road].mean()
    c = colorize(out, "inferno")
    ok = out.shape[:2] == road.shape and out.ndim == 3 and contrast > 60 and c.shape == out.shape
    ok_all &= ok
    print(f"{name:22s}: вихід {out.shape}, контраст дорога/поле {contrast:5.1f} -> {'PASS' if ok else 'FAIL'}")
tp = ThermalProcessor(dict(BASE, format="y16", invert=True))
inv = tp.process(raw, 256, 192)[..., 0].astype(float)
ok = inv[road].mean() < inv[~road].mean()
ok_all &= ok
print(f"{'black-hot (інверсія)':22s}: дорога темніша -> {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok_all else 1)
