#!/usr/bin/env python3
"""Перевірка детектора на синтетичних кадрах: ґрунтова дорога серед трави,
що повертає вліво/вправо, з тінями. Запуск: python3 tools/synthetic_test.py"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import yaml
from road_follow.detector import RoadDetector, draw_overlay


def make_frame(curve, shift, W=640, H=360, seed=0):
    rng = np.random.default_rng(seed)
    img = np.zeros((H, W, 3), np.uint8)
    hy = int(H * 0.40)
    img[:hy] = (230, 200, 170)                                   # небо
    grass = rng.normal(0, 28, (H, W, 3)) + (40, 120, 60)          # трава: текстурна
    img[hy:] = np.clip(grass[hy:], 0, 255)
    dirt = np.clip(rng.normal(0, 8, (H, W, 3)) + (95, 130, 160), 0, 255)  # ґрунт: гладкий
    ys = np.arange(hy, H)
    t = (ys - hy) / (H - hy)                                      # 0 горизонт .. 1 низ
    center = W / 2 + shift * W * t + curve * W * (1 - t) ** 2
    half = 20 + 230 * t
    xx = np.arange(W)[None, :]
    road = np.abs(xx - center[:, None]) < half[:, None]
    sub = img[hy:]
    sub[road] = dirt[hy:][road]
    # тінь дерева поперек дороги
    shadow = np.zeros((H, W), np.uint8)
    cv2.ellipse(shadow, (int(W * 0.45), int(H * 0.72)), (110, 18), 10, 0, 360, 255, -1)
    img[shadow > 0] = (img[shadow > 0] * 0.6).astype(np.uint8)
    return cv2.GaussianBlur(img, (3, 3), 0)


def main():
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), "..", "config.yaml")))
    out = os.path.join(os.path.dirname(__file__), "..", "test_out")
    os.makedirs(out, exist_ok=True)
    cases = [("straight", 0.0, 0.0, 0), ("curve_right", 0.35, 0.0, 1),
             ("curve_left", -0.35, 0.0, -1), ("drift_right", 0.0, -0.12, -1)]
    fails = 0
    for name, curve, shift, expect in cases:
        det = RoadDetector(cfg["detector"])
        for i in range(10):                      # кілька кадрів для адаптації моделі
            r = det.process(make_frame(curve, shift, seed=i))
        ang = math.degrees(r.angle_rad)
        sign = 0 if abs(ang) < 3 else int(math.copysign(1, ang))
        if name == "drift_right":                # дорога зміщена вліво -> offset < 0
            sign = -1 if r.offset < -0.1 else 0
        ok = r.ok and sign == expect and r.confidence > 0.5
        fails += not ok
        print(f"{name:12s} ok={r.ok} conf={r.confidence:.2f} angle={ang:+6.1f}° "
              f"offset={r.offset:+.2f} -> {'PASS' if ok else 'FAIL'}")
        cv2.imwrite(os.path.join(out, f"{name}.jpg"), draw_overlay(make_frame(curve, shift), r))
    print("результати збережено в test_out/")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
