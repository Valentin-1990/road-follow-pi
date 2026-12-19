#!/usr/bin/env python3
"""Перевірка трекера цілі: імітація під'їзду до точки (наближення, зсув, тряска, шум).
Також — у «тепловізійному» вигляді (сіре, мало текстури). Запуск: python3 tools/target_test.py"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from road_follow.target import PointTracker

TCFG = dict(box_frac=0.08, min_texture=6, match_thresh=0.6, reacquire_thresh=0.75, reacquire_growth_px=40, verify_thresh=0.45, template_update=0.05,
            lost_timeout_s=99, max_time_s=999, arrive_y_frac=0.9, arrive_scale=4.0)
DCFG = dict(proc_width=320, hfov_deg=90, camera_center_offset_px=0)


def scene(thermal, seed=1):
    rng = np.random.default_rng(seed)
    S = 2000
    img = np.zeros((S, S, 3), np.uint8)
    if thermal:
        img[:] = 90
        img = cv2.GaussianBlur((img + rng.normal(0, 6, img.shape)).clip(0, 255).astype(np.uint8), (0, 0), 6)
        for _ in range(120):   # «теплі» плями: дерева, каміння
            c = tuple(int(v) for v in rng.integers(0, S, 2))
            cv2.circle(img, c, int(rng.integers(10, 60)), [int(rng.integers(110, 200))] * 3, -1)
        img = cv2.GaussianBlur(img, (0, 0), 4)
    else:
        img[:] = (60, 110, 70)
        img = (img + rng.normal(0, 25, img.shape)).clip(0, 255).astype(np.uint8)
        for _ in range(400):
            c = tuple(int(v) for v in rng.integers(0, S, 2))
            cv2.circle(img, c, int(rng.integers(5, 40)), tuple(int(v) for v in rng.integers(0, 255, 3)), -1)
    # ціль — помітний об'єкт (дерево / кущ / вхід у тунель), як і вибирав би оператор
    if thermal:
        cv2.circle(img, (1000, 900), 22, (185, 185, 185), -1)
        cv2.circle(img, (985, 890), 7, (230, 230, 230), -1)
        img[880:920, 1010:1016] = 150
        img = cv2.GaussianBlur(img, (0, 0), 1.5)
    else:
        cv2.rectangle(img, (985, 880), (1015, 920), (40, 60, 90), -1)
        cv2.circle(img, (1000, 875), 18, (30, 90, 40), -1)
    return img


def run(thermal, hard=False):
    sc = scene(thermal)
    tr = PointTracker(TCFG, DCFG)
    tx, ty = 1000.0, 900.0                # ціль у координатах сцени
    errs, reached_at = [], None
    rng = np.random.default_rng(5)
    for i in range(160):
        z = 1.0 + i * 0.02                 # наближення
        view_w = 1200 / z
        # камера дивиться трохи вище цілі; чим ближче — тим нижче ціль у кадрі
        cy_scene = ty - view_w * 0.5625 * (0.10 + 0.0025 * i)
        sh = 3 if hard else 1
        cx_scene = tx - 60 * math.sin(i / 25) / z + rng.normal(0, 3 * sh)     # платформа виляє
        cy_scene += rng.normal(0, 4 * sh)                                      # тряска
        M = np.float32([[640 / view_w, 0, 320 - cx_scene * 640 / view_w],
                        [0, 640 / view_w, 180 - cy_scene * 640 / view_w]])
        frame = cv2.warpAffine(sc, M, (640, 360))
        frame = (frame + rng.normal(0, 4, frame.shape)).clip(0, 255).astype(np.uint8)
        gx, gy = M @ np.array([tx, ty, 1.0])
        if hard and 30 <= i < 34:   # гілка перекрила ціль на 4 кадри
            cv2.rectangle(frame, (int(gx) - 40, 0), (int(gx) + 40, 360), (20, 40, 20), -1)
        if i == 0:
            tr.set(frame, gx / 640, gy / 360)
            continue
        tr.update(frame)
        if tr.state == "REACHED":
            reached_at = i
            break
        if tr.state == "TRACKING" and not (hard and 30 <= i < 34):
            errs.append(math.hypot(tr.x / 320 * 640 - gx, tr.y / 180 * 360 - gy))
    e = np.array(errs)
    name = ("тепловізор" if thermal else "денна") + (" +тряска+перекриття" if hard else "")
    ok = reached_at is not None and len(e) and np.percentile(e, 95) < 25
    print(f"{name:32s}: кадрів {len(e)}, похибка середня {e.mean():.1f}px, 95% {np.percentile(e, 95):.1f}px, "
          f"max {e.max():.1f}px, прибуття на кадрі {reached_at} -> {'PASS' if ok else 'FAIL'}")
    return ok


if __name__ == "__main__":
    ok = run(False) & run(True) & run(False, hard=True) & run(True, hard=True)
    sys.exit(0 if ok else 1)
