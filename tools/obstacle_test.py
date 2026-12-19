#!/usr/bin/env python3
"""Перевірка об'їзду/зупинки в симуляції (без моделі: детекції генеруються з геометрії камери).

Ровер їде по смузі (простий регулятор тримає центр), перешкода стоїть попереду.
Камера: горизонт на horizon_frac, нижній рядок кадру = d0 м перед ровером, FOV 90°.
Модель «бачить» перешкоду з частотою rate_hz і затримкою; планувальник додає поворот або стоп.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import yaml

from road_follow.controller import Command
from road_follow.obstacles import AvoidPlanner, Obstacle, ObstacleFrame, apply_decision

ROOT = os.path.join(os.path.dirname(__file__), "..")
CFG = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
OC, HOR = CFG["obstacles"], CFG["detector"]["horizon_frac"]
D0, TAN, HC = 1.5, math.tan(math.radians(45)), 0.8          # м до нижнього рядка, tan(FOV/2), висота камери
ROVER_W, ROVER_L, VMAX, DECEL = 1.0, 1.2, 2.0, 2.0
MAX_YAW, CRUISE = 0.8, 0.6


def project(ob, rx, ry, rh):
    """Перешкода (x, y, ширина, висота) у світі -> рамка в кадрі (частки) або None."""
    ox, oy, w, h = ob
    dx, dy = ox - rx, oy - ry
    d = dx * math.cos(rh) + dy * math.sin(rh) - w / 2       # передня грань
    lat = -dx * math.sin(rh) + dy * math.cos(rh)            # + = вправо
    if d < 0.3:
        return None
    gy = HOR + (1 - HOR) * D0 / d
    x1 = 0.5 + (lat - w / 2) / (d * 2 * TAN)
    x2 = 0.5 + (lat + w / 2) / (d * 2 * TAN)
    y1 = HOR + (1 - HOR) * D0 / d * (1 - h / HC)
    if x2 < 0 or x1 > 1 or y1 > 1:
        return None
    return (max(0.0, x1), max(0.0, y1), min(1.0, x2), min(1.0, gy))


def clearance(ob, rx, ry, rh):
    """Відстань від краю перешкоди до прямокутника ровера (<0 — зіткнення)."""
    ox, oy, w, _ = ob
    dx, dy = ox - rx, oy - ry
    f = dx * math.cos(rh) + dy * math.sin(rh)
    s = -dx * math.sin(rh) + dy * math.cos(rh)
    qx = max(abs(f) - ROVER_L / 2, 0)
    qy = max(abs(s) - ROVER_W / 2, 0)
    return math.hypot(qx, qy) - w / 2


def run(name, obstacles, oc_over=None, dead_model=False, target_on=None, t_end=30.0, name_cls="person"):
    oc = dict(OC, **(oc_over or {}))
    pl = AvoidPlanner()
    rx = ry = rh = 0.0
    v, t, dt = 0.0, 0.0, 0.1
    latest = None
    next_model = 0.0
    states, min_clear, stopped_at = set(), 1e9, None
    while t < t_end:
        if not dead_model and t >= next_model:           # модель: 1/rate_hz, затримка 0.15 с
            next_model = t + 1.0 / oc["rate_hz"]
            items = []
            for ob in obstacles:
                b = project(ob, rx, ry, rh)
                if b:
                    items.append(Obstacle(0, name_cls, 0.8, b))
            latest = ObstacleFrame(items, t - 0.15, 50)
        tgt = None
        if target_on is not None:
            b = project(target_on, rx, ry, rh)
            tgt = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2) if b else None
        d = pl.update(latest, t, oc, HOR, None, tgt, 90.0)
        states.add(d.state)
        # базовий регулятор: тримати центр смуги (як дорога), далі — та сама apply_decision, що й у main.py
        base = Command(max(-MAX_YAW, min(MAX_YAW, -0.5 * ry - 1.2 * rh)), CRUISE, "TRACK")
        cmd = apply_decision(base, d, oc, MAX_YAW)
        yaw, thr = cmd.yaw_rate, cmd.thrust
        v_cmd = thr * VMAX
        v = min(v_cmd, v + 2.0 * dt) if v_cmd > v else max(v_cmd, v - DECEL * dt)
        rh += yaw * dt
        rx += v * math.cos(rh) * dt
        ry += v * math.sin(rh) * dt
        for ob in obstacles:
            min_clear = min(min_clear, clearance(ob, rx, ry, rh))
        if v < 0.01 and thr == 0 and stopped_at is None and t > 1:
            stopped_at = t
        t += dt
    return dict(name=name, x=rx, y=ry, min_clear=min_clear, states=states, stopped=stopped_at)


def main():
    ok_all = True

    def check(r, cond, note):
        nonlocal ok_all
        ok_all &= cond
        st = ",".join(sorted(r["states"]))
        print(f"{r['name']:34s}: проїхав {r['x']:5.1f} м, бічний {r['y']:+.2f} м, мін. зазор "
              f"{r['min_clear']:+.2f} м, стани [{st}] -> {'PASS' if cond else 'FAIL'}  ({note})")

    r = run("людина 0.3 м правіше, 12 м", [(12, 0.3, 0.5, 1.7)])
    check(r, r["min_clear"] > 0.2 and r["x"] > 14 and "AVOID" in r["states"], "об'їхав і поїхав далі")
    r = run("людина по центру, 12 м", [(12, 0.0, 0.5, 1.7)])
    check(r, r["min_clear"] > 0.2 and r["x"] > 14, "об'їхав")
    r = run("авто 2 м по центру, 15 м", [(15, 0.0, 2.0, 1.5)], name_cls="car")
    check(r, r["min_clear"] > 0.2 and r["x"] > 17, "об'їхав")
    r = run("збоку, не на шляху (2.5 м лівіше)", [(10, -2.5, 0.5, 1.7)])
    check(r, r["min_clear"] > 1.0 and "AVOID" not in r["states"] and "BLOCK" not in r["states"], "не реагує")
    r = run("стіна 8 м поперек дороги, 12 м", [(12, 0.0, 8.0, 1.0)], {"on_block": "wait"})
    check(r, r["min_clear"] > 0.3 and r["stopped"] is not None, "зупинився перед нею")
    r = run("модель не працює (no_data=stop)", [], dead_model=True)
    check(r, r["x"] < 0.5 and "NO_DATA" in r["states"], "не поїхав")
    r = run("ціль сама є людиною (їзда до точки)", [(12, 0.0, 0.5, 1.7)], target_on=(12, 0.0, 0.5, 1.7), t_end=5)
    check(r, "BLOCK" not in r["states"] and "AVOID" not in r["states"], "ціль не вважається перешкодою")

    # мерехтіння: перешкода тільки на одному результаті моделі -> без реакції
    pl = AvoidPlanner()
    box = Obstacle(0, "person", 0.8, (0.45, 0.6, 0.55, 0.95))
    d1 = pl.update(ObstacleFrame([box], 0.0), 0.05, OC, HOR)
    d2 = pl.update(ObstacleFrame([], 0.2), 0.25, OC, HOR)
    ok = d1.state == "CLEAR" and d2.state == "CLEAR"
    ok_all &= ok
    print(f"{'одиночна хибна детекція':34s}: {d1.state}, {d2.state} -> {'PASS' if ok else 'FAIL'}")
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
