"""Перешкоди з камери: нейромережа (YOLO, ONNX) + рішення «об'їхати / зупинитися».

ObstacleNet   — модель у фоновому потоці (Pi 4 рахує 3–8 кадрів/с при 320 px, головний цикл не чекає).
AvoidPlanner  — «коридор» перед ровером: перешкода в ньому далеко -> сповільнитися і об'їхати
                у вільний бік (в межах дороги, якщо її видно); близько або обійти ніде -> стоп.

Модель: будь-яка YOLOv8/YOLO11 detect/segment, експортована в ONNX (yolo export format=onnx).
Назви класів беруться з метаданих моделі або з файлу <модель>.txt (по одній на рядок).
"""
import ast
import logging
import math
import os
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

log = logging.getLogger("obstacles")


@dataclass
class Obstacle:
    cls: int
    name: str
    conf: float
    box: tuple                 # (x1, y1, x2, y2) — частки ширини/висоти кадру
    level: str = ""            # "" | far | avoid | block (заповнює AvoidPlanner)
    dist: float = None         # оцінка відстані по землі, м (за нижнім краєм рамки)


@dataclass
class ObstacleFrame:
    items: list = field(default_factory=list)
    t: float = 0.0             # time.monotonic() кадру, на якому рахували
    infer_ms: float = 0.0


def _load_names(path, meta):
    side = os.path.splitext(path)[0] + ".txt"
    if os.path.exists(side):
        with open(side, encoding="utf-8") as f:
            return [ln.strip() for ln in f if ln.strip()]
    raw = (meta or {}).get("names")
    if raw:
        try:
            d = ast.literal_eval(raw)
            return [d[k] for k in sorted(d)] if isinstance(d, dict) else list(d)
        except (ValueError, SyntaxError):
            pass
    return []


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / w, size / h)
    nw, nh = int(round(w * r)), int(round(h * r))
    out = np.full((size, size, 3), 114, np.uint8)
    dx, dy = (size - nw) // 2, (size - nh) // 2
    out[dy:dy + nh, dx:dx + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, dx, dy


def decode_yolo(out, names_n, conf_th, nms_th, r, dx, dy, W, H):
    """Вихід YOLOv8/11: [1, 4+nc(+32 маски), N] -> список (cls, conf, x1, y1, x2, y2) у пікселях кадру."""
    p = out[0]
    if p.shape[0] > p.shape[1]:          # деякі експорти віддають [N, 4+nc]
        p = p.T
    nc = names_n if names_n else p.shape[0] - 4
    scores = p[4:4 + nc]
    cls = scores.argmax(0)
    conf = scores[cls, np.arange(scores.shape[1])]
    keep = conf >= conf_th
    if not keep.any():
        return []
    cx, cy, bw, bh = p[0, keep], p[1, keep], p[2, keep], p[3, keep]
    cls, conf = cls[keep], conf[keep]
    x1 = (cx - bw / 2 - dx) / r
    y1 = (cy - bh / 2 - dy) / r
    boxes = np.stack([x1, y1, bw / r, bh / r], 1)
    idx = cv2.dnn.NMSBoxesBatched(boxes.tolist(), conf.tolist(), cls.tolist(), conf_th, nms_th) \
        if hasattr(cv2.dnn, "NMSBoxesBatched") else cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), conf_th, nms_th)
    res = []
    for i in np.array(idx).reshape(-1):
        x, y, w, h = boxes[i]
        res.append((int(cls[i]), float(conf[i]),
                    max(0.0, x), max(0.0, y), min(float(W), x + w), min(float(H), y + h)))
    return res


class ObstacleNet:
    """Модель у фоновому потоці. submit(frame) — дати кадр; latest — останній результат."""

    def __init__(self, cfg):
        self.c = cfg
        self.error = None
        self.names = []
        self.latest = ObstacleFrame()
        self._frame = None
        self._frame_t = 0.0
        self._cv = threading.Condition()
        self._stop = False
        self.size = int(cfg["input_size"])
        path = cfg["model"]
        if not os.path.isabs(path):
            path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), path)
        self.path = path
        try:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = int(cfg["threads"])
            so.inter_op_num_threads = 1
            self.sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
            inp = self.sess.get_inputs()[0]
            self.inp_name = inp.name
            if isinstance(inp.shape[2], int):
                self.size = inp.shape[2]          # фіксований розмір з моделі
            self.names = _load_names(path, self.sess.get_modelmeta().custom_metadata_map)
            log.info("модель %s: вхід %d, класів %d", os.path.basename(path), self.size, len(self.names))
        except ImportError:
            self.sess = None
            self.error = "немає onnxruntime: .venv/bin/pip install onnxruntime"
        except Exception as e:
            self.sess = None
            self.error = f"не вдалося відкрити модель {os.path.basename(path)}: {e}"
        if self.error:
            log.error(self.error)
            return
        self.th = threading.Thread(target=self._loop, name="obstacles", daemon=True)
        self.th.start()

    @property
    def ok(self):
        return self.sess is not None

    def submit(self, frame, t):
        with self._cv:
            self._frame, self._frame_t = frame, t
            self._cv.notify()

    def stop(self):
        with self._cv:
            self._stop = True
            self._cv.notify()

    def infer(self, frame):
        H, W = frame.shape[:2]
        img, r, dx, dy = letterbox(frame, self.size)
        x = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.inp_name: x})[0]
        dets = decode_yolo(out, len(self.names), float(self.c["conf"]), float(self.c["nms"]), r, dx, dy, W, H)
        items = []
        for k, conf, x1, y1, x2, y2 in dets:
            name = self.names[k] if k < len(self.names) else f"cls{k}"
            items.append(Obstacle(k, name, conf, (x1 / W, y1 / H, x2 / W, y2 / H)))
        return items

    def _loop(self):
        last = 0.0
        while True:
            with self._cv:
                while not self._stop and self._frame is None:
                    self._cv.wait(0.5)
                if self._stop:
                    return
                frame, t = self._frame, self._frame_t
                self._frame = None
            wait = 1.0 / max(0.1, float(self.c["rate_hz"])) - (time.monotonic() - last)
            if wait > 0:
                time.sleep(wait)
            last = time.monotonic()
            try:
                t0 = time.perf_counter()
                items = self.infer(frame)
                self.latest = ObstacleFrame(items, t, (time.perf_counter() - t0) * 1000)
                self.error = None
            except Exception as e:
                self.error = f"помилка моделі: {e}"
                log.exception("модель перешкод")
                time.sleep(1.0)


@dataclass
class Decision:
    state: str = "CLEAR"       # CLEAR | AVOID | PASSING | BLOCK | NO_DATA | OFF
    aim_rad: float = None      # AVOID: кут на точку проїзду (+ вправо) замість курсу на дорогу/ціль
    thrust_k: float = 1.0      # множник газу
    reason: str = ""
    nearest: str = ""
    since: float = 0.0         # коли почався поточний стан
    side: int = 0              # AVOID/PASSING: бік об'їзду (-1 вліво, +1 вправо); у PASSING не повертаємо назад


def near_of_dist(d, c):
    """Відстань по землі, м -> «близькість» p (0 — горизонт, 1 — нижній рядок кадру)."""
    return min(1.0, c["bottom_dist_m"] / max(1e-3, d))


def dist_of_y(y, c):
    """Рядок кадру (частка висоти) -> відстань по землі, м (плоска земля, горизонт obstacles.horizon_frac)."""
    h = c["horizon_frac"]
    p = (y - h) / (1 - h)
    return c["bottom_dist_m"] / p if p > 1e-3 else float("inf")


def corridor_half(p, c):
    """Півширина коридору (частка ширини кадру) на рядку з «близькістю» p (0 — горизонт, 1 — низ кадру)."""
    return max(0.01, 0.5 * c["corridor_width"] * p)


class AvoidPlanner:
    def __init__(self):
        self.state = "CLEAR"
        self.since = time.monotonic()
        self.hits = 0
        self.last_block = -1e9
        self.last_t = -1.0
        self.side = 0              # куди об'їжджаємо: -1 вліво, +1 вправо (тримаємо, щоб не смикатися)
        self.last_avoid = -1e9
        self.items = []
        self.decision = Decision("OFF")

    def reset(self):
        self.__init__()

    def _set(self, state, now):
        if state != self.state:
            self.state, self.since = state, now

    def road_span(self, res, yb):
        """Межі дороги (частки ширини) на висоті yb, якщо детектор її бачить; інакше None."""
        if res is None or not res.ok or res.mask is None:
            return None
        Hm, Wm = res.mask.shape
        H = Hm + res.horizon_y
        row = int(yb * H) - res.horizon_y
        if row < 0 or row >= Hm:
            return None
        xs = np.flatnonzero(res.mask[max(0, row - 2):row + 3].max(0))
        if len(xs) < 3:
            return None
        return xs[0] / Wm, xs[-1] / Wm

    def update(self, of: ObstacleFrame, now, c, res=None, ignore_pt=None, hfov_deg=90.0):
        """of — останній результат моделі; ignore_pt — (x, y) цілі «їзди до точки» (її не обходимо)."""
        if of is None or now - of.t > c["max_age_s"]:
            self.items = []
            self._set("NO_DATA", now)
            if c["no_data_action"] == "stop":
                self.decision = Decision("NO_DATA", None, 0.0, "немає свіжих даних моделі", since=self.since)
            else:
                self.decision = Decision("NO_DATA", None, 1.0, "немає даних моделі (ігнорую)", since=self.since)
            return self.decision

        horizon = c["horizon_frac"]
        p_warn, p_stop = near_of_dist(c["warn_dist_m"], c), near_of_dist(c["stop_dist_m"], c)
        new_result = of.t != self.last_t
        self.last_t = of.t
        allowed = {s.strip().lower() for s in str(c["classes"]).split(",") if s.strip()}
        worst, worst_p = None, -1.0
        beside = False
        items = []
        for o in of.items:
            if allowed and o.name.lower() not in allowed:
                continue
            x1, y1, x2, y2 = o.box
            o = Obstacle(o.cls, o.name, o.conf, o.box, dist=dist_of_y(y2, c))
            items.append(o)
            if ignore_pt is not None and x1 <= ignore_pt[0] <= x2 and y1 <= ignore_pt[1] <= y2:
                o.level = "target"
                continue
            if y2 <= horizon:
                continue
            p = (y2 - horizon) / (1 - horizon)          # 0 — на горизонті, 1 — біля бампера
            hw = corridor_half(p, c)
            hwx = hw * (1.3 if self.state == "AVOID" else 1.0)   # гістерезис: під час об'їзду коридор ширший
            cx = 0.5
            if x2 < cx - hwx or x1 > cx + hwx or p < p_warn:
                o.level = "far"
                # поруч із коридором: якщо зараз повернути до центру дороги — зачепимо
                hr = hw * c["return_zone"]
                if p >= p_warn and not (x2 < cx - hr or x1 > cx + hr):
                    beside = True
                continue
            in_core = not (x2 < cx - hw or x1 > cx + hw)
            # стоп — тільки якщо перешкода в самому коридорі (у зоні гістерезису лише продовжуємо об'їзд)
            o.level = "block" if (p >= p_stop and in_core) else "avoid"
            if p > worst_p:
                worst, worst_p = o, p
        self.items = items

        want, aim, reason = "CLEAR", None, ""
        tan_half = math.tan(math.radians(hfov_deg) / 2)
        if worst is not None:
            x1, y1, x2, y2 = worst.box
            hw = corridor_half(worst_p, c)
            zone_l, zone_r = 0.5 - hw * c["avoid_zone"], 0.5 + hw * c["avoid_zone"]
            span = self.road_span(res, y2) if c["stay_on_road"] else None
            if span is not None:
                zone_l, zone_r = max(zone_l, span[0]), min(zone_r, span[1])
            need = 2 * hw                                 # повна ширина коридору на цьому рядку
            gap_l, gap_r = x1 - zone_l, zone_r - x2
            can_l, can_r = gap_l >= need, gap_r >= need
            if worst.level == "block" or not (can_l or can_r):
                want = "BLOCK"
                reason = f"{worst.name}: {'близько' if worst.level == 'block' else 'немає проїзду'}"
            else:
                if self.side == 0 or not (can_l if self.side < 0 else can_r):
                    self.side = -1 if (can_l and (gap_l >= gap_r or not can_r)) else 1
                # точка проїзду: край перешкоди + півкоридору (з запасом) у вибраний бік
                ax = (x1 - hw * c["pass_margin"]) if self.side < 0 else (x2 + hw * c["pass_margin"])
                aim = math.atan((ax - 0.5) * 2 * tan_half)
                want = "AVOID"
                reason = f"{worst.name}: об'їзд {'вправо' if self.side > 0 else 'вліво'}"

        # підтвердження: стоп/об'їзд тільки якщо перешкоду бачили на confirm_n кадрах моделі підряд
        if new_result:
            self.hits = self.hits + 1 if want != "CLEAR" else 0
        if want == "BLOCK" and self.hits >= c["confirm_n"]:
            self.last_block = now
        if now - self.last_block < c["clear_s"]:
            state = "BLOCK"
            reason = reason or "чекаю, поки шлях звільниться"
        elif want == "AVOID" and (self.hits >= c["confirm_n"] or self.state in ("AVOID", "PASSING")):
            state = "AVOID"
            self.last_avoid = now
        elif self.state in ("AVOID", "PASSING") and beside:
            # перешкода збоку і ще попереду — їдемо паралельно, не повертаємо до центру
            state, aim, reason = "PASSING", None, "проїжджаю повз перешкоду"
            self.last_avoid = now
        elif now - self.last_avoid < c["pass_s"]:
            # перешкода вийшла з коридору (або з кадру збоку) — ще трохи прямо, щоб не зачепити
            state, aim, reason = "PASSING", None, "проїжджаю повз перешкоду"
        else:
            state, aim, self.side = "CLEAR", None, 0
        self._set(state, now)
        name = worst.name if worst else ""
        if state == "BLOCK":
            self.decision = Decision("BLOCK", None, 0.0, reason, name, self.since)
        elif state in ("AVOID", "PASSING"):
            self.decision = Decision(state, aim, c["avoid_slow"], reason, name, self.since, self.side)
        else:
            self.decision = Decision("CLEAR", None, 1.0, "", "", self.since)
        return self.decision


def apply_decision(cmd, d: Decision, c, max_yaw):
    """Змінити команду регулятора за рішенням планувальника (TRACK/LOST -> AVOID/OBSTACLE)."""
    from road_follow.controller import Command
    if cmd.state not in ("TRACK", "LOST"):
        return cmd
    if d.thrust_k <= 0.0:
        return Command(0.0, 0.0, "OBSTACLE")
    if d.state == "AVOID" and d.aim_rad is not None:
        lim = max_yaw * c["avoid_max_yaw_frac"]
        yaw = max(-lim, min(lim, c["k_avoid"] * d.aim_rad))
        return Command(yaw, cmd.thrust * d.thrust_k, "AVOID")
    if d.state == "PASSING":
        # перешкода збоку: далі за дорогою/ціллю, але без повороту в її бік
        yaw = min(cmd.yaw_rate, 0.0) if d.side < 0 else max(cmd.yaw_rate, 0.0)
        return Command(yaw, cmd.thrust * d.thrust_k, "AVOID")
    return cmd


COLORS = {"block": (0, 0, 255), "avoid": (0, 140, 255), "far": (200, 200, 200), "target": (255, 0, 255)}


def draw_obstacles(img, planner: AvoidPlanner, c):
    H, W = img.shape[:2]
    lw = max(1, W // 400)
    fs = 0.4 * lw
    horizon = c["horizon_frac"]
    # горизонт для відстаней (пунктир)
    hy = int(horizon * H)
    for x in range(0, W, 12 * lw):
        cv2.line(img, (x, hy), (x + 6 * lw, hy), (255, 0, 255), 1)
    # коридор (ширина ровера з запасом), від горизонту до низу
    pts = []
    for p in (0.0, 1.0):
        hw = corridor_half(max(p, 0.001), c) * W
        y = (horizon + p * (1 - horizon)) * H
        pts.append(((W / 2 - hw, y), (W / 2 + hw, y)))
    poly = np.array([pts[0][0], pts[1][0], pts[1][1], pts[0][1]], np.int32)
    col = {"BLOCK": (0, 0, 255), "AVOID": (0, 140, 255), "PASSING": (0, 140, 255)}.get(planner.state,
                                                                                    (255, 255, 255))
    cv2.polylines(img, [poly], True, col, lw, cv2.LINE_AA)
    # позначки відстаней на коридорі: стоп (червона), об'їзд (помаранчева), сітка 5/10/20 м (сіра)
    marks = [(d, (110, 110, 110)) for d in (5, 10, 20)] + \
            [(c["warn_dist_m"], (0, 140, 255)), (c["stop_dist_m"], (0, 0, 255))]
    for d, mc in marks:
        p = near_of_dist(d, c)
        if p >= 1.0 or p <= 0.02:
            continue
        y = int((horizon + p * (1 - horizon)) * H)
        hw = int(corridor_half(p, c) * W)
        cv2.line(img, (W // 2 - hw, y), (W // 2 + hw, y), mc, lw, cv2.LINE_AA)
        cv2.putText(img, f"{d:g}m", (W // 2 + hw + 3, y + 4), cv2.FONT_HERSHEY_SIMPLEX, fs, mc, lw, cv2.LINE_AA)
    for o in planner.items:
        x1, y1, x2, y2 = o.box
        cl = COLORS.get(o.level, (160, 160, 160))
        p1, p2 = (int(x1 * W), int(y1 * H)), (int(x2 * W), int(y2 * H))
        cv2.rectangle(img, p1, p2, cl, 2 * lw if o.level in ("block", "avoid") else lw)
        label = o.name if o.name.isascii() else f"cls{o.cls}"     # OpenCV не малює кирилицю
        dist = f" {o.dist:.1f}m" if o.dist is not None and o.dist < 100 else ""
        cv2.putText(img, f"{label}{dist}", (p1[0], max(12, p1[1] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, fs, cl, lw, cv2.LINE_AA)
    return img
