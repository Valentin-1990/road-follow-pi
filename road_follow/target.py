"""Слідування до вибраної точки: оператор клікає по відео, Pi «захоплює» ділянку
навколо точки і веде платформу прямо до неї. Працює локально, без зв'язку: зручно для
проїзду під кронами дерев, у тунелях, там, де пропадає Starlink.

Трекер без нейромереж (працює і на тепловізорі):
  * оптичний потік Лукаса-Канаде по особливих точках усередині рамки (з перевіркою
    «туди-назад»), з нього береться зсув і зміна масштабу (наближення);
  * перевірка і запасний варіант: пошук шаблону (нормована кореляція) у вікні навколо
    останнього положення — рятує на малотекстурних сценах і після тряски.
Прибуття: точка опустилася до нижнього краю кадру (arrive_y_frac) або рамка
збільшилась у arrive_scale разів. Втрачено довше lost_timeout_s або вийшов час —
зупинка.
"""
import math
import time

import cv2
import numpy as np

TEMPLATE = 32   # внутрішній розмір шаблону, px
PAD = 80        # поля навколо кадру для порівняння шаблону біля країв, px


class TargetResult:
    """Сумісний з RoadResult інтерфейс для регулятора (ok, confidence, angle_rad, offset)."""
    def __init__(self):
        self.ok = False
        self.confidence = 0.0
        self.angle_rad = 0.0
        self.offset = 0.0


class PointTracker:
    def __init__(self, cfg, det_cfg):
        self.c = cfg          # секція target
        self.d = det_cfg      # секція detector (proc_width, hfov_deg, camera_center_offset_px)
        self.clear()

    # ---------- керування ----------
    def clear(self):
        self.state = "NONE"          # NONE | TRACKING | LOST | REACHED | TIMEOUT
        self.prev = None
        self.pts = None
        self.tmpl = None
        self.x = self.y = self.half = 0.0
        self.half0 = 1.0
        self.conf = 0.0
        self.method = ""
        self.t_start = self.t_lost = None
        self.W = self.H = 0
        self.near_count = 0
        self.vx = self.vy = 0.0
        self.reason = ""

    def _gray(self, frame):
        W = int(self.d["proc_width"])
        H = int(round(frame.shape[0] * W / frame.shape[1]))
        g = cv2.cvtColor(cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        self.gp = cv2.copyMakeBorder(g, PAD, PAD, PAD, PAD, cv2.BORDER_REPLICATE).astype(np.float32)
        return g, W, H

    def set(self, frame, xf, yf):
        g, W, H = self._gray(frame)
        self.clear()
        self.W, self.H = W, H
        self.x, self.y = float(np.clip(xf, 0, 1)) * W, float(np.clip(yf, 0, 1)) * H
        self.half = max(6.0, self.c["box_frac"] * W / 2)
        # мало деталей у рамці — збільшуємо її (до 3 разів), щоб було за що «вчепитися»
        for _ in range(6):
            p = self._patch(g, self.x, self.y, self.half)
            if p is not None and p.std() >= self.c["min_texture"] and len(self._features(g)) >= 8:
                break
            if self.half * 1.25 > 3 * max(6.0, self.c["box_frac"] * W / 2):
                break
            self.half *= 1.25
        self.half0 = self.half
        self.tmpl = self._patch(g, self.x, self.y, self.half)
        if self.tmpl is None:
            self.clear()
            self.reason = "точка занадто близько до краю кадру"
            return False
        self.pts = self._features(g)
        self.prev = g
        self.state = "TRACKING"
        self.conf = 1.0
        self.t_start = time.monotonic()
        return True

    # ---------- допоміжне ----------
    def _box(self, x, y, h):
        return int(round(x - h)), int(round(y - h)), int(round(x + h)), int(round(y + h))

    def _patch(self, g, x, y, h):
        """Шаблон 32x32 з рамки (з полями: рамка може трохи виходити за кадр)."""
        x0, y0, x1, y1 = self._box(x + PAD, y + PAD, h)
        gp = self.gp
        if x0 < 0 or y0 < 0 or x1 > gp.shape[1] or y1 > gp.shape[0] or x1 - x0 < 4:
            return None
        return cv2.resize(gp[y0:y1, x0:x1], (TEMPLATE, TEMPLATE), interpolation=cv2.INTER_AREA)

    def _features(self, g):
        x0, y0, x1, y1 = self._box(self.x, self.y, self.half * 0.7)   # без країв — менше фону
        mask = np.zeros_like(g)
        mask[max(0, y0):max(0, y1), max(0, x0):max(0, x1)] = 255
        p = cv2.goodFeaturesToTrack(g, maxCorners=60, qualityLevel=0.01, minDistance=3, mask=mask, blockSize=5)
        return p if p is not None else np.empty((0, 1, 2), np.float32)

    def _ncc(self, g, x, y, h):
        p = self._patch(g, x, y, h)
        if p is None:
            return -1.0
        a, b = p - p.mean(), self.tmpl - self.tmpl.mean()
        den = math.sqrt(float((a * a).sum() * (b * b).sum())) + 1e-6
        return float((a * b).sum() / den)

    def _flow(self, g):
        if self.pts is None or len(self.pts) < 5:
            return False
        lk = dict(winSize=(21, 21), maxLevel=3,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
        p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev, g, self.pts, None, **lk)
        if p1 is None:
            return False
        p0r, st2, _ = cv2.calcOpticalFlowPyrLK(g, self.prev, p1, None, **lk)
        fb = np.linalg.norm((self.pts - p0r).reshape(-1, 2), axis=1)
        good = (st.ravel() == 1) & (st2.ravel() == 1) & (fb < 1.0)
        if good.sum() < max(5, 0.3 * len(self.pts)):
            return False
        a, b = self.pts.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]
        ca, cb = np.median(a, axis=0), np.median(b, axis=0)
        # масштаб: медіана відношень попарних відстаней (стійко до шуму)
        n = len(a)
        i, j = np.triu_indices(n, 1)
        if len(i) > 400:
            sel = np.random.default_rng(0).choice(len(i), 400, replace=False)
            i, j = i[sel], j[sel]
        da = np.linalg.norm(a[i] - a[j], axis=1)
        db = np.linalg.norm(b[i] - b[j], axis=1)
        ok = da > max(6.0, 0.6 * self.half)     # тільки далекі пари: менше шуму і зміщення
        scale = float(np.median(db[ok] / da[ok])) if ok.sum() >= 6 else 1.0
        scale = float(np.clip(scale, 0.85, 1.2))
        # центр рамки рухається разом з точками І розширюється відносно їхнього центру
        self.x = float(cb[0] + scale * (self.x - ca[0]))
        self.y = float(cb[1] + scale * (self.y - ca[1]))
        self.half *= scale
        self.pts = b.reshape(-1, 1, 2).astype(np.float32)
        return True

    def _match(self, g, cx, cy, h, r):
        """Найкращий збіг шаблону розміру 2h у вікні радіуса r навколо (cx, cy)."""
        size = int(round(2 * h))
        gp = self.gp
        x0, y0 = int(max(0, cx + PAD - h - r)), int(max(0, cy + PAD - h - r))
        x1, y1 = int(min(gp.shape[1], cx + PAD + h + r + 1)), int(min(gp.shape[0], cy + PAD + h + r + 1))
        if size < 6 or x1 - x0 <= size or y1 - y0 <= size:
            return -1.0, cx, cy
        t = cv2.resize(self.tmpl, (size, size))
        res = cv2.matchTemplate(gp[y0:y1, x0:x1], t, cv2.TM_CCOEFF_NORMED)
        _, mx, _, loc = cv2.minMaxLoc(res)
        return float(mx), x0 + loc[0] + size / 2 - PAD, y0 + loc[1] + size / 2 - PAD

    def _refine(self, g):
        """Уточнення центру шаблоном у малому вікні — гасить накопичене зміщення.
        Масштаб тут не чіпаємо: на малотекстурних сценах шаблон «стискається»."""
        m, nx, ny = self._match(g, self.x, self.y, self.half, int(0.35 * self.half + 3))
        if m <= self.c["verify_thresh"]:
            return
        dx, dy = nx - self.x, ny - self.y
        self.x, self.y = nx, ny
        if self.pts is not None and len(self.pts):
            self.pts = self.pts + np.float32([dx, dy])
        # м'яка корекція масштабу: тільки якщо інший масштаб помітно краще збігається
        if self.tmpl.std() >= self.c["min_texture"]:
            for k in (0.95, 1.05):
                mk, _, _ = self._match(g, self.x, self.y, self.half * k, 2)
                if mk > m + 0.03:
                    self.half *= 1 + (k - 1) * 0.3
                    break

    def _lost_radius(self, h):
        """Після втрати радіус пошуку росте з часом: ціль не «телепортується»."""
        lost_for = time.monotonic() - self.t_lost if self.t_lost else 0.0
        return min(3 * h + 20, 0.8 * h + 8 + self.c["reacquire_growth_px"] * lost_for)

    def _search(self, g, thresh, wide):
        """Пошук цілі у великому вікні (кілька масштабів), з перевагою ближчим до
        очікуваного місця збігам — щоб не «перескочити» на схожий об'єкт."""
        best = (-1.0, 0, 0, 0)
        for k in (0.9, 1.0, 1.1):
            h = self.half * k
            r = int(self._lost_radius(h)) if wide else int(0.8 * h + 6)
            size = int(round(2 * h))
            gp = self.gp
            x0, y0 = int(max(0, self.x + PAD - h - r)), int(max(0, self.y + PAD - h - r))
            x1, y1 = int(min(gp.shape[1], self.x + PAD + h + r + 1)), int(min(gp.shape[0], self.y + PAD + h + r + 1))
            if size < 6 or x1 - x0 <= size or y1 - y0 <= size:
                continue
            res = cv2.matchTemplate(gp[y0:y1, x0:x1], cv2.resize(self.tmpl, (size, size)), cv2.TM_CCOEFF_NORMED)
            yy, xx = np.mgrid[0:res.shape[0], 0:res.shape[1]]
            cxs, cys = x0 + xx + size / 2 - PAD, y0 + yy + size / 2 - PAD
            dist = np.hypot(cxs - self.x, cys - self.y) / max(1.0, r)
            score = res - 0.15 * dist            # штраф за віддаленість
            iy, ix = np.unravel_index(int(np.argmax(score)), score.shape)
            if res[iy, ix] > best[0]:
                best = (float(res[iy, ix]), float(cxs[iy, ix]), float(cys[iy, ix]), h)
        m, nx, ny, nh = best
        if m >= thresh:
            self.x, self.y, self.half = nx, ny, nh
            return m
        return -1.0

    # ---------- кожен кадр ----------
    def update(self, frame):
        res = TargetResult()
        if self.state not in ("TRACKING", "LOST"):
            return res
        c = self.c
        now = time.monotonic()
        g, W, H = self._gray(frame)
        if (W, H) != (self.W, self.H):          # змінився розмір кадру — масштабуємо
            k = W / max(1, self.W)
            self.x, self.y, self.half, self.half0 = self.x * k, self.y * k, self.half * k, self.half0 * k
            self.W, self.H, self.prev, self.pts = W, H, None, None

        x_prev, y_prev = self.x, self.y
        if self.state == "LOST":          # прогноз: ціль рухається як рухалась до втрати
            self.x += self.vx
            self.y += self.vy
            self.vx *= 0.9
            self.vy *= 0.9
        # під час втрати не рухаємо оцінку потоком (точки могли «прилипнути» до перешкоди)
        moved = self.state == "TRACKING" and self.prev is not None and self._flow(g)
        if moved:
            self._refine(g)
        ncc = self._ncc(g, self.x, self.y, self.half) if moved else -1.0
        self.method = "потік"
        if ncc < c["verify_thresh"]:
            # видима ціль — шукаємо тільки поруч; після втрати — широко, але з вищим порогом
            if self.state == "TRACKING":
                m = self._search(g, c["match_thresh"], wide=False)
            else:
                m = self._search(g, c["reacquire_thresh"], wide=True)
            if m > 0:
                ncc, self.method = m, "шаблон"
                self.pts = None
        self.prev = g
        inside = -0.1 * W <= self.x < 1.1 * W and -0.1 * H <= self.y < 1.15 * H

        if ncc >= c["verify_thresh"] and inside:
            if self.state == "TRACKING":   # швидкість цілі в кадрі — для прогнозу при втраті
                self.vx = 0.7 * self.vx + 0.3 * (self.x - x_prev)
                self.vy = 0.7 * self.vy + 0.3 * (self.y - y_prev)
            self.state, self.t_lost = "TRACKING", None
            self.conf = float(np.clip(ncc, 0, 1))
            if self.pts is None or len(self.pts) < 12:
                self.pts = self._features(g)
            if ncc > 0.75:   # повільне оновлення шаблону (зміна ракурсу при наближенні)
                p = self._patch(g, self.x, self.y, self.half)
                if p is not None:
                    a = c["template_update"]
                    self.tmpl = (1 - a) * self.tmpl + a * p
        else:
            self.conf = 0.0
            self.t_lost = self.t_lost or now
            self.state = "LOST"
            if now - self.t_lost > c["lost_timeout_s"]:
                self.state, self.reason = "LOST", "ціль втрачено"
                return self._finish(res, "LOST")
            return res

        # прибуття / час
        near = (self.y / H >= c["arrive_y_frac"] or self.half / self.half0 >= c["arrive_scale"]
                or self.y + self.half >= H * 1.05)      # ціль заповнила низ кадру — під'їхали
        # прибуття — тільки якщо впевнено бачимо ціль кілька кадрів поспіль
        self.near_count = self.near_count + 1 if (near and self.conf >= 0.6) else 0
        if self.near_count >= 3:
            return self._finish(res, "REACHED")
        if now - self.t_start > c["max_time_s"]:
            return self._finish(res, "TIMEOUT")

        cam_cx = W / 2 + self.d["camera_center_offset_px"]
        fx = (W / 2) / math.tan(math.radians(self.d["hfov_deg"] / 2))
        res.ok = True
        res.confidence = self.conf
        res.angle_rad = math.atan2(self.x - cam_cx, fx)
        return res

    def _finish(self, res, state):
        self.state = state
        self.reason = {"REACHED": "ціль досягнута", "TIMEOUT": "вийшов час", "LOST": "ціль втрачено"}[state]
        self.pts = None
        return res

    @property
    def finished(self):
        return self.state in ("REACHED", "TIMEOUT") or (self.state == "LOST" and self.reason == "ціль втрачено")

    def progress(self):
        """0..1 — наскільки близько (для зменшення швидкості перед ціллю)."""
        if self.H == 0:
            return 0.0
        py = (self.y / self.H - 0.5) / max(0.05, self.c["arrive_y_frac"] - 0.5)
        ps = (self.half / self.half0 - 1) / max(0.1, self.c["arrive_scale"] - 1)
        return float(np.clip(max(py, ps), 0, 1))

    def info(self):
        if self.state == "NONE":
            return None
        return {"state": self.state, "reason": self.reason, "method": self.method,
                "conf": round(self.conf, 2), "x": round(self.x / max(1, self.W), 3),
                "y": round(self.y / max(1, self.H), 3), "box": round(2 * self.half / max(1, self.W), 3),
                "scale": round(self.half / self.half0, 2), "progress": round(self.progress(), 2),
                "elapsed": round(time.monotonic() - self.t_start, 1) if self.t_start else 0}

    def draw(self, img, k):
        """Рамка цілі на зображенні; k — масштаб від proc до img."""
        if self.state == "NONE":
            return
        col = {"TRACKING": (255, 0, 255), "LOST": (0, 165, 255), "REACHED": (0, 255, 0)}.get(self.state, (128, 128, 128))
        x, y, h = self.x * k, self.y * k, self.half * k
        cv2.rectangle(img, (int(x - h), int(y - h)), (int(x + h), int(y + h)), col, 2)
        cv2.drawMarker(img, (int(x), int(y)), col, cv2.MARKER_CROSS, int(h), 1)
        Hh, Ww = img.shape[:2]
        cv2.line(img, (Ww // 2, Hh - 1), (int(x), int(y)), col, 1, cv2.LINE_AA)
