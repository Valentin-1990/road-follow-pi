"""Детектор ґрунтової/асфальтової дороги без розмітки.

Ідея (класичний CV, без нейромережі, швидко на Pi 4):
 1. Беремо зразок пікселів прямо перед платформою (вважаємо, що стоїмо на дорозі).
 2. Будуємо адаптивну статистичну модель дороги (середнє + коваріація) у просторі
    ознак: Lab-колір (з малою вагою яскравості — стійкість до тіней) + локальна текстура.
 3. Кожен піксель класифікуємо відстанню Махаланобіса до моделі -> маска дороги.
 4. Скануємо рядки знизу вгору, відстежуючи суцільну ділянку дороги -> середини.
 5. Апроксимуємо центральну лінію поліномом, беремо точку прицілювання (lookahead)
    -> кут на неї (через FOV камери) та нормований бічний зсув.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


@dataclass
class RoadResult:
    ok: bool = False
    confidence: float = 0.0
    angle_rad: float = 0.0      # кут на точку прицілювання, + = дорога правіше
    offset: float = 0.0         # бічний зсув центру дороги біля машини, -1..1, + = дорога правіше
    width_px: float = 0.0
    centers: list = field(default_factory=list)   # [(x, y)] у координатах proc-кадру
    poly: np.ndarray = None
    target: tuple = None
    mask: np.ndarray = None
    seed_rect: tuple = None
    horizon_y: int = 0
    scale: float = 1.0


class RoadDetector:
    def __init__(self, cfg: dict):
        self.c = cfg
        self.mean = None
        self.icov = None
        self.cov = None
        self.seed_cx_frac = 0.5          # зразок їде за дорогою, якщо платформа зміщена
        self.s_angle = None
        self.s_offset = None

    # ---------- ознаки ----------
    def _features(self, bgr):
        """Ознаки, стійкі до тіней: тінь ~ множить RGB на константу, тому
        нормована хроматичність r/(r+g+b), g/(r+g+b) і відносна текстура
        (std/mean) майже не змінюються. Для яскравості L задається великий
        мінімальний допуск (l_std_floor), щоб тінь не "вирізала" дорогу."""
        f32 = bgr.astype(np.float32)
        s = f32.sum(2) + 1.0
        g_n = f32[..., 1] / s * 255 * 3
        r_n = f32[..., 2] / s * 255 * 3
        L = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
        mu = cv2.blur(L, (7, 7))
        mu2 = cv2.blur(L * L, (7, 7))
        tex = np.sqrt(np.maximum(mu2 - mu * mu, 0)) / (mu + 8.0) * 255
        f = np.dstack([L, g_n, r_n, tex])
        return cv2.GaussianBlur(f, (5, 5), 0)

    def _update_model(self, samples, mask_ok_frac):
        if samples.shape[0] < 50:
            return
        if self.mean is not None:
            # відкидаємо викиди (камінь, калюжа у зразку)
            d = samples - self.mean
            m = np.einsum("ij,jk,ik->i", d, self.icov, d)
            keep = m < self.c["mahal_thresh"] * 1.5
            if keep.sum() > 50:
                samples = samples[keep]
        mean = samples.mean(0)
        # мінімальні допуски (std) ознак [L, g_n, r_n, текстура]; читаються щоразу — міняються з веб
        c = self.c
        floor = np.array([c["l_std_floor"], c["chroma_std_floor"], c["chroma_std_floor"],
                          c["texture_std_floor"]], np.float32)
        cov = np.cov(samples, rowvar=False) + np.diag(floor ** 2)
        if self.mean is None:
            self.mean, self.cov = mean, cov
        else:
            # чим впевненіші, тим швидше адаптуємось (тінь/зміна покриття)
            a = self.c["model_alpha"] * (0.3 + mask_ok_frac)
            self.mean = (1 - a) * self.mean + a * mean
            self.cov = (1 - a) * self.cov + a * cov
        self.icov = np.linalg.inv(self.cov)

    def reset(self):
        self.mean = self.icov = self.cov = None
        self.seed_cx_frac = 0.5
        self.s_angle = self.s_offset = None

    # ---------- основне ----------
    def process(self, frame) -> RoadResult:
        c = self.c
        H0, W0 = frame.shape[:2]
        scale = c["proc_width"] / W0
        img = cv2.resize(frame, (c["proc_width"], int(round(H0 * scale))), interpolation=cv2.INTER_AREA)
        H, W = img.shape[:2]
        hy = int(H * c["horizon_frac"])
        roi = img[hy:]
        rh = roi.shape[0]
        res = RoadResult(horizon_y=hy, scale=scale)

        feats = self._features(roi)
        F = feats.reshape(-1, feats.shape[2])

        # зразок дороги перед машиною
        sw = int(W * c["seed_width_frac"])
        sh = max(4, int(H * c["seed_height_frac"]))
        sx = int(np.clip(self.seed_cx_frac * W - sw / 2, 0, W - sw))
        sy = rh - sh
        res.seed_rect = (sx, sy + hy, sw, sh)
        seed = feats[sy:rh, sx:sx + sw].reshape(-1, feats.shape[2])

        if self.mean is None:
            self._update_model(seed, 1.0)
        if self.mean is None:          # кадр замалий для зразка
            return res

        d = F - self.mean
        m = np.einsum("ij,jk,ik->i", d, self.icov, d).reshape(rh, W)
        mask = (m < c["mahal_thresh"]).astype(np.uint8)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
        # вертикальне закриття: заліковує тонкі поперечні "тріщини" (межі тіней, колії)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (1, 9)))

        # лишаємо тільки компоненту, що перетинається зі зразком
        n, lbl, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
        if n > 1:
            seed_lbl = lbl[sy:rh, sx:sx + sw].ravel()
            seed_lbl = seed_lbl[seed_lbl > 0]
            if seed_lbl.size:
                best = np.bincount(seed_lbl).argmax()
                mask = (lbl == best).astype(np.uint8)
            else:
                mask[:] = 0
        res.mask = mask

        # сканування рядків знизу вгору
        ys = np.linspace(rh - 2, 2, c["rows"]).astype(int)
        ref = self.seed_cx_frac * W
        min_w = c["min_road_width_frac"] * W
        pts, widths, wts = [], [], []
        misses = 0
        pl = pr = py = 0
        for i, y in enumerate(ys):
            prev_w = widths[-1] if widths else W * c["seed_width_frac"] * 2
            run = self._run_at(mask[y], ref, prev_w)
            # центр не може різко стрибнути між сусідніми рядками
            if run is not None and pts and abs(0.5 * (run[0] + run[1]) - ref) > 0.35 * prev_w + 3:
                run = None
            # на далеких рядках дорога вужча через перспективу
            if run is not None and (run[1] - run[0] + 1) < min_w * (y / rh + 0.15):
                run = None
            if run is None:
                if pts:
                    misses += 1
                    if misses > 3:
                        break   # дорога закінчилась/перекрита — далі не дивимось
                continue
            misses = 0
            l, r = run
            if widths:
                # між сусідніми рядками краї рухаються плавно. Якщо один край
                # стрибнув (з'їзд, поле, тінь, калюжа), а інший стабільний —
                # відновлюємо стрибнулий край від стабільного. Ширина звужується
                # за перспективою: w ~ (y + k), k — відстань ROI від точки сходу.
                k_vp = c["vanish_k"] * rh
                pw = widths[-1] * (y + k_vp) / (py + k_vp)
                pc = 0.5 * (pl + pr)
                el, er = pc - pw / 2, pc + pw / 2
                tol = 0.08 * pw + 4
                jl, jr = abs(l - el) > tol, abs(r - er) > tol
                if jl and not jr:
                    l = r - pw + 1
                elif jr and not jl:
                    r = l + pw - 1
                elif jl and jr:
                    misses += 1
                    continue
            pl, pr, py = l, r, y
            w = r - l + 1
            cx = 0.5 * (l + r)
            pts.append((cx, y))
            widths.append(w)
            wts.append(1.0 + y / rh)        # ближні рядки важливіші
            ref = cx

        seed_fill = float(mask[sy:rh, sx:sx + sw].mean())
        if len(pts) < c["min_valid_rows"]:
            res.confidence = 0.2 * seed_fill
            return res

        P = np.array(pts, dtype=np.float32)
        deg = min(int(c["poly_degree"]), 2 if len(pts) >= 12 else 1)
        poly = np.polyfit(P[:, 1], P[:, 0], deg, w=np.array(wts))
        resid = np.abs(np.polyval(poly, P[:, 1]) - P[:, 0])
        y_look = rh - 1 - c["lookahead_frac"] * rh
        y_look = max(y_look, P[:, 1].min())
        tx = float(np.polyval(poly, y_look))
        bx = float(np.polyval(poly, rh - 1))

        cam_cx = W / 2 + c["camera_center_offset_px"]
        fx = (W / 2) / math.tan(math.radians(c["hfov_deg"] / 2))
        angle = math.atan2(tx - cam_cx, fx)
        half_w = max(widths[0] / 2, 1.0)
        offset = float(np.clip((bx - cam_cx) / half_w, -1.5, 1.5))

        # впевненість: скільки рядків знайдено, заповненість зразка, гладкість лінії
        rows_score = min(1.0, len(pts) / (0.7 * c["rows"]))
        smooth_score = float(np.clip(1.0 - resid.mean() / (0.08 * W), 0, 1))
        conf = rows_score * 0.45 + seed_fill * 0.30 + smooth_score * 0.25

        # згладжування
        a = c["smooth_alpha"]
        self.s_angle = angle if self.s_angle is None else (1 - a) * self.s_angle + a * angle
        self.s_offset = offset if self.s_offset is None else (1 - a) * self.s_offset + a * offset

        # адаптація моделі лише коли впевнені; зразок зсувається за дорогою
        if conf > 0.6:
            road_px = F[mask.ravel() > 0]
            near = road_px[-min(len(road_px), sw * sh * 2):]   # нижня частина маски
            self._update_model(np.vstack([seed, near]) if len(near) else seed, conf)
            self.seed_cx_frac = float(np.clip(0.7 * self.seed_cx_frac + 0.3 * (P[0, 0] / W), 0.25, 0.75))
        elif conf < 0.3:
            self.seed_cx_frac = 0.7 * self.seed_cx_frac + 0.3 * 0.5

        res.ok = True
        res.confidence = float(conf)
        res.angle_rad = float(self.s_angle)
        res.offset = float(self.s_offset)
        res.width_px = float(widths[0])
        res.centers = [(float(x), float(y + hy)) for x, y in pts]
        res.poly = poly
        res.target = (tx, y_look + hy)
        return res

    @staticmethod
    def _run_at(row, ref, exp_w, gap_tol=6):
        """Суцільна ділянка дороги в рядку, що найкраще перекриває очікуване
        вікно [ref - w/2, ref + w/2]. Дрібні розриви (<gap_tol) склеюються."""
        idx = np.flatnonzero(row)
        if idx.size == 0:
            return None
        br = np.flatnonzero(np.diff(idx) > gap_tol)
        starts = np.r_[idx[0], idx[br + 1]]
        ends = np.r_[idx[br], idx[-1]]
        lo, hi = ref - exp_w / 2, ref + exp_w / 2
        overlap = np.minimum(ends, hi) - np.maximum(starts, lo)
        k = int(np.argmax(overlap))
        if overlap[k] < 0.25 * exp_w:
            return None
        return int(starts[k]), int(ends[k])


def draw_overlay(frame, res: RoadResult, status_lines=(), text=True, out_width=None, tracker=None,
                 road=True):
    """Візуалізація. out_width — ширина результату (за замовчуванням = ширина обробки);
    tracker — PointTracker, якщо треба намалювати ціль; road=False — без маски дороги."""
    H0, W0 = frame.shape[:2]
    pw = res.mask.shape[1] if res is not None and res.mask is not None else int(W0 * (res.scale if res else 1))
    ow = int(out_width or pw)
    k = ow / pw                                 # масштаб від координат обробки до результату
    oh = int(round(H0 * ow / W0))
    img = cv2.resize(frame, (ow, oh), interpolation=cv2.INTER_AREA)
    H, W = img.shape[:2]
    lw = max(1, int(round(k)))
    if res is not None and road:
        hy = int(round(res.horizon_y * k))
        if res.mask is not None:
            m = cv2.resize(res.mask, (W, H - hy), interpolation=cv2.INTER_NEAREST)
            green = np.zeros_like(img[hy:])
            green[m > 0] = (0, 200, 0)
            img[hy:] = cv2.addWeighted(img[hy:], 1.0, green, 0.4, 0)
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnts, -1, (255, 160, 0), lw, offset=(0, hy))
        cv2.line(img, (0, hy), (W, hy), (255, 200, 0), 1)
        if res.seed_rect:
            x, y, w, h = [int(round(v * k)) for v in res.seed_rect]
            cv2.rectangle(img, (x, y), (x + w, y + h), (255, 255, 0), 1)
        for x, y in res.centers:
            cv2.circle(img, (int(x * k), int(y * k)), 2 * lw, (0, 255, 255), -1)
        if res.poly is not None and res.centers:
            ys = np.arange(res.centers[-1][1], H / k, 1.0 / k)
            xs = np.polyval(res.poly, ys - res.horizon_y)
            pts = (np.stack([xs, ys], 1) * k).astype(np.int32)
            cv2.polylines(img, [pts], False, (0, 0, 255), 2 * lw, cv2.LINE_AA)
        if res.target:
            cv2.circle(img, (int(res.target[0] * k), int(res.target[1] * k)), 5 * lw, (0, 0, 255), 2)
    cv2.line(img, (W // 2, H), (W // 2, H - 20 * lw), (255, 255, 255), 1)
    if tracker is not None:
        tracker.draw(img, W / max(1, tracker.W))
    if not text or res is None:
        return img
    lines = [f"conf {res.confidence:.2f}  ang {math.degrees(res.angle_rad):+.1f}  off {res.offset:+.2f}",
             *status_lines]
    for i, t in enumerate(lines):
        cv2.putText(img, t, (4, 14 + 14 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 2)
        cv2.putText(img, t, (4, 14 + 14 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    return img
