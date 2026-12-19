"""Тепловізор: перетворення сирого кадру в 8-бітне зображення для детектора і трекера.

thermal.format:
  palette — камера вже віддає кольорову/сіру картинку (IP-тепловізори по RTSP, аналогові
            через USB-грабер, більшість USB-тепловізорів у звичайному режимі)
  y16     — 16-бітні сирі дані (FLIR Lepton через PureThermal, USB-камери з форматом Y16)
  tc001   — InfiRay P2 Pro / TOPDON TC001 та клони: кадр 256x384 YUYV, верхня половина —
            картинка, нижня — 16-бітні температури (беремо нижню)

Далі: автоконтраст (AGC по процентилях, згладжений у часі), CLAHE (локальний контраст),
інверсія (white-hot / black-hot). Результат — сірий кадр у 3 каналах (BGR), однаковий для
детектора дороги і трекера цілі. Кольорова палітра — тільки для показу (thermal.palette).
"""
import cv2
import numpy as np

PALETTES = {
    "gray": None, "inferno": cv2.COLORMAP_INFERNO, "iron": cv2.COLORMAP_HOT,
    "jet": cv2.COLORMAP_JET, "magma": cv2.COLORMAP_MAGMA, "bone": cv2.COLORMAP_BONE,
}
if hasattr(cv2, "COLORMAP_TURBO"):
    PALETTES["turbo"] = cv2.COLORMAP_TURBO


def needs_raw(tcfg):
    """Чи треба відкривати USB-камеру без перетворення в RGB (сирі 16 біт)."""
    return bool(tcfg.get("enabled")) and tcfg.get("format") in ("y16", "tc001")


class ThermalProcessor:
    def __init__(self, tcfg):
        self.c = tcfg
        self.lo = self.hi = None
        self._clahe = None
        self._clahe_clip = None

    def _raw16(self, frame, src_w, src_h):
        fmt = self.c["format"]
        if fmt == "y16":
            f = frame
            if f.ndim == 3 and f.dtype == np.uint8 and f.shape[2] == 2:   # 2 байти на піксель
                f = f[..., 0].astype(np.uint16) | (f[..., 1].astype(np.uint16) << 8)
            elif f.ndim == 2 and f.shape[0] == 1:                           # пласкі байти
                f = f.reshape(-1).view(np.uint16).reshape(src_h, src_w)
            return f.astype(np.float32)
        # tc001: (H, W, 2) YUYV, H = 2 * висота сенсора
        f = frame
        if f.ndim == 2 and f.shape[0] == 1:
            f = f.reshape(src_h, src_w, 2)
        half = f.shape[0] // 2
        th = f[half:]
        return (th[..., 0].astype(np.float32) + th[..., 1].astype(np.float32) * 256.0)

    def process(self, frame, src_w=0, src_h=0):
        c = self.c
        if c["format"] == "palette":
            g = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            g = g.astype(np.float32)
        else:
            g = self._raw16(frame, src_w, src_h)
        # автоконтраст: процентилі, згладжені в часі (щоб не мерехтіло)
        sample = g[::4, ::4]
        lo, hi = np.percentile(sample, (c["agc_low_pct"], c["agc_high_pct"]))
        hi = max(hi, lo + c["agc_min_span"])
        a = c["agc_smooth"]
        self.lo = lo if self.lo is None else (1 - a) * self.lo + a * lo
        self.hi = hi if self.hi is None else (1 - a) * self.hi + a * hi
        g8 = np.clip((g - self.lo) * (255.0 / (self.hi - self.lo)), 0, 255).astype(np.uint8)
        if c["clahe"]:
            if self._clahe is None or self._clahe_clip != c["clahe_clip"]:
                self._clahe = cv2.createCLAHE(clipLimit=float(c["clahe_clip"]), tileGridSize=(8, 8))
                self._clahe_clip = c["clahe_clip"]
            g8 = self._clahe.apply(g8)
        if c["invert"]:
            g8 = 255 - g8
        if c.get("denoise"):
            g8 = cv2.medianBlur(g8, 3)
        return cv2.cvtColor(g8, cv2.COLOR_GRAY2BGR)


def colorize(gray_bgr, palette):
    cmap = PALETTES.get(palette)
    if cmap is None:
        return gray_bgr
    return cv2.applyColorMap(gray_bgr[..., 0], cmap)
