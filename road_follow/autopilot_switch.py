"""Ввімкнення автопілота Pi #2 перемикачем з пульта.

Pi стежить за RC-каналом перемикача (RC_CHANNELS від ArduRover):
  перемикач ВГОРУ   -> Pi переводить ровер у auto_mode (GUIDED або MANUAL для rc_override)
                       і починає керувати;
  перемикач ВНИЗ    -> Pi повертає release_mode (MANUAL) і перестає керувати.

Захист:
  * на старті, якщо перемикач уже вгорі, Pi нічого не робить, поки його не опустять;
  * якщо хтось інший змінив режим (оператор у хмарі натиснув HOLD, спрацював failsafe),
    ровер роззброєно, втрачено пульт або дорогу, Pi відпускає керування і стає в BLOCKED.
    Повторне ввімкнення можливе тільки після того, як перемикач опустять і знову піднімуть;
  * Pi ніколи не армить ровер.
"""
import time
import logging

log = logging.getLogger("switch")


class AutopilotSwitch:
    def __init__(self, cfg: dict, mav):
        self.c = cfg
        self.mav = mav
        self.state = "WAIT_LOW"
        self.reason = "startup: switch must go low first"
        self.sw_high = None
        self.t_state = time.monotonic()
        self.t_last_cmd = 0.0
        self.t_stop = None

    # ---------- допоміжне ----------
    def _set(self, state, reason="", notify=True):
        if state != self.state:
            log.info("%s -> %s %s", self.state, state, reason)
            if notify and self.mav.link_ok:
                # латиницею: GCS не показує кирилицю в STATUSTEXT
                self.mav.statustext(f"RF {state} {reason}"[:50])
        self.state, self.reason = state, reason
        self.t_state = time.monotonic()
        self.t_last_cmd = 0.0

    def _read_switch(self):
        pwm = self.mav.rc_pwm(self.c["channel"])
        if pwm is None:
            return None
        if pwm >= self.c["on_pwm"]:
            self.sw_high = True
        elif pwm <= self.c["off_pwm"]:
            self.sw_high = False
        return self.sw_high

    def _retry(self, period=0.5):
        now = time.monotonic()
        if now - self.t_last_cmd >= period:
            self.t_last_cmd = now
            return True
        return False

    def _release_outputs(self):
        if self.c["method"] == "rc_override":
            m = self.c["rc_override"]
            for _ in range(3):
                self.mav.send_rc_override({m["steer_ch"]: 0, m["throttle_ch"]: 0})
        else:
            self.mav.send_guided(0.0, 0.0)

    @property
    def active(self):
        return self.state == "ACTIVE"

    # ---------- головний крок (викликати ~10 Гц) ----------
    def update(self, cmd_state):
        c, mav = self.c, self.mav
        now = time.monotonic()
        auto_mode = "MANUAL" if c["method"] == "rc_override" else c["auto_mode"]

        if not mav.link_ok:
            if self.state not in ("WAIT_LOW",):
                self._set("WAIT_LOW", "no autopilot link", notify=False)
            return
        sw = self._read_switch()

        if sw is None:   # RC не приходить або пульт втрачено
            if self.state in ("ACTIVE", "ENGAGING"):
                self._release_outputs()
                mav.set_mode(c["rc_loss_mode"])
                self._set("BLOCKED", "RC lost")
            return

        s = self.state
        if s == "WAIT_LOW":
            if not sw:
                self._set("OFF", notify=False)

        elif s == "OFF":
            if sw:
                if c["require_armed"] and not mav.armed:
                    self._set("BLOCKED", "not armed")
                else:
                    self.prev_mode = mav.mode
                    self._set("ENGAGING", auto_mode)

        elif s == "ENGAGING":
            if not sw:
                self._set("OFF", "cancelled")
            elif mav.mode == auto_mode:
                self.t_stop = None
                self._set("ACTIVE", auto_mode)
            elif now - self.t_state > c["engage_timeout_s"]:
                hint = " (GPS/EKF?)" if auto_mode == "GUIDED" else ""
                self._set("BLOCKED", f"cannot enter {auto_mode}{hint}")
            elif self._retry():
                mav.set_mode(auto_mode)

        elif s == "ACTIVE":
            if not sw:
                self._release_outputs()
                self._set("RELEASING", c["release_mode"])
            elif not mav.armed:
                self._set("BLOCKED", "disarmed")
            elif mav.mode != auto_mode:
                self._release_outputs()
                self._set("BLOCKED", f"mode changed to {mav.mode}")
            elif cmd_state == "STOP":
                self.t_stop = self.t_stop or now
                if now - self.t_stop > c["road_lost_hold_s"]:
                    self._release_outputs()
                    mav.set_mode("HOLD")
                    self._set("BLOCKED", "road lost -> HOLD")
            else:
                self.t_stop = None

        elif s == "RELEASING":
            if mav.mode == c["release_mode"] or now - self.t_state > c["engage_timeout_s"]:
                if mav.mode != c["release_mode"]:
                    log.warning("could not set %s, mode is %s", c["release_mode"], mav.mode)
                self._set("OFF", "")
            elif self._retry():
                if c["method"] == "rc_override":
                    self._release_outputs()
                mav.set_mode(c["release_mode"])

        elif s == "BLOCKED":
            if not sw:
                self._set("OFF", "", notify=False)

    def drive(self, cmd, max_yaw_rate):
        """Надіслати команду руху (тільки в ACTIVE)."""
        if not self.active:
            return False
        if self.c["method"] == "rc_override":
            m = self.c["rc_override"]
            steer = cmd.yaw_rate / max_yaw_rate          # -1..1
            if m["steer_reversed"]:
                steer = -steer
            thr = max(0.0, cmd.thrust)                   # тільки вперед
            if m["throttle_reversed"]:
                thr = -thr
            self.mav.send_rc_override({
                m["steer_ch"]: m["steer_trim"] + steer * m["steer_span"],
                m["throttle_ch"]: m["throttle_trim"] + thr * m["throttle_span"],
            })
        else:
            self.mav.send_guided(cmd.yaw_rate, cmd.thrust)
        return True
