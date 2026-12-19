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

Завдання (task): road — тримати дорогу; target — їхати до вибраної на відео точки.
Старт зі сторінки (кнопка «▶ Їхати») — тільки якщо switch.allow_web_engage.
Кнопка «■ СТОП» на сторінці працює завжди і ставить stop_mode (HOLD).
Для target можна продовжувати при втраті пульта (switch.rc_loss_in_target = continue).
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
        self._prev_sw = None
        self.engaged_by = None
        self.rc_lost_noted = False

    # ---------- допоміжне ----------
    def _set(self, state, reason="", notify=True):
        if state != self.state:
            log.info("%s -> %s %s", self.state, state, reason)
            if notify and self.mav.link_ok:
                # латиницею: GCS не показує кирилицю в STATUSTEXT
                self.mav.statustext(f"RF {state} {reason}"[:50])
        self.state, self.reason = state, reason
        if state == "OFF":
            self.engaged_by = None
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

    # ---------- команди зі сторінки (викликати з головного потоку) ----------
    def web_start(self):
        """Кнопка «▶ Їхати» на сторінці. Дозволено тільки якщо switch.allow_web_engage."""
        c, mav = self.c, self.mav
        if not c["allow_web_engage"]:
            return False, "старт зі сторінки вимкнено (Перемикач і режими → Дозволити старт зі сторінки)"
        if not mav.link_ok:
            return False, "немає зв'язку з ровером"
        if self.state != "OFF":
            return False, f"стан {self.state}: {self.reason or 'опустіть перемикач'}"
        if c["require_armed"] and not mav.armed:
            return False, "ровер не armed"
        self.prev_mode = mav.mode
        self.engaged_by = "web"
        self._set("ENGAGING", self._auto_mode() + " (web)")
        return True, "старт"

    def web_stop(self):
        """Кнопка «■ СТОП»: працює завжди — зупиняє і ставить stop_mode (HOLD)."""
        if self.state in ("ACTIVE", "ENGAGING", "RELEASING"):
            self._release_outputs()
        if self.mav.link_ok:
            self.mav.set_mode(self.c["stop_mode"])
        self._set("BLOCKED", "web STOP")
        return True, f"СТОП: {self.c['stop_mode']}"

    def finish(self, reason):
        """Завдання завершено (ціль досягнута / втрачена / вийшов час) — стоп і HOLD."""
        if self.state in ("ACTIVE", "ENGAGING"):
            self._release_outputs()
            self.mav.set_mode("HOLD")
            self._set("BLOCKED", reason)

    def _auto_mode(self):
        return "MANUAL" if self.c["method"] == "rc_override" else self.c["auto_mode"]

    # ---------- головний крок (викликати ~10 Гц) ----------
    def update(self, cmd_state, task="road"):
        c, mav = self.c, self.mav
        now = time.monotonic()
        auto_mode = self._auto_mode()

        if not mav.link_ok:
            if self.state not in ("WAIT_LOW",):
                self._set("WAIT_LOW", "no autopilot link", notify=False)
            return
        sw = self._read_switch()                 # None = пульт втрачено
        prev = self._prev_sw
        if sw is not None:
            self._prev_sw = sw
        falling = prev is True and sw is False   # перемикач щойно опустили
        rising = prev is False and sw is True    # щойно підняли (на старті prev=None — не рахується)
        s = self.state

        if sw is None:   # RC не приходить або пульт втрачено
            # у завданні «ціль» можна продовжувати без пульта (проїзд під кронами, тунелі)
            keep = task == "target" and c["rc_loss_in_target"] == "continue"
            if s in ("ACTIVE", "ENGAGING") and not keep:
                self._release_outputs()
                mav.set_mode(c["rc_loss_mode"])
                self._set("BLOCKED", "RC lost")
                return
            if s not in ("ACTIVE", "ENGAGING"):
                return
            if not self.rc_lost_noted:
                self.rc_lost_noted = True
                mav.statustext("RF RC lost - continuing to target")
        else:
            self.rc_lost_noted = False

        if s == "WAIT_LOW":
            if sw is False:
                self._set("OFF", notify=False)

        elif s == "OFF":
            if rising or sw is True:
                if c["require_armed"] and not mav.armed:
                    self._set("BLOCKED", "not armed")
                else:
                    self.prev_mode = mav.mode
                    self.engaged_by = "rc"
                    self._set("ENGAGING", auto_mode)

        elif s == "ENGAGING":
            if (self.engaged_by == "rc" and sw is False) or falling:
                self._set("OFF", "cancelled")
            elif mav.mode == auto_mode:
                self.t_stop = None
                self._set("ACTIVE", f"{auto_mode} {task}")
            elif now - self.t_state > c["engage_timeout_s"]:
                hint = " (GPS/EKF?)" if auto_mode == "GUIDED" else ""
                self._set("BLOCKED", f"cannot enter {auto_mode}{hint}")
            elif self._retry():
                mav.set_mode(auto_mode)

        elif s == "ACTIVE":
            # увімкнено пультом — вимикається опусканням; увімкнено зі сторінки —
            # вимикається, якщо перемикач підняли й опустили (рух униз)
            if (self.engaged_by == "rc" and sw is False) or falling:
                self._release_outputs()
                self._set("RELEASING", c["release_mode"])
            elif not mav.armed:
                self._set("BLOCKED", "disarmed")
            elif mav.mode != auto_mode:
                self._release_outputs()
                self._set("BLOCKED", f"mode changed to {mav.mode}")
            elif cmd_state == "STOP" and task == "road":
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
            if sw is False:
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
