"""MAVLink зв'язок з ArduRover (напряму по UART або через mavlink-router).

Читає HEARTBEAT (режим, armed) і RC_CHANNELS (положення перемикачів пульта),
вміє перемикати режими й надсилати команди руху двома способами:
 * guided      — SET_ATTITUDE_TARGET (yaw rate + швидкість) у режимі GUIDED.
                 Потрібна позиція (GPS/EKF), інакше ArduRover не ввійде в GUIDED.
 * rc_override — RC_CHANNELS_OVERRIDE (керма/газ PWM) у режимі MANUAL. GPS не потрібен.
"""
import os
import threading
import time
import logging

os.environ.setdefault("MAVLINK20", "1")   # MAVLink 2: 18 каналів у RC_CHANNELS_OVERRIDE
from pymavlink import mavutil  # noqa: E402

log = logging.getLogger("mavlink")

TYPEMASK_YAWRATE_THROTTLE = 0b10100011  # 163: ігнорувати roll/pitch rate і attitude
ROVER_MODES = mavutil.mode_mapping_bynumber(mavutil.mavlink.MAV_TYPE_GROUND_ROVER)
ROVER_MODE_IDS = {v: k for k, v in ROVER_MODES.items()}
UINT16_MAX = 65535


class MavLink:
    def __init__(self, cfg: dict):
        self.c = cfg
        kw = dict(source_system=cfg["source_system"], source_component=cfg["source_component"],
                  autoreconnect=True)
        if cfg.get("baud"):
            kw["baud"] = cfg["baud"]
        self.conn = mavutil.mavlink_connection(cfg["url"], **kw)
        self.tlock = threading.Lock()
        self.target_sys = None
        self.target_comp = 1
        self.mode = "?"
        self.armed = False
        self.last_hb = 0.0
        self.rc = [0] * 18           # chan1..chan18 PWM
        self.rc_rssi = 255
        self.last_rc = 0.0
        self.rc_timeout = cfg.get("rc_timeout_s", 0.5)
        self._boot = time.monotonic()
        self._stop = threading.Event()
        self._streams_requested = False
        self.can_handler = None      # VescBridge.handle_mavlink (CAN_FRAME від польотника)
        threading.Thread(target=self._rx, daemon=True, name="mav-rx").start()
        threading.Thread(target=self._hb, daemon=True, name="mav-hb").start()

    def _ms(self):
        return int((time.monotonic() - self._boot) * 1000) & 0xFFFFFFFF

    def _hb(self):
        n = 0
        while not self._stop.is_set():
            with self.tlock:
                self.conn.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
                    mavutil.mavlink.MAV_STATE_ACTIVE)
            # періодично просимо RC_CHANNELS 10 Гц (на випадок перезавантаження автопілота)
            if self.target_sys is not None and n % 10 == 0:
                self._request_interval(mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS, 10)
            n += 1
            time.sleep(1)

    def _request_interval(self, msg_id, hz):
        with self.tlock:
            self.conn.mav.command_long_send(
                self.target_sys, self.target_comp,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)

    def _rx(self):
        while not self._stop.is_set():
            msg = self.conn.recv_match(type=["HEARTBEAT", "RC_CHANNELS", "CAN_FRAME"], blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == "CAN_FRAME":
                if self.can_handler is not None:
                    try:
                        self.can_handler(msg)
                    except Exception:
                        log.exception("CAN_FRAME")
                continue
            if msg.get_type() == "RC_CHANNELS":
                if self.target_sys is not None and msg.get_srcSystem() != self.target_sys:
                    continue
                self.rc = [getattr(msg, f"chan{i}_raw") for i in range(1, 19)]
                self.rc_rssi = msg.rssi
                self.last_rc = time.monotonic()
                continue
            if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue    # GCS, камери, ми самі
            if msg.get_srcComponent() != 1 and self.target_sys is not None:
                continue
            if self.target_sys is None:
                log.info("автопілот знайдено: sys=%d comp=%d", msg.get_srcSystem(), msg.get_srcComponent())
            self.target_sys, self.target_comp = msg.get_srcSystem(), msg.get_srcComponent()
            self.mode = ROVER_MODES.get(msg.custom_mode, str(msg.custom_mode))
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.last_hb = time.monotonic()

    # ---------- стан ----------
    @property
    def link_ok(self):
        return self.target_sys is not None and time.monotonic() - self.last_hb < 3

    def rc_pwm(self, ch):
        """PWM каналу (1..18) або None, якщо RC давно не приходив / канал порожній."""
        if time.monotonic() - self.last_rc > self.rc_timeout:
            return None
        v = self.rc[ch - 1]
        return v if 800 <= v <= 2200 else None

    # ---------- команди ----------
    def set_mode(self, name):
        mode_id = ROVER_MODE_IDS[name]
        with self.tlock:
            self.conn.mav.command_long_send(
                self.target_sys, self.target_comp, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, 0, 0, 0, 0, 0)

    def send_guided(self, yaw_rate, thrust):
        with self.tlock:
            self.conn.mav.set_attitude_target_send(
                self._ms(), self.target_sys, self.target_comp,
                TYPEMASK_YAWRATE_THROTTLE, [1, 0, 0, 0],
                0, 0, float(yaw_rate), float(thrust))

    def send_rc_override(self, values: dict):
        """values: {канал: pwm}; pwm=0 повертає канал пульту. Решта каналів ігнорується."""
        ch = [UINT16_MAX] * 18
        for k, v in values.items():
            ch[k - 1] = int(v)
        with self.tlock:
            self.conn.mav.rc_channels_override_send(self.target_sys, self.target_comp, *ch)

    def send_telemetry(self, conf, angle, offset):
        t = self._ms()
        with self.tlock:
            self.conn.mav.named_value_float_send(t, b"rf_conf", float(conf))
            self.conn.mav.named_value_float_send(t, b"rf_ang", float(angle))
            self.conn.mav.named_value_float_send(t, b"rf_off", float(offset))

    def statustext(self, text, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
        with self.tlock:
            self.conn.mav.statustext_send(severity, text.encode()[:50])

    def close(self):
        self._stop.set()
