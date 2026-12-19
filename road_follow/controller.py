"""Перетворення результату детектора у команду: швидкість повороту + газ."""
import time
from dataclasses import dataclass


@dataclass
class Command:
    yaw_rate: float = 0.0   # рад/с, + = вправо (як в ArduPilot)
    thrust: float = 0.0     # -1..1, частка від WP_SPEED
    state: str = "IDLE"     # TRACK | LOST | STOP


class RoadController:
    def __init__(self, cfg: dict):
        self.c = cfg
        self.prev_angle = None
        self.prev_t = None
        self.yaw_rate = 0.0
        self.last_good = 0.0

    def reset(self):
        self.prev_angle = self.prev_t = None
        self.yaw_rate = 0.0

    def update(self, res, now=None) -> Command:
        c = self.c
        now = time.monotonic() if now is None else now
        dt = 0.1 if self.prev_t is None else max(1e-3, now - self.prev_t)
        self.prev_t = now

        good = res is not None and res.ok and res.confidence >= c["min_confidence"]
        if good:
            self.last_good = now
        elif now - self.last_good > c["lost_timeout_s"]:
            self.yaw_rate = 0.0
            self.prev_angle = None
            return Command(0.0, 0.0, "STOP")
        else:
            # коротка втрата: тримаємо курс, скидаємо швидкість
            self.yaw_rate *= 0.8
            return Command(self.yaw_rate, c["cruise_thrust"] * c["min_thrust_frac"], "LOST")

        a = res.angle_rad
        da = 0.0 if self.prev_angle is None else (a - self.prev_angle) / dt
        self.prev_angle = a
        target = c["k_angle"] * a + c["k_angle_d"] * da + c["k_offset"] * res.offset
        target = max(-c["max_yaw_rate"], min(c["max_yaw_rate"], target))
        step = c["max_yaw_accel"] * dt
        self.yaw_rate += max(-step, min(step, target - self.yaw_rate))

        slow = max(c["min_thrust_frac"], 1.0 - c["slowdown_per_rad"] * abs(a))
        conf_k = min(1.0, 0.5 + res.confidence)   # менш впевнені — повільніше
        thrust = c["cruise_thrust"] * slow * conf_k
        return Command(self.yaw_rate, thrust, "TRACK")
