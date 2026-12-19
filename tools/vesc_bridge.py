#!/usr/bin/env python3
"""Окремий запуск мосту VESC Tool <-> MAVLink CAN.

Приклади:
  # через mavlink-router / MAVProxy на Pi #1 (вихід --out udp:<pi2>:14570):
  python3 tools/vesc_bridge.py --mavlink udpin:0.0.0.0:14570
  # напряму до польотника:
  python3 tools/vesc_bridge.py --mavlink /dev/ttyACM0 --baud 921600
Потім у VESC Tool: Connection -> TCP, адреса Pi, порт 65102.
"""
import argparse
import logging
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from pymavlink import mavutil  # noqa: E402
from road_follow.vesc_bridge import VescBridge  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mavlink", required=True, help="pymavlink url (udpin:0.0.0.0:14570, tcp:host:5760, /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--port", type=int, default=65102, help="TCP порт для VESC Tool")
    ap.add_argument("--bus", type=int, default=1, help="шина CAN польотника, 1 = CAN1")
    ap.add_argument("--bridge-id", type=int, default=126, help="CAN id мосту (<128, не зайнятий VESC)")
    ap.add_argument("--gateway-id", default="auto", help="VESC, на який іде трафік без FORWARD_CAN")
    ap.add_argument("--frame-ms", type=float, default=2.0, help="пауза між CAN-кадрами")
    ap.add_argument("--sysid", type=int, default=250, help="наш MAVLink sysid (не як у ровера/GCS)")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")

    conn = mavutil.mavlink_connection(a.mavlink, baud=a.baud, source_system=a.sysid,
                                      source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
                                      autoreconnect=True)
    tgt = [None, 1]
    br = VescBridge(dict(bus=a.bus, bridge_id=a.bridge_id, gateway_id=a.gateway_id,
                         frame_interval_ms=a.frame_ms, port=a.port), conn,
                    target=lambda: tuple(tgt)).start()
    last_hb = 0
    while True:
        if time.time() - last_hb > 1:
            with br.lock:
                conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                        mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_hb = time.time()
        m = conn.recv_match(type=["HEARTBEAT", "CAN_FRAME"], blocking=True, timeout=0.5)
        if m is None:
            continue
        if m.get_type() == "HEARTBEAT":
            if m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID and m.get_srcComponent() == 1:
                if tgt[0] is None:
                    logging.info("польотник sys=%d", m.get_srcSystem())
                tgt[0] = m.get_srcSystem()
            continue
        br.handle_mavlink(m)


if __name__ == "__main__":
    main()
