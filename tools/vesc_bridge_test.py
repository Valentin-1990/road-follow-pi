#!/usr/bin/env python3
"""Офлайн-тест мосту VESC Tool <-> CAN: замість польотника — фейкова шина з двома VESC."""
import os
import socket
import sys
import threading
import time
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from road_follow.vesc_bridge import (VescBridge, PacketDecoder, pack_packet, can_buffer_frames,  # noqa: E402
                                     crc16, EFF)


class FakeVesc:
    """Мінімальна логіка comm_can.c: буфер, CRC, відповідь send=1, PING/PONG."""

    def __init__(self, cid, bus):
        self.id, self.bus, self.buf = cid, bus, bytearray(4096)

    def rx(self, pkt, d):
        if pkt == 5:
            self.buf[d[0]:d[0] + len(d) - 1] = d[1:]
        elif pkt == 6:
            o = (d[0] << 8) | d[1]
            self.buf[o:o + len(d) - 2] = d[2:]
        elif pkt == 7:
            n, c = (d[2] << 8) | d[3], (d[4] << 8) | d[5]
            p = bytes(self.buf[:n])
            if crc16(p) == c and d[1] == 0:
                self.reply(d[0], p)
        elif pkt == 8 and d[1] == 0:
            self.reply(d[0], d[2:])
        elif pkt == 17:
            self.bus.emit((18 << 8) | d[0], bytes([self.id, 0]))

    def reply(self, to, p):
        resp = bytes([0, 6, 5]) + f"VESC{self.id}".encode() if p[0] == 0 else p   # FW_VERSION або ехо
        for cid, data in can_buffer_frames(to, self.id, resp, send=1):
            self.bus.emit(cid, data)


class FakeBus:
    """Підміняє pymavlink: can_frame_send -> VESC; кадри від VESC -> handle_mavlink."""

    def __init__(self):
        self.vescs = {}
        self.bridge = None
        self.drop_every = 0
        self.n = 0
        self.mav = self

    def command_long_send(self, *a):
        pass

    def can_filter_modify_send(self, *a):
        pass

    def can_frame_send(self, ts, tc, bus, ln, cid, data):
        assert cid & EFF
        cid &= 0x1FFFFFFF
        v = self.vescs.get(cid & 0xFF)
        if v:
            v.rx(cid >> 8, bytes(data[:ln]))

    def emit(self, cid, data):
        self.n += 1
        if self.drop_every and self.n % self.drop_every == 0:
            return
        self.bridge.handle_mavlink(SimpleNamespace(get_type=lambda: "CAN_FRAME", bus=0, id=cid | EFF,
                                                   len=len(data), data=list(data) + [0] * (8 - len(data))))


def main():
    bus = FakeBus()
    for i in (10, 11):
        bus.vescs[i] = FakeVesc(i, bus)
    br = VescBridge(dict(port=65199, frame_interval_ms=0.1, ping_timeout_s=0.3), bus, target=lambda: (1, 1))
    bus.bridge = br
    br.start()
    time.sleep(0.3)
    s = socket.create_connection(("127.0.0.1", 65199))
    s.settimeout(0.1)
    dec = PacketDecoder()

    def req(p, wait=3.0):
        s.sendall(pack_packet(p))
        end = time.time() + wait
        while time.time() < end:
            try:
                r = dec.feed(s.recv(4096))
            except socket.timeout:
                continue
            if r:
                return r[0]
        return None

    ok = True

    def check(name, cond):
        nonlocal ok
        ok &= bool(cond)
        print(("PASS " if cond else "FAIL ") + name)

    check("CAN scan знаходить 10 і 11", req(bytes([62])) == bytes([62, 10, 11]))
    check("пакет без обгортки -> шлюз (id 10)", req(bytes([0])) == bytes([0, 6, 5]) + b"VESC10")
    check("FORWARD_CAN -> id 11", req(bytes([34, 11, 0])) == bytes([0, 6, 5]) + b"VESC11")
    for n in (5, 6, 7, 300, 1500):
        big = bytes([200]) + os.urandom(n - 1)
        check(f"ехо {n} байт через CAN-буфер", req(bytes([34, 11]) + big) == big)
    # розбір TCP-потоку шматками і зі сміттям
    d = PacketDecoder()
    raw = b"\x00\xff" + pack_packet(b"abc") + pack_packet(bytes(300))
    got = []
    for i in range(0, len(raw), 7):
        got += d.feed(raw[i:i + 7])
    check("декодер пакетів (шматки + сміття)", got == [b"abc", bytes(300)])
    bus.drop_every = 5
    check("втрата кадрів -> відповідь відкинута (CRC)", req(bytes([34, 11, 200]) + bytes(100), 1.0) is None
          and br.stats["crc_err"] >= 1)
    br.stop()
    print("OK" if ok else "FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
