"""Міст VESC Tool <-> CAN через MAVLink (CAN_FRAME / MAV_CMD_CAN_FORWARD).

VESC Tool підключається по TCP (за замовчуванням порт 65102) і говорить звичайним
пакетним протоколом VESC (як по USB). Міст розгортає пакети в CAN-буфер VESC
(FILL_RX_BUFFER / FILL_RX_BUFFER_LONG / PROCESS_RX_BUFFER / PROCESS_SHORT_BUFFER),
відправляє ці кадри в польотник як MAVLink CAN_FRAME, а ArduPilot (AP_MAVLinkCAN)
кладе їх на шину CAN. Відповіді VESC адресовані CAN id мосту -> збираються назад
і віддаються VESC Tool.

Для VESC Tool міст виглядає як VESC, підключений по USB:
 * пакети без обгортки йдуть на "шлюзовий" VESC (gateway_id, або найменший знайдений id);
 * COMM_FORWARD_CAN (34) [id, ...] -> напряму на вказаний id;
 * COMM_PING_CAN (62) обробляється самим мостом (CAN_PACKET_PING усім id).

Потрібна прошивка ArduPilot з AP_MAVLINKCAN (є у звичайних збірках для H743) і
ввімкнена шина (CAN_P1_DRIVER=1). Сам міст працює з будь-якою прошивкою ArduPilot;
патч AP_VESC (ardupilot_vesc/) додає ще й керування моторами та телеметрію.
На VESC: App Settings -> General -> CAN Mode = VESC, унікальні Controller ID.
"""
import logging
import socket
import struct
import threading
import time
from collections import deque

from pymavlink import mavutil

log = logging.getLogger("vesc_bridge")

EFF = 1 << 31            # прапорець extended id у CAN_FRAME.id (як у ArduPilot)

# CAN_PACKET_*
FILL_RX_BUFFER, FILL_RX_BUFFER_LONG, PROCESS_RX_BUFFER, PROCESS_SHORT_BUFFER = 5, 6, 7, 8
PING, PONG = 17, 18
REPLY_PACKETS = (FILL_RX_BUFFER, FILL_RX_BUFFER_LONG, PROCESS_RX_BUFFER, PROCESS_SHORT_BUFFER, PONG)

# COMM_*
COMM_FORWARD_CAN = 34
COMM_PING_CAN = 62


def crc16(data, crc=0):
    """CRC16 XMODEM (poly 0x1021, init 0) — як crc16 у прошивці VESC."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def pack_packet(payload: bytes) -> bytes:
    """Пакет VESC: 2,len8 | 3,len16 + payload + crc16 + 3."""
    n = len(payload)
    head = bytes([2, n]) if n < 256 else bytes([3, n >> 8, n & 0xFF])
    c = crc16(payload)
    return head + payload + bytes([c >> 8, c & 0xFF, 3])


class PacketDecoder:
    """Потоковий розбір пакетів VESC з TCP."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            # пропускаємо сміття до стартового байта
            while self.buf and self.buf[0] not in (2, 3):
                del self.buf[0]
            if len(self.buf) < 2:
                break
            if self.buf[0] == 2:
                hl, n = 2, self.buf[1]
            else:
                if len(self.buf) < 3:
                    break
                hl, n = 3, (self.buf[1] << 8) | self.buf[2]
            if n == 0 or n > 4096:
                del self.buf[0]
                continue
            total = hl + n + 3
            if len(self.buf) < total:
                break
            payload = bytes(self.buf[hl:hl + n])
            c = (self.buf[hl + n] << 8) | self.buf[hl + n + 1]
            if self.buf[total - 1] != 3 or crc16(payload) != c:
                del self.buf[0]
                continue
            del self.buf[:total]
            out.append(payload)
        return out


def can_buffer_frames(target: int, sender: int, payload: bytes, send: int = 0):
    """Розкласти пакет у CAN-кадри буферного протоколу VESC (comm_can_send_buffer)."""
    frames = []
    if len(payload) <= 6:
        frames.append(((PROCESS_SHORT_BUFFER << 8) | target, bytes([sender, send]) + payload))
        return frames
    off = 0
    n = len(payload)
    while off < n:
        if off < 256:
            frames.append(((FILL_RX_BUFFER << 8) | target, bytes([off]) + payload[off:off + 7]))
            off += 7
        else:
            frames.append(((FILL_RX_BUFFER_LONG << 8) | target,
                           bytes([off >> 8, off & 0xFF]) + payload[off:off + 6]))
            off += 6
    c = crc16(payload)
    frames.append(((PROCESS_RX_BUFFER << 8) | target,
                   bytes([sender, send, n >> 8, n & 0xFF, c >> 8, c & 0xFF])))
    return frames


class VescBridge:
    """mav: pymavlink-з'єднання; lock: замок на відправку (спільний з рештою коду);
    target(): (sysid, compid) польотника або None, поки HEARTBEAT ще не прийшов."""

    def __init__(self, cfg: dict, mav, lock=None, target=None):
        self.c = cfg
        self.mav = mav
        self.lock = lock or threading.Lock()
        self._target = target or (lambda: (1, 1))
        self.bus = int(cfg.get("bus", 1))                  # 1 = CAN1 (як CAN_P1_*)
        self.my_id = int(cfg.get("bridge_id", 126))        # має бути < 128
        if not 0 <= self.my_id < 128:
            raise ValueError("vesc_bridge.bridge_id має бути 0..127")
        gw = cfg.get("gateway_id")
        self.gateway = None if gw in (None, "", "auto", -1) else int(gw)
        self.frame_gap = float(cfg.get("frame_interval_ms", 2.0)) / 1000.0
        self.ping_timeout = float(cfg.get("ping_timeout_s", 1.0))
        self.port = int(cfg.get("port", 65102))
        self.host = cfg.get("host", "0.0.0.0")

        self.txq = deque()
        self.tx_ev = threading.Event()
        self.rxbuf = bytearray(4096)
        self.pongs = {}
        self.client = None
        self.client_lock = threading.Lock()
        self.stats = dict(tx_frames=0, rx_frames=0, to_tool=0, from_tool=0, crc_err=0)
        self.last_rx = 0.0
        self.found = []
        self._stop = threading.Event()

    # ---------- MAVLink ----------
    def _tgt(self):
        t = self._target()
        return t if t and t[0] is not None else None

    def _keepalive(self):
        """MAV_CMD_CAN_FORWARD треба повторювати (<5 с), інакше ArduPilot зупиняє пересилку."""
        while not self._stop.is_set():
            t = self._tgt()
            if t is not None:
                with self.lock:
                    self.mav.mav.command_long_send(
                        t[0], t[1], mavutil.mavlink.MAV_CMD_CAN_FORWARD, 0,
                        self.bus, 0, 0, 0, 0, 0, 0)
                    ids = list(REPLY_PACKETS) + [0] * (16 - len(REPLY_PACKETS))
                    # фільтр ArduPilot для id з молодшим байтом <128 = (id>>8)&0xffff = тип пакета
                    self.mav.mav.can_filter_modify_send(
                        t[0], t[1], self.bus, mavutil.mavlink.CAN_FILTER_REPLACE,
                        len(REPLY_PACKETS), ids)
            self._stop.wait(2.0)

    def _tx_loop(self):
        while not self._stop.is_set():
            if not self.txq:
                self.tx_ev.wait(0.5)
                self.tx_ev.clear()
                continue
            cid, data = self.txq.popleft()
            t = self._tgt()
            if t is None:
                continue
            buf = bytes(data) + bytes(8 - len(data))
            with self.lock:
                self.mav.mav.can_frame_send(t[0], t[1], self.bus - 1, len(data), cid | EFF, buf)
            self.stats["tx_frames"] += 1
            time.sleep(self.frame_gap)   # у ArduPilot черга на 20 кадрів — не переповнювати

    def send_frames(self, frames):
        self.txq.extend(frames)
        self.tx_ev.set()

    def handle_mavlink(self, msg):
        """Викликати для кожного CAN_FRAME від польотника."""
        if msg.get_type() != "CAN_FRAME" or msg.bus != self.bus - 1:
            return
        cid = msg.id
        if not cid & EFF:
            return
        cid &= 0x1FFFFFFF
        if (cid & 0xFF) != self.my_id or cid >> 16:
            return
        pkt = (cid >> 8) & 0xFF
        d = bytes(msg.data[:msg.len])
        self.stats["rx_frames"] += 1
        self.last_rx = time.monotonic()
        if pkt == FILL_RX_BUFFER and d:
            self.rxbuf[d[0]:d[0] + len(d) - 1] = d[1:]
        elif pkt == FILL_RX_BUFFER_LONG and len(d) >= 2:
            o = (d[0] << 8) | d[1]
            self.rxbuf[o:o + len(d) - 2] = d[2:]
        elif pkt == PROCESS_RX_BUFFER and len(d) >= 6:
            n = (d[2] << 8) | d[3]
            c = (d[4] << 8) | d[5]
            payload = bytes(self.rxbuf[:n])
            if crc16(payload) != c:
                self.stats["crc_err"] += 1
                log.warning("VESC %d: CRC відповіді не збігся (%d байт) — кадри втрачено", d[0], n)
                return
            if d[1] == 1:
                self._to_tool(payload)
        elif pkt == PROCESS_SHORT_BUFFER and len(d) >= 2:
            if d[1] == 1:
                self._to_tool(d[2:])
        elif pkt == PONG and d:
            self.pongs[d[0]] = d[1] if len(d) > 1 else 0

    # ---------- VESC Tool ----------
    def _to_tool(self, payload):
        with self.client_lock:
            cl = self.client
        if cl is None:
            return
        try:
            cl.sendall(pack_packet(payload))
            self.stats["to_tool"] += 1
        except OSError:
            pass

    def ping_all(self):
        self.pongs = {}
        self.send_frames([((PING << 8) | i, bytes([self.my_id])) for i in range(255) if i != self.my_id])
        # чекаємо, поки черга піде, плюс таймаут на відповіді
        end = time.monotonic() + self.ping_timeout + 255 * self.frame_gap
        while time.monotonic() < end and not self._stop.is_set():
            time.sleep(0.05)
        self.found = sorted(self.pongs)
        log.info("VESC на шині CAN: %s", self.found or "немає")
        return self.found

    def _gateway(self):
        if self.gateway is None:
            ids = self.found or self.ping_all()
            return ids[0] if ids else None
        return self.gateway

    def handle_tool_packet(self, p: bytes):
        self.stats["from_tool"] += 1
        if not p:
            return
        if p[0] == COMM_PING_CAN:
            ids = self.ping_all()
            self._to_tool(bytes([COMM_PING_CAN] + ids))
            return
        if p[0] == COMM_FORWARD_CAN and len(p) >= 3:
            target, body = p[1], p[2:]
        else:
            target, body = self._gateway(), p
            if target is None:
                log.warning("немає VESC на шині — пакет %d відкинуто", p[0])
                return
        self.send_frames(can_buffer_frames(target, self.my_id, body))

    def _serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(1)
        srv.settimeout(1.0)
        log.info("VESC Tool: TCP %s:%d", self.host, self.port)
        while not self._stop.is_set():
            try:
                cl, addr = srv.accept()
            except socket.timeout:
                continue
            log.info("VESC Tool підключився з %s", addr[0])
            cl.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.client_lock:
                old, self.client = self.client, cl
            if old:
                try:
                    old.close()
                except OSError:
                    pass
            threading.Thread(target=self._client_loop, args=(cl,), daemon=True).start()
        srv.close()

    def _client_loop(self, cl):
        dec = PacketDecoder()
        try:
            while not self._stop.is_set():
                data = cl.recv(4096)
                if not data:
                    break
                for p in dec.feed(data):
                    self.handle_tool_packet(p)
        except OSError:
            pass
        with self.client_lock:
            if self.client is cl:
                self.client = None
        log.info("VESC Tool відключився")

    def status(self):
        return dict(port=self.port, client=self.client is not None, found=self.found,
                    gateway=self.gateway, bridge_id=self.my_id,
                    rx_age_s=round(time.monotonic() - self.last_rx, 1) if self.last_rx else None,
                    **self.stats)

    def start(self):
        for fn, name in ((self._keepalive, "vesc-keep"), (self._tx_loop, "vesc-tx"), (self._serve, "vesc-tcp")):
            threading.Thread(target=fn, daemon=True, name=name).start()
        return self

    def stop(self):
        self._stop.set()
