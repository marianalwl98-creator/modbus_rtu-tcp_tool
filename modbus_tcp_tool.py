# -*- coding: utf-8 -*-
"""
Modbus TCP 调试 / 轮询工具（单文件，tkinter）

与 ModbusRTU工具 的区别：
  1. 走 Modbus TCP（MBAP 头 + PDU，无 CRC），每个 IP 一条长连接复用；
  2. 轮询表每行自带目标：IP / 端口 / Unit ID / 地址 / 功能码 / 类型，
     可以同时轮询不同 IP 的不同地址，也可以轮询不同 IP 的同一地址；
  3. 额外一页「多设备对比」：同一地址 × 各 IP 的读数并排显示。

地址按协议地址直接填 0-65535，不做 4xxxx 换算。
"""

import json
import os
import queue
import socket
import struct
import sys
import threading
import time
import tkinter as tk
import traceback
from tkinter import filedialog, messagebox, ttk

APP_TITLE = "Modbus TCP 调试 / 轮询工具"
FONT = ("Microsoft YaHei UI", 9)
FONT_MONO = ("Consolas", 9)
CFG_NAME = "modbus_tcp_config.json"
SLAVE_REG_COUNT = 65536

TYPE_LIST = ("16位无符号", "16位有符号", "32位无符号", "32位有符号", "32位浮点")
COIL_TYPE = "位"
BYTE_ORDERS = ("ABCD", "CDAB")

# 功能区 -> 可选功能码（文字, 码值）；读功能码由 ZONE_READ_FC 决定
ZONE_ITEMS = {
    "4x": (("03 读保持寄存器", 3), ("06 写单寄存器", 6), ("10 写多寄存器", 16)),
    "3x": (("04 读输入寄存器", 4),),
    "0x": (("01 读线圈", 1), ("05 写单线圈", 5), ("0F 写多线圈", 15)),
    "1x": (("02 读离散输入", 2),),
}
ZONE_READ_FC = {"4x": 3, "3x": 4, "0x": 1, "1x": 2}
ZONE_DESC = {"4x": "保持寄存器", "3x": "输入寄存器", "0x": "线圈", "1x": "离散输入"}
ZONES = ("4x", "3x", "0x", "1x")
WRITE_FCS = (5, 6, 15, 16)

EXC_TEXT = {
    1: "非法功能码",
    2: "非法数据地址",
    3: "非法数据值",
    4: "从站设备故障",
    5: "确认（处理中）",
    6: "从站设备忙",
    8: "存储奇偶性差错",
    10: "网关路径不可用",
    11: "网关目标设备无响应",
}


# ---------------------------------------------------------------- 协议层

def hexs(data):
    """字节串 -> 'AA BB CC' 形式，用于日志。"""
    return " ".join("%02X" % b for b in data)


def be16(data):
    return int.from_bytes(data, "big")


def parse_addr(text):
    """地址文本 -> 整数，只接受 0-65535（协议地址，不做 4xxxx 换算）。"""
    s = str(text).strip().replace(" ", "")
    if not s:
        raise ValueError("地址不能为空")
    try:
        v = int(s, 16) if s.lower().startswith("0x") else int(s, 10)
    except ValueError:
        raise ValueError("地址必须是数字：%s" % text)
    if v < 0 or v > 65535:
        raise ValueError("地址超出范围 0-65535：%s" % text)
    return v


def parse_int(text, lo, hi, name):
    s = str(text).strip()
    if not s:
        raise ValueError("%s不能为空" % name)
    try:
        v = int(s, 0)
    except ValueError:
        raise ValueError("%s必须是数字：%s" % (name, text))
    if v < lo or v > hi:
        raise ValueError("%s超出范围 %d-%d：%s" % (name, lo, hi, text))
    return v


def type_qty(typ):
    """一个数据类型占几个寄存器。"""
    return 2 if str(typ).startswith("32") else 1


def _w(data):
    """寄存器原始字节 -> 字列表（大端）。"""
    return [be16(data[i:i + 2]) for i in range(0, len(data), 2)]


def _to_signed(v, bits):
    half = 1 << (bits - 1)
    return v - (1 << bits) if v >= half else v


def decode_regs(data, typ, order="ABCD"):
    """寄存器原始字节 -> 数值。"""
    words = _w(data)
    if not words:
        return 0
    t = str(typ)
    if t == "16位无符号":
        return words[0]
    if t == "16位有符号":
        return _to_signed(words[0], 16)
    if len(words) < 2:
        return 0
    if order == "CDAB":
        words = [words[1], words[0]]
    u = (words[0] << 16) | words[1]
    if t == "32位无符号":
        return u
    if t == "32位有符号":
        return _to_signed(u, 32)
    if t == "32位浮点":
        return struct.unpack(">f", struct.pack(">I", u))[0]
    return u


def encode_regs(text, typ, order="ABCD"):
    """数值文本 -> 寄存器字列表（1 或 2 个）。"""
    s = str(text).strip()
    if not s:
        raise ValueError("值不能为空")
    t = str(typ)
    if t == "16位无符号":
        v = int(s, 0)
        if v < 0 or v > 65535:
            raise ValueError("16 位无符号超出范围 0-65535：%s" % text)
        return [v]
    if t == "16位有符号":
        v = int(s, 0)
        if v < -32768 or v > 32767:
            raise ValueError("16 位有符号超出范围 -32768-32767：%s" % text)
        return [v & 0xFFFF]
    if t in ("32位无符号", "32位有符号"):
        v = int(s, 0)
        lo, hi = (-2147483648, 4294967295) if t == "32位无符号" else (-2147483648, 2147483647)
        if v < lo or v > hi:
            raise ValueError("%s 超出范围：%s" % (t, text))
        u = v & 0xFFFFFFFF
    else:  # 32位浮点
        u = struct.unpack(">I", struct.pack(">f", float(s)))[0]
    hi_w, lo_w = (u >> 16) & 0xFFFF, u & 0xFFFF
    return [lo_w, hi_w] if order == "CDAB" else [hi_w, lo_w]


def fmt_val(v):
    if isinstance(v, float):
        return "%.6g" % v
    return str(v)


def parse_bits_text(text):
    """'1100' / '1 1 0 0' / '0101' -> [1,1,0,0]"""
    s = str(text).replace(" ", "").replace(",", "")
    if not s:
        raise ValueError("值不能为空")
    out = []
    for ch in s:
        if ch not in "01":
            raise ValueError("线圈值只能是 0/1：%s" % text)
        out.append(int(ch))
    return out


def parse_units(text):
    """'1,2,5-8' -> {1,2,5,6,7,8}；空文本返回 None（表示不限）。"""
    s = str(text or "").replace(" ", ",").strip()
    if not s:
        return None
    out = set()
    for part in s.split(","):
        if not part:
            continue
        if "-" in part:
            a, b = part.split("-", 1)
            lo = parse_int(a, 0, 255, "Unit")
            hi = parse_int(b, 0, 255, "Unit")
            if lo > hi:
                raise ValueError("Unit 范围写反了：%s" % part)
            out.update(range(lo, hi + 1))
        else:
            out.add(parse_int(part, 0, 255, "Unit"))
    return out


# ---- PDU 组装（不含 MBAP、不含 CRC）

def pdu_read(fc, addr, qty):
    return bytes([fc]) + addr.to_bytes(2, "big") + qty.to_bytes(2, "big")


def pdu_write_coil(addr, on):
    return bytes([5]) + addr.to_bytes(2, "big") + (b"\xff\x00" if on else b"\x00\x00")


def pdu_write_reg(addr, val):
    return bytes([6]) + addr.to_bytes(2, "big") + (val & 0xFFFF).to_bytes(2, "big")


def pdu_write_multi(fc, addr, values):
    """fc 15: values 为 0/1 列表；fc 16: values 为字列表。"""
    if fc == 15:
        data = bytearray((len(values) + 7) // 8)
        for i, bit in enumerate(values):
            if bit:
                data[i // 8] |= 1 << (i % 8)
        data = bytes(data)
    else:
        data = b"".join((v & 0xFFFF).to_bytes(2, "big") for v in values)
    return (bytes([fc]) + addr.to_bytes(2, "big") + len(values).to_bytes(2, "big")
            + bytes([len(data)]) + data)


def mbap_pack(tid, unit, pdu):
    """MBAP 头 + PDU。长度字段 = Unit(1) + PDU。"""
    return (tid & 0xFFFF).to_bytes(2, "big") + b"\x00\x00" + (len(pdu) + 1).to_bytes(2, "big") + bytes([unit & 0xFF]) + pdu


def mbap_frame_len(buf):
    """根据 MBAP 长度字段算出整帧字节数（含 6 字节头）。buf 至少 6 字节。"""
    if len(buf) < 6:
        raise ValueError("MBAP 头不完整")
    return 6 + be16(buf[4:6])


def reply_frame_len(buf):
    """应答整帧长度；buf 为 MBAP 头前 7 字节（含 Unit）。"""
    return mbap_frame_len(buf)


def parse_reply(pdu):
    """解析应答 PDU。
    返回 (ok, payload, err)：
      读位  -> payload 是位列表（长度 = 字节数*8，调用方按 qty 截断）
      读字  -> payload 是原始字节
      写    -> payload 是 (addr, qty)
    """
    if len(pdu) < 2:
        return False, None, "应答过短"
    fc = pdu[0]
    if fc & 0x80:
        code = pdu[1]
        return False, None, "从站异常 %d：%s" % (code, EXC_TEXT.get(code, "未知异常"))
    if fc in (1, 2):
        bc = pdu[1]
        if len(pdu) < 2 + bc:
            return False, None, "应答字节数不符"
        bits = []
        for byte in pdu[2:2 + bc]:
            for k in range(8):
                bits.append((byte >> k) & 1)
        return True, bits, ""
    if fc in (3, 4):
        bc = pdu[1]
        if bc % 2 or len(pdu) < 2 + bc:
            return False, None, "应答字节数不符"
        return True, pdu[2:2 + bc], ""
    if fc in (5, 6, 15, 16):
        if len(pdu) < 5:
            return False, None, "应答过短"
        return True, (be16(pdu[1:3]), be16(pdu[3:5])), ""
    return False, None, "未知功能码 %d" % fc


def unit_qty(fc, typ, count_text):
    """按功能区/类型算出要读写多少个寄存器（或位）。"""
    if fc in (15, 16):
        raise ValueError("功能码 15/16 由值文本自动决定数量")
    if fc in (1, 2, 5):
        return 1
    return type_qty(typ)


# ---------------------------------------------------------------- 连接层

def recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("对端关闭了连接")
        buf += chunk
    return bytes(buf)


def recv_frame(sock):
    """读一整帧：先 6 字节 MBAP 头，再按长度字段读剩下的。"""
    head = recv_exact(sock, 6)
    total = 6 + be16(head[4:6])
    if total < 8 or total > 260:
        raise ValueError("MBAP 长度字段异常：%d" % total)
    return head + recv_exact(sock, total - 6)


class Link:
    """一个 IP:端口 的长连接（复用 socket，闲置由 LinkPool 断）。"""

    def __init__(self, ip, port):
        self.ip = ip
        self.port = port
        self.sock = None
        self.last = 0.0
        self.err = ""
        self.tid = int(time.time() * 1000) & 0xFFFF

    def connected(self):
        return self.sock is not None

    def close(self, why=""):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if why:
            self.err = why

    def next_tid(self):
        self.tid = (self.tid + 1) & 0xFFFF
        if self.tid == 0:
            self.tid = 1
        return self.tid

    def open(self, connect_timeout=2.0, reply_timeout=1.0):
        self.close()
        s = socket.create_connection((self.ip, self.port), timeout=connect_timeout)
        try:
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        s.settimeout(reply_timeout)
        self.sock = s
        self.last = time.time()
        self.err = ""


def transact(link, pdu, unit, timeout, log=None):
    """在已有连接上发一帧收一帧。
    返回 (ok, 应答PDU, 错误文字)；事务号不符的残留应答会被丢弃。"""
    if link.sock is None:
        return False, None, "连接未建立"
    tid = link.next_tid()
    frame_tx = mbap_pack(tid, unit, pdu)
    link.sock.settimeout(timeout)
    link.sock.sendall(frame_tx)
    link.last = time.time()
    if log is not None:
        log("TX", frame_tx)
    deadline = link.last + timeout
    while True:
        left = deadline - time.time()
        if left <= 0:
            return False, None, "超时无应答"
        link.sock.settimeout(left)
        try:
            frame = recv_frame(link.sock)
        except socket.timeout:
            return False, None, "超时无应答"
        if be16(frame[0:2]) != tid:
            continue                      # 上一次超时后残留的应答，丢掉继续读
        if be16(frame[2:4]) != 0:
            return False, None, "应答协议号不是 0"
        if frame[6] != (unit & 0xFF):
            continue
        if log is not None:
            log("RX", frame)
        return True, frame[7:], ""


def request(link, pdu, unit, timeout, connect_timeout=2.0, log=None):
    """发请求：没连接就建，断了就重连一次再试。"""
    last = "通信失败"
    for attempt in (0, 1):
        if link.sock is None:
            try:
                link.open(connect_timeout, timeout)
            except OSError as e:
                return False, None, "连接失败：%s" % e
        try:
            ok, reply, err = transact(link, pdu, unit, timeout, log)
        except (OSError, ConnectionError, ValueError) as e:
            link.close("通信中断：%s" % e)
            last = "通信中断：%s" % e
            continue
        if ok:
            return True, reply, ""
        if "超时" in err:
            link.close("超时")
        return False, None, err
    return False, None, last


def call(link, pdu, unit, timeout, connect_timeout=2.0, log=None):
    """发一帧并解析应答：返回 (ok, payload, err)，从站异常码也算失败。"""
    ok, reply, err = request(link, pdu, unit, timeout, connect_timeout, log)
    if not ok:
        return False, None, err
    return parse_reply(reply)


class LinkPool:
    """按 (IP, 端口) 管理长连接，闲置超时断开。"""

    def __init__(self, reply_timeout=1.0, connect_timeout=2.0, idle=30.0):
        self.reply_timeout = reply_timeout
        self.connect_timeout = connect_timeout
        self.idle = idle
        self.links = {}
        self.lock = threading.RLock()

    def key(self, ip, port):
        return "%s:%d" % (ip, port)

    def get(self, ip, port):
        k = self.key(ip, port)
        with self.lock:
            link = self.links.get(k)
            if link is None:
                link = Link(ip, port)
                self.links[k] = link
            return link

    def alive(self):
        with self.lock:
            return [k for k, v in self.links.items() if v.connected()]

    def close_all(self):
        with self.lock:
            for link in self.links.values():
                link.close()
            self.links.clear()

    def sweep(self):
        """关掉闲置超过 idle 秒的连接，返回关掉的个数。"""
        now = time.time()
        n = 0
        with self.lock:
            for link in self.links.values():
                if link.connected() and now - link.last > self.idle:
                    link.close("闲置断开")
                    n += 1
        return n


# ---------------------------------------------------------------- 从站数据区

class SlaveDevice:
    """从站数据区：四个稀疏字典，未写的地址读出来是 0。"""

    def __init__(self):
        self.lock = threading.RLock()
        self.regs4 = {}
        self.regs3 = {}
        self.coils0 = {}
        self.dis1 = {}
        self.stat = {"req": 0, "exc": 0, "bad": 0}

    def table(self, fc):
        return {3: self.regs4, 4: self.regs3, 1: self.coils0, 2: self.dis1}.get(fc)

    def zone_table(self, zone):
        return {"4x": self.regs4, "3x": self.regs3, "0x": self.coils0, "1x": self.dis1}[zone]

    def get(self, zone, addr):
        return self.zone_table(zone).get(addr, 0)

    def set(self, zone, addr, val):
        with self.lock:
            self.zone_table(zone)[addr] = val

    def clear(self):
        with self.lock:
            for d in (self.regs4, self.regs3, self.coils0, self.dis1):
                d.clear()

    def _fail(self, fc, code):
        self.stat["exc"] += 1
        return bytes([(fc | 0x80) & 0xFF, code])

    def handle(self, pdu):
        """处理一条请求 PDU，返回应答 PDU；坏帧返回 None（不回）。"""
        with self.lock:
            self.stat["req"] += 1
            if not pdu:
                self.stat["bad"] += 1
                return None
            return self._dispatch(pdu[0], pdu)

    def _dispatch(self, fc, pdu):
        if fc in (1, 2):
            if len(pdu) < 5:
                return self._fail(fc, 3)
            addr, qty = be16(pdu[1:3]), be16(pdu[3:5])
            if qty < 1 or qty > 2000:
                return self._fail(fc, 3)
            if addr + qty > SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            tab = self.table(fc)
            data = bytearray((qty + 7) // 8)
            for i in range(qty):
                if tab.get(addr + i, 0):
                    data[i // 8] |= 1 << (i % 8)
            return bytes([fc, len(data)]) + bytes(data)
        if fc in (3, 4):
            if len(pdu) < 5:
                return self._fail(fc, 3)
            addr, qty = be16(pdu[1:3]), be16(pdu[3:5])
            if qty < 1 or qty > 125:
                return self._fail(fc, 3)
            if addr + qty > SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            tab = self.table(fc)
            out = bytearray()
            for i in range(qty):
                out += (tab.get(addr + i, 0) & 0xFFFF).to_bytes(2, "big")
            return bytes([fc, len(out)]) + bytes(out)
        if fc == 5:
            if len(pdu) < 5:
                return self._fail(fc, 3)
            addr, val = be16(pdu[1:3]), be16(pdu[3:5])
            if val not in (0x0000, 0xFF00):
                return self._fail(fc, 3)
            if addr >= SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            self.coils0[addr] = 1 if val else 0
            return bytes(pdu[:5])
        if fc == 6:
            if len(pdu) < 5:
                return self._fail(fc, 3)
            addr, val = be16(pdu[1:3]), be16(pdu[3:5])
            if addr >= SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            self.regs4[addr] = val
            return bytes(pdu[:5])
        if fc == 15:
            if len(pdu) < 6:
                return self._fail(fc, 3)
            addr, qty, bc = be16(pdu[1:3]), be16(pdu[3:5]), pdu[5]
            if qty < 1 or qty > 1968 or bc != (qty + 7) // 8 or len(pdu) < 6 + bc:
                return self._fail(fc, 3)
            if addr + qty > SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            data = pdu[6:6 + bc]
            for i in range(qty):
                self.coils0[addr + i] = (data[i // 8] >> (i % 8)) & 1
            return bytes(pdu[:5])
        if fc == 16:
            if len(pdu) < 6:
                return self._fail(fc, 3)
            addr, qty, bc = be16(pdu[1:3]), be16(pdu[3:5]), pdu[5]
            if qty < 1 or qty > 123 or bc != qty * 2 or len(pdu) < 6 + bc:
                return self._fail(fc, 3)
            if addr + qty > SLAVE_REG_COUNT:
                return self._fail(fc, 2)
            data = pdu[6:6 + bc]
            for i in range(qty):
                self.regs4[addr + i] = be16(data[i * 2:i * 2 + 2])
            return bytes(pdu[:5])
        return self._fail(fc, 1)


class TcpSlaveServer:
    """Modbus TCP 从站（服务器）：监听端口，每个客户端连接一个线程。"""

    def __init__(self, device, on_log=None):
        self.dev = device
        self.on_log = on_log
        self.units = None          # None = 任意 Unit 都应答；否则只答应集合内的
        self.sock = None
        self.port = 0
        self.bind_ip = "0.0.0.0"
        self.running = False
        self.clients = set()
        self._th = None
        self.lock = threading.RLock()

    def start(self, bind_ip="0.0.0.0", port=502):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((bind_ip, port))
        s.listen(16)
        s.settimeout(0.4)
        self.sock = s
        self.bind_ip = bind_ip
        self.port = s.getsockname()[1]
        self.running = True
        self._th = threading.Thread(target=self._accept_loop, daemon=True)
        self._th.start()
        return self.port

    def stop(self):
        self.running = False
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        with self.lock:
            for c in list(self.clients):
                try:
                    c.close()
                except OSError:
                    pass
            self.clients.clear()

    def client_count(self):
        with self.lock:
            return len(self.clients)

    def _accept_loop(self):
        while self.running and self.sock is not None:
            try:
                conn, peer = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.settimeout(0.4)
            with self.lock:
                self.clients.add(conn)
            threading.Thread(target=self._serve, args=(conn, peer), daemon=True).start()

    def _log(self, direction, frame, peer):
        if self.on_log:
            try:
                self.on_log(direction, frame, peer)
            except Exception:
                pass

    def _serve(self, conn, peer):
        buf = bytearray()
        name = "%s:%d" % (peer[0], peer[1])
        try:
            while self.running:
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                buf += chunk
                while len(buf) >= 6:
                    total = 6 + be16(buf[4:6])
                    if total < 8 or total > 300:
                        self.dev.stat["bad"] += 1
                        buf.clear()
                        break
                    if len(buf) < total:
                        break
                    frame = bytes(buf[:total])
                    del buf[:total]
                    self._log("RX", frame, name)
                    if self.units is not None and frame[6] not in self.units:
                        continue          # 不在应答范围内：静默丢弃（像没这台设备）
                    reply = self.dev.handle(frame[7:])
                    if reply is None:
                        continue
                    resp = mbap_pack(be16(frame[0:2]), frame[6], reply)
                    try:
                        conn.sendall(resp)
                    except OSError:
                        return
                    self._log("TX", resp, name)
        finally:
            try:
                conn.close()
            except OSError:
                pass
            with self.lock:
                self.clients.discard(conn)


# ---------------------------------------------------------------- 界面

COLS = (
    ("chk", 30, "✓", "chk"),
    ("no", 34, "#", "no"),
    ("op", 44, "读写", "op"),
    ("ip", 148, "IP / 主机", "ip"),
    ("port", 58, "端口", "ent"),
    ("unit", 54, "Unit", "ent"),
    ("zone", 62, "区", "zone"),
    ("fc", 150, "功能码", "fc"),
    ("addr", 74, "地址", "ent"),
    ("type", 118, "数据类型", "type"),
    ("itv", 64, "间隔ms", "ent"),
    ("val", 130, "值 / 读结果", "ent"),
    ("status", 168, "状态", "lbl"),
)


def fc_label(fc):
    for zone in ZONES:
        for text, code in ZONE_ITEMS[zone]:
            if code == fc:
                return text
    return str(fc)


def fc_value(label):
    for zone in ZONES:
        for text, code in ZONE_ITEMS[zone]:
            if text == label:
                return code
    return 3


class App(tk.Tk):
    ROW_H = 27

    def __init__(self):
        super().__init__()
        self.title(APP_TITLE)
        self.cfg = {
            "ip": "127.0.0.1",
            "port": 502,
            "conn_ms": 2000,
            "reply_ms": 1000,
            "idle_s": 30,
            "unit": 1,
            "order": "ABCD",
            "interval": 500,
        }
        self.rows = []
        for i in range(8):
            self.rows.append(self.make_row(i))
        self.compare = {"ips": [], "addrs": [], "unit": 1}
        self.wrec = []
        self.rows_lock = threading.RLock()
        self.pool = LinkPool(1.0, 2.0, 30.0)
        self.msgq = queue.Queue()
        self.jobq = queue.Queue()
        self.stop_evt = threading.Event()
        self.poll_on = False
        self.busy = False
        self.tx = self.rx = self.err = 0
        self._syncing = False
        self._xguard = False
        self._log_lines = 0
        self._next_due = {}
        self._next_round = 0.0
        self.last_vals = {}
        self.scan_busy = False
        self.scan_found = []
        self.scan_cancel = threading.Event()
        self.slave_dev = SlaveDevice()
        self.slave_srv = None
        self.slave_cfg = {"bind": "0.0.0.0", "port": "502", "units": ""}
        self.row_vars = []
        self.col_w = [w for _, w, _, _ in COLS]
        self.total_w = sum(self.col_w)
        self.load_config()
        self._build()
        self.rebuild_table()
        self._fill_compare_boxes()
        self.var_poll.set(False)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        threading.Thread(target=self._net_loop, daemon=True).start()
        self.after(60, self._pump)

    # ---- 数据模型

    def make_row(self, i):
        return {
            "chk": i < 8,
            "ip": self.cfg["ip"],
            "port": str(self.cfg["port"]),
            "unit": str(self.cfg["unit"]),
            "zone": "4x",
            "fc": 3,
            "addr": str(i),
            "type": TYPE_LIST[0],
            "itv": "",
            "val": "",
            "status": "",
        }

    def snapshot(self):
        with self.rows_lock:
            return [dict(r) for r in self.rows]

    def row_cfg(self, row):
        """把一行文本配置解析成实际参数，出错抛 ValueError。"""
        ip = str(row.get("ip", "")).strip()
        if not ip:
            raise ValueError("IP 不能为空")
        port = parse_int(row.get("port", ""), 1, 65535, "端口")
        unit = parse_int(row.get("unit", ""), 0, 255, "Unit")
        fc = int(row.get("fc", 3))
        zone = row.get("zone", "4x")
        addr = parse_addr(row.get("addr", ""))
        typ = row.get("type", TYPE_LIST[0])
        return {"ip": ip, "port": port, "unit": unit, "zone": zone, "fc": fc,
                "addr": addr, "type": typ, "itv": row.get("itv", ""), "val": row.get("val", "")}

    # ---- 窗口

    def _build(self):
        sw = self.winfo_screenwidth()
        sh = self.winfo_screenheight()
        w = min(1280, max(960, sw - 60))
        h = min(940, max(600, sh - 130))
        self.geometry("%dx%d+%d+%d" % (w, h, max(0, (sw - w) // 2), max(0, (sh - h) // 3)))
        self.minsize(960, 560)
        style = ttk.Style(self)
        try:
            style.theme_use("vista")
        except tk.TclError:
            pass
        style.configure(".", font=FONT)
        self._build_netbar()
        self._build_tabs()
        self._build_log()
        self._build_status()

    def _build_netbar(self):
        bar = ttk.LabelFrame(self, text="网络 / 通信设置")
        bar.pack(fill="x", padx=6, pady=(6, 2))
        r1 = ttk.Frame(bar)
        r1.pack(fill="x", padx=6, pady=(5, 3))

        def lab(text):
            ttk.Label(r1, text=text).pack(side="left")

        def ent(var, width):
            e = ttk.Entry(r1, textvariable=var, width=width)
            e.pack(side="left", padx=(2, 12))
            return e

        self.var_ip = tk.StringVar(value=self.cfg["ip"])
        self.var_port = tk.StringVar(value=str(self.cfg["port"]))
        self.var_conn = tk.StringVar(value=str(self.cfg["conn_ms"]))
        self.var_reply = tk.StringVar(value=str(self.cfg["reply_ms"]))
        self.var_idle = tk.StringVar(value=str(self.cfg["idle_s"]))
        self.var_unit = tk.StringVar(value=str(self.cfg["unit"]))
        self.var_order = tk.StringVar(value=self.cfg["order"])

        lab("默认 IP")
        ent(self.var_ip, 16)
        lab("端口")
        ent(self.var_port, 7)
        lab("连接超时ms")
        ent(self.var_conn, 6)
        lab("应答超时ms")
        ent(self.var_reply, 6)
        lab("空闲断开s")
        ent(self.var_idle, 5)
        lab("默认Unit")
        ent(self.var_unit, 4)
        lab("字节序")
        ttk.Combobox(r1, textvariable=self.var_order, values=BYTE_ORDERS, width=6,
                     state="readonly").pack(side="left", padx=(2, 12))
        ttk.Button(r1, text="关闭全部连接", command=self.close_links).pack(side="left")
        ttk.Button(r1, text="应用到所有行", command=self.apply_net_all).pack(side="left", padx=(6, 0))

        r2 = ttk.Frame(bar)
        r2.pack(fill="x", padx=6, pady=(0, 5))
        ttk.Label(r2, foreground="#666666",
                  text="轮询表每一行都能单独填 IP / 端口 / Unit / 地址，可以同时轮询不同设备的不同地址，"
                       "也可以轮询不同设备的同一地址；地址填协议地址 0-65535。").pack(side="left")
        self._bind_net_vars()

    def _bind_net_vars(self):
        for var, key, conv in ((self.var_ip, "ip", str), (self.var_port, "port", int),
                               (self.var_conn, "conn_ms", int), (self.var_reply, "reply_ms", int),
                               (self.var_idle, "idle_s", int), (self.var_unit, "unit", int),
                               (self.var_order, "order", str)):
            var.trace_add("write", lambda *a, k=key, v=var, c=conv: self._net_set(k, v, c))

    def _net_set(self, key, var, conv):
        if self._syncing:
            return
        try:
            val = conv(var.get().strip())
        except (TypeError, ValueError):
            return
        self.cfg[key] = val
        if key in ("reply_ms", "conn_ms", "idle_s"):
            self.pool.reply_timeout = max(0.05, self.cfg["reply_ms"] / 1000.0)
            self.pool.connect_timeout = max(0.2, self.cfg["conn_ms"] / 1000.0)
            self.pool.idle = max(1.0, float(self.cfg["idle_s"]))

    def _build_tabs(self):
        self.vpan = ttk.PanedWindow(self, orient="vertical")
        self.vpan.pack(fill="both", expand=True, padx=6, pady=2)
        body = ttk.Frame(self.vpan)
        self.nb = ttk.Notebook(body)
        self.nb.pack(fill="both", expand=True)
        self.vpan.add(body, weight=4)
        self.frm_master = ttk.Frame(self.nb)
        self.frm_slave = ttk.Frame(self.nb)
        self.frm_compare = ttk.Frame(self.nb)
        self.frm_wrec = ttk.Frame(self.nb)
        self.nb.add(self.frm_master, text="  主机 / 轮询  ")
        self.nb.add(self.frm_slave, text="  从机模拟  ")
        self.nb.add(self.frm_compare, text="  多设备对比  ")
        self.nb.add(self.frm_wrec, text="  写记录  ")
        self._build_master(self.frm_master)
        self._build_slave(self.frm_slave)
        self._build_compare(self.frm_compare)
        self._build_wrec(self.frm_wrec)

    def _build_master(self, parent):
        tb = ttk.Frame(parent)
        tb.pack(fill="x", padx=4, pady=(5, 3))
        for text, cmd in (("加行", self.add_row), ("删行", self.del_rows), ("复制行", self.dup_rows),
                          ("清空表", self.clear_rows)):
            ttk.Button(tb, text=text, width=7, command=cmd).pack(side="left", padx=(0, 4))
        ttk.Separator(tb, orient="vertical").pack(side="left", fill="y", padx=6)
        for text, cmd in (("读全部", self.read_all), ("读选中", self.read_sel),
                          ("写全部", self.write_all), ("写选中", self.write_sel),
                          ("清空状态", self.clear_status)):
            ttk.Button(tb, text=text, width=8, command=cmd).pack(side="left", padx=(0, 4))
        ttk.Separator(tb, orient="vertical").pack(side="left", fill="y", padx=6)
        self.btn_scan = ttk.Button(tb, text="扫描 Unit", width=9, command=self.scan_units)
        self.btn_scan.pack(side="left")

        tb2 = ttk.Frame(parent)
        tb2.pack(fill="x", padx=4, pady=(0, 3))
        self.var_poll = tk.BooleanVar(value=False)
        ttk.Checkbutton(tb2, text="自动轮询", variable=self.var_poll,
                        command=self.on_poll_toggle).pack(side="left")
        ttk.Label(tb2, text="节奏").pack(side="left", padx=(12, 2))
        self.var_cadence = tk.StringVar(value="统一间隔")
        cbc = ttk.Combobox(tb2, textvariable=self.var_cadence, values=("统一间隔", "每行间隔"),
                           width=9, state="readonly")
        cbc.pack(side="left")
        ttk.Label(tb2, text="间隔ms").pack(side="left", padx=(10, 2))
        self.var_interval = tk.StringVar(value=str(self.cfg["interval"]))
        ttk.Combobox(tb2, textvariable=self.var_interval,
                     values=("200", "500", "1000", "2000", "5000"), width=7).pack(side="left")
        self.lbl_poll = ttk.Label(tb2, text="轮询：停止", foreground="#888888")
        self.lbl_poll.pack(side="left", padx=14)
        self.lbl_conn = ttk.Label(tb2, text="连接：0", foreground="#888888")
        self.lbl_conn.pack(side="left")
        self.cfg["cadence"] = "uniform"
        self.var_cadence.trace_add("write", lambda *a: self._cadence_changed())
        self.var_interval.trace_add("write", lambda *a: self._interval_changed())
        self._build_table(parent)

    def _build_table(self, parent):
        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        self.head = tk.Canvas(wrap, height=26, bg="#eaeaea", highlightthickness=0)
        self.head.grid(row=0, column=0, sticky="ew")
        tk.Label(wrap, text="", bg="#eaeaea").grid(row=0, column=1, sticky="ns")
        self.body = tk.Canvas(wrap, bg="white", highlightthickness=0)
        self.body.grid(row=1, column=0, sticky="nsew")
        self.vsb = ttk.Scrollbar(wrap, orient="vertical", command=self.body.yview)
        self.vsb.grid(row=1, column=1, sticky="ns")
        self.hsb = ttk.Scrollbar(wrap, orient="horizontal", command=self._on_hsb)
        self.hsb.grid(row=2, column=0, sticky="ew")
        wrap.rowconfigure(1, weight=1)
        wrap.columnconfigure(0, weight=1)
        self.inner = tk.Frame(self.body, bg="white")
        self.body.create_window((0, 0), window=self.inner, anchor="nw")
        self.body.configure(yscrollcommand=self.vsb.set, xscrollcommand=self._body_scrolled)
        self.head.configure(xscrollcommand=self._head_scrolled)
        x = 0
        for key, w, label, kind in COLS:
            self.head.create_text(x + w // 2, 13, text=label, font=FONT)
            self.head.create_line(x, 0, x, 26, fill="#cfcfcf")
            x += w
        self.head.create_line(self.total_w - 1, 0, self.total_w - 1, 26, fill="#cfcfcf")
        self.head.configure(scrollregion=(0, 0, self.total_w, 26))
        self.body.bind("<Enter>", lambda e: self.bind_all("<MouseWheel>", self._on_wheel))
        self.body.bind("<Leave>", lambda e: self.unbind_all("<MouseWheel>"))

    def _body_scrolled(self, first, last):
        if self._xguard:
            return
        self._xguard = True
        try:
            self.hsb.set(first, last)
            self.head.xview_moveto(first)
        finally:
            self._xguard = False

    def _head_scrolled(self, first, last):
        if self._xguard:
            return
        self._xguard = True
        try:
            self.hsb.set(first, last)
            self.body.xview_moveto(first)
        finally:
            self._xguard = False

    def _on_hsb(self, *args):
        self._xguard = True
        try:
            self.body.xview(*args)
            self.head.xview(*args)
        finally:
            self._xguard = False

    def _on_wheel(self, event):
        self.body.yview_scroll(int(-1 * (event.delta / 120)), "units")

    def _build_log(self):
        box = ttk.LabelFrame(self.vpan, text="报文日志")
        self.vpan.add(box, weight=1)
        tb = ttk.Frame(box)
        tb.pack(fill="x", padx=4, pady=(4, 2))
        ttk.Button(tb, text="清空日志", width=9, command=self.clear_log).pack(side="left")
        ttk.Button(tb, text="导出日志", width=9, command=self.export_log).pack(side="left", padx=4)
        self.var_log = tk.BooleanVar(value=True)
        ttk.Checkbutton(tb, text="记录日志", variable=self.var_log).pack(side="left", padx=6)
        self.var_hex = tk.BooleanVar(value=True)
        ttk.Checkbutton(tb, text="十六进制", variable=self.var_hex).pack(side="left")
        ttk.Label(tb, foreground="#888888",
                  text="    每行格式：时间 方向 目标 报文").pack(side="left")
        wrap = ttk.Frame(box)
        wrap.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        self.logtxt = tk.Text(wrap, height=8, font=FONT_MONO, wrap="none", bg="#fbfbfb",
                              relief="solid", bd=1)
        sb = ttk.Scrollbar(wrap, orient="vertical", command=self.logtxt.yview)
        self.logtxt.configure(yscrollcommand=sb.set)
        self.logtxt.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.logtxt.tag_configure("tx", foreground="#0b5cad")
        self.logtxt.tag_configure("rx", foreground="#1a7f37")
        self.logtxt.tag_configure("err", foreground="#c62828")

    def _build_status(self):
        bar = ttk.Frame(self)
        bar.pack(fill="x", side="bottom")
        self.lbl_status = ttk.Label(bar, text="就绪", foreground="#333333")
        self.lbl_status.pack(side="left", padx=8, pady=3)
        self.lbl_cnt = ttk.Label(bar, text="发送 0 / 接收 0 / 失败 0", foreground="#666666")
        self.lbl_cnt.pack(side="right", padx=8, pady=3)

    # ---- 表格构建

    def rebuild_table(self):
        for w in self.inner.winfo_children():
            w.destroy()
        self.row_vars = []
        for i, row in enumerate(self.rows):
            self._build_row(i, row)
        h = max(1, len(self.rows)) * self.ROW_H
        self.inner.configure(height=h, width=self.total_w)
        self.body.configure(scrollregion=(0, 0, self.total_w, h))

    def _build_row(self, i, row):
        y = i * self.ROW_H
        rv = {}
        self.row_vars.append(rv)
        x = 0
        widths = self.col_w

        # ✓ 勾选
        w = widths[0]
        v = tk.BooleanVar(value=bool(row["chk"]))
        tk.Checkbutton(self.inner, variable=v, bg="white", activebackground="white",
                       command=lambda i=i: self._chk_changed(i)).place(x=x + 4, y=y + 2,
                                                                      width=22, height=22)
        v.trace_add("write", lambda *a, i=i, v=v: self._chk_model(i, v))
        rv["chk"] = v
        x += w

        # #
        tk.Label(self.inner, text=str(i + 1), bg="white", fg="#777777",
                 font=FONT).place(x=x, y=y + 4, width=widths[1])
        x += widths[1]

        # 读写
        rv["op"] = tk.Label(self.inner, text="读" if row["fc"] not in WRITE_FCS else "写",
                            bg="white", fg="#0b5cad" if row["fc"] not in WRITE_FCS else "#b26a00",
                            font=FONT)
        rv["op"].place(x=x, y=y + 4, width=widths[2])
        x += widths[2]

        # IP
        v = tk.StringVar(value=str(row["ip"]))
        cb = ttk.Combobox(self.inner, textvariable=v, values=self.ip_choices())
        cb.place(x=x + 2, y=y + 3, width=widths[3] - 4, height=22)
        cb.bind("<<ComboboxSelected>>", lambda e, i=i: self._model_from_var(i, "ip", "ip"))
        cb.bind("<FocusOut>", lambda e, i=i: self._model_from_var(i, "ip", "ip"))
        rv["ip"] = v
        rv["ip_w"] = cb
        x += widths[3]

        # 端口 / Unit —— 普通输入框
        for key, idx in (("port", 4), ("unit", 5)):
            v = tk.StringVar(value=str(row[key]))
            e = ttk.Entry(self.inner, textvariable=v, font=FONT)
            e.place(x=x + 2, y=y + 3, width=widths[idx] - 4, height=22)
            e.bind("<FocusOut>", lambda ev, i=i, k=key: self._model_from_var(i, k, k))
            e.bind("<Return>", lambda ev, i=i, k=key: self._model_from_var(i, k, k))
            v.trace_add("write", lambda *a, i=i, k=key: self._model_from_var(i, k, k))
            rv[key] = v
            x += widths[idx]

        # 区
        v = tk.StringVar(value=row["zone"])
        cb = ttk.Combobox(self.inner, textvariable=v, values=ZONES, state="readonly",
                          width=5, font=FONT)
        cb.place(x=x + 2, y=y + 3, width=widths[6] - 4, height=22)
        cb.bind("<<ComboboxSelected>>", lambda e, i=i: self._zone_changed(i))
        rv["zone"] = v
        rv["zone_w"] = cb
        x += widths[6]

        # 功能码
        fc_items = [t for t, _ in ZONE_ITEMS[row["zone"]]]
        v = tk.StringVar(value=fc_label(row["fc"]))
        cb = ttk.Combobox(self.inner, textvariable=v, values=fc_items, state="readonly",
                          width=14, font=FONT)
        cb.place(x=x + 2, y=y + 3, width=widths[7] - 4, height=22)
        cb.bind("<<ComboboxSelected>>", lambda e, i=i: self._fc_changed(i))
        rv["fc"] = v
        rv["fc_w"] = cb
        x += widths[7]

        # 地址
        v = tk.StringVar(value=str(row["addr"]))
        e = ttk.Entry(self.inner, textvariable=v, font=FONT)
        e.place(x=x + 2, y=y + 3, width=widths[8] - 4, height=22)
        e.bind("<FocusOut>", lambda ev, i=i: self._model_from_var(i, "addr", "addr"))
        e.bind("<Return>", lambda ev, i=i: self._model_from_var(i, "addr", "addr"))
        v.trace_add("write", lambda *a, i=i: self._model_from_var(i, "addr", "addr"))
        rv["addr"] = v
        x += widths[8]

        # 数据类型
        tvals = (COIL_TYPE,) if row["zone"] in ("0x", "1x") else TYPE_LIST
        v = tk.StringVar(value=row["type"])
        cb = ttk.Combobox(self.inner, textvariable=v, values=tvals, state="readonly",
                          width=11, font=FONT)
        cb.place(x=x + 2, y=y + 3, width=widths[9] - 4, height=22)
        cb.bind("<<ComboboxSelected>>", lambda e, i=i: self._model_from_var(i, "type", "type"))
        rv["type"] = v
        rv["type_w"] = cb
        x += widths[9]

        # 间隔ms
        v = tk.StringVar(value=str(row["itv"]))
        e = ttk.Entry(self.inner, textvariable=v, font=FONT)
        e.place(x=x + 2, y=y + 3, width=widths[10] - 4, height=22)
        e.bind("<FocusOut>", lambda ev, i=i: self._model_from_var(i, "itv", "itv"))
        e.bind("<Return>", lambda ev, i=i: self._model_from_var(i, "itv", "itv"))
        v.trace_add("write", lambda *a, i=i: self._model_from_var(i, "itv", "itv"))
        rv["itv"] = v
        x += widths[10]

        # 值 / 读结果
        v = tk.StringVar(value=str(row["val"]))
        e = ttk.Entry(self.inner, textvariable=v, font=FONT_MONO)
        e.place(x=x + 2, y=y + 3, width=widths[11] - 4, height=22)
        v.trace_add("write", lambda *a, i=i: self._model_from_var(i, "val", "val"))
        rv["val"] = v
        rv["val_w"] = e
        x += widths[11]

        # 状态
        lbl = tk.Label(self.inner, text=str(row.get("status", "")), bg="white",
                       fg="#888888", anchor="w", font=FONT)
        lbl.place(x=x + 4, y=y + 4, width=widths[12] - 6)
        rv["status"] = lbl
        rv["status_txt"] = row.get("status", "")

    def ip_choices(self):
        ips = []
        for r in self.rows:
            ip = str(r.get("ip", "")).strip()
            if ip and ip not in ips:
                ips.append(ip)
        if self.cfg["ip"] not in ips:
            ips.insert(0, self.cfg["ip"])
        return ips

    # ---- 模型同步

    def _chk_changed(self, i):
        pass

    def _chk_model(self, i, var):
        if self._syncing:
            return
        with self.rows_lock:
            if i < len(self.rows):
                self.rows[i]["chk"] = bool(var.get())

    def _model_from_var(self, i, var_key, key):
        if self._syncing:
            return
        var = self.row_vars[i].get(var_key)
        if var is None:
            return
        with self.rows_lock:
            if i < len(self.rows):
                self.rows[i][key] = var.get()

    def _zone_changed(self, i):
        if self._syncing:
            return
        zone = self.row_vars[i]["zone"].get()
        with self.rows_lock:
            if i >= len(self.rows):
                return
            row = self.rows[i]
            row["zone"] = zone
            codes = [c for _, c in ZONE_ITEMS[zone]]
            if row["fc"] not in codes:
                row["fc"] = codes[0]
            if zone in ("0x", "1x"):
                row["type"] = COIL_TYPE
            elif row["type"] == COIL_TYPE:
                row["type"] = TYPE_LIST[0]
            fc, typ = row["fc"], row["type"]
        self._syncing = True
        try:
            self.row_vars[i]["fc_w"].configure(values=[t for t, _ in ZONE_ITEMS[zone]])
            self.row_vars[i]["fc"].set(fc_label(fc))
            self.row_vars[i]["type_w"].configure(
                values=(COIL_TYPE,) if zone in ("0x", "1x") else TYPE_LIST)
            self.row_vars[i]["type"].set(typ)
            self._update_op(i)
        finally:
            self._syncing = False

    def _fc_changed(self, i):
        if self._syncing:
            return
        fc = fc_value(self.row_vars[i]["fc"].get())
        with self.rows_lock:
            if i < len(self.rows):
                self.rows[i]["fc"] = fc
        self._update_op(i)

    def _update_op(self, i):
        rv = self.row_vars[i]
        with self.rows_lock:
            fc = self.rows[i]["fc"] if i < len(self.rows) else 3
        rv["op"].configure(text="写" if fc in WRITE_FCS else "读",
                           fg="#b26a00" if fc in WRITE_FCS else "#0b5cad")

    # ---- 从机模拟页

    def _build_slave(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x", padx=6, pady=(6, 4))
        ttk.Label(top, text="监听地址").pack(side="left")
        self.var_bind = tk.StringVar(value=self.slave_cfg["bind"])
        ttk.Entry(top, textvariable=self.var_bind, width=14).pack(side="left", padx=(2, 10))
        ttk.Label(top, text="端口").pack(side="left")
        self.var_slave_port = tk.StringVar(value=self.slave_cfg["port"])
        ttk.Entry(top, textvariable=self.var_slave_port, width=7).pack(side="left", padx=(2, 10))
        ttk.Label(top, text="应答 Unit").pack(side="left")
        self.var_sl_units = tk.StringVar(value=self.slave_cfg["units"])
        ttk.Entry(top, textvariable=self.var_sl_units, width=14).pack(side="left", padx=(2, 10))
        self.btn_slave = ttk.Button(top, text="启动服务", width=10, command=self.toggle_slave)
        self.btn_slave.pack(side="left")
        self.lbl_slave = ttk.Label(top, text="未启动", foreground="#888888")
        self.lbl_slave.pack(side="left", padx=10)
        ttk.Button(top, text="清空数据区", command=self.clear_slave_data).pack(side="left")
        ttk.Label(top, foreground="#666666",
                  text="    应答 Unit 留空=全部；可写 1 / 1,2 / 1-8").pack(side="left")

        mid = ttk.Frame(parent)
        mid.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        b1 = ttk.LabelFrame(mid, text="数据区编辑")
        b1.pack(side="left", fill="y", padx=(0, 8))
        r1 = ttk.Frame(b1)
        r1.pack(fill="x", padx=6, pady=(6, 3))
        ttk.Label(r1, text="区").pack(side="left")
        self.var_sl_zone = tk.StringVar(value="4x")
        ttk.Combobox(r1, textvariable=self.var_sl_zone, values=ZONES, width=5,
                     state="readonly").pack(side="left", padx=(2, 8))
        ttk.Label(r1, text="地址").pack(side="left")
        self.var_sl_addr = tk.StringVar(value="0")
        ttk.Entry(r1, textvariable=self.var_sl_addr, width=8).pack(side="left", padx=(2, 8))
        ttk.Label(r1, text="值").pack(side="left")
        self.var_sl_val = tk.StringVar(value="0")
        ttk.Entry(r1, textvariable=self.var_sl_val, width=12).pack(side="left", padx=2)
        r2 = ttk.Frame(b1)
        r2.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Button(r2, text="写入该点", width=10, command=self.slave_set_point).pack(side="left")
        ttk.Button(r2, text="读出该点", width=10, command=self.slave_get_point).pack(side="left", padx=4)
        r3 = ttk.Frame(b1)
        r3.pack(fill="x", padx=6, pady=(0, 3))
        ttk.Label(r3, text="起始").pack(side="left")
        self.var_sl_start = tk.StringVar(value="0")
        ttk.Entry(r3, textvariable=self.var_sl_start, width=7).pack(side="left", padx=2)
        ttk.Label(r3, text="数量").pack(side="left")
        self.var_sl_count = tk.StringVar(value="10")
        ttk.Entry(r3, textvariable=self.var_sl_count, width=6).pack(side="left", padx=2)
        r4 = ttk.Frame(b1)
        r4.pack(fill="x", padx=6, pady=(0, 8))
        ttk.Button(r4, text="填测试值", width=9, command=lambda: self.slave_fill(True)).pack(side="left")
        ttk.Button(r4, text="清零", width=7, command=lambda: self.slave_fill(False)).pack(side="left", padx=4)
        ttk.Button(r4, text="查看一段", width=9, command=self.slave_view).pack(side="left")

        b2 = ttk.LabelFrame(mid, text="数据区预览")
        b2.pack(side="left", fill="both", expand=True)
        self.slave_txt = tk.Text(b2, font=FONT_MONO, wrap="none", bg="#fbfbfb",
                                 relief="solid", bd=1)
        sb = ttk.Scrollbar(b2, orient="vertical", command=self.slave_txt.yview)
        self.slave_txt.configure(yscrollcommand=sb.set)
        self.slave_txt.pack(side="left", fill="both", expand=True, padx=(4, 0), pady=4)
        sb.pack(side="right", fill="y", pady=4, padx=(0, 4))

    def _slave_log(self, direction, frame, peer):
        self.msgq.put(("log", direction, frame, "从站 " + peer))

    def _slave_tick(self):
        if self.slave_srv is None:
            return
        self.lbl_slave.configure(
            text="监听 %s:%d（%d 个连接）" % (self.slave_srv.bind_ip, self.slave_srv.port,
                                             self.slave_srv.client_count()))
        self.after(1000, self._slave_tick)

    def toggle_slave(self):
        if self.slave_srv is not None:
            self.slave_srv.stop()
            self.slave_srv = None
            self.btn_slave.configure(text="启动服务")
            self.lbl_slave.configure(text="未启动", foreground="#888888")
            return
        try:
            bind_ip = self.var_bind.get().strip() or "0.0.0.0"
            port = parse_int(self.var_slave_port.get(), 1, 65535, "端口")
            units = parse_units(self.var_sl_units.get())
            srv = TcpSlaveServer(self.slave_dev, on_log=self._slave_log)
            srv.units = units
            srv.start(bind_ip, port)
        except OSError as e:
            messagebox.showerror(APP_TITLE, "启动失败：%s\n端口可能被占用，换一个再试。" % e)
            return
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.slave_srv = srv
        self.btn_slave.configure(text="停止服务")
        self.lbl_slave.configure(text="监听 %s:%d" % (srv.bind_ip, srv.port),
                                 foreground="#1a7f37")
        self.after(1000, self._slave_tick)

    def clear_slave_data(self):
        self.slave_dev.clear()
        self.slave_txt.delete("1.0", "end")
        self.lbl_status.configure(text="从站数据区已清空")

    def _slave_point(self):
        zone = self.var_sl_zone.get()
        addr = parse_addr(self.var_sl_addr.get())
        return zone, addr

    def slave_set_point(self):
        try:
            zone, addr = self._slave_point()
            text = self.var_sl_val.get().strip()
            if zone in ("0x", "1x"):
                bits = parse_bits_text(text)
                if len(bits) != 1:
                    raise ValueError("线圈只能填 0 或 1")
                val = bits[0]
            else:
                val = parse_int(text, 0, 65535, "寄存器值")
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.slave_dev.set(zone, addr, val)
        self.lbl_status.configure(text="从站 %s[%d] = %s" % (zone, addr, val))

    def slave_get_point(self):
        try:
            zone, addr = self._slave_point()
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.var_sl_val.set(str(self.slave_dev.get(zone, addr)))
        self.lbl_status.configure(text="从站 %s[%d] = %s" % (zone, addr, self.var_sl_val.get()))

    def slave_fill(self, reset):
        try:
            zone = self.var_sl_zone.get()
            start = parse_addr(self.var_sl_start.get())
            count = parse_int(self.var_sl_count.get(), 1, 5000, "数量")
            if start + count > SLAVE_REG_COUNT:
                raise ValueError("起始 + 数量超出 65536")
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        for i in range(count):
            self.slave_dev.set(zone, start + i, (i + 1) if reset else 0)
        self.lbl_status.configure(text="从站 %s 已%s %d 个点" % (zone, "填入测试值" if reset else "清零", count))
        self.slave_view()

    def slave_view(self):
        try:
            zone = self.var_sl_zone.get()
            start = parse_addr(self.var_sl_start.get())
            count = parse_int(self.var_sl_count.get(), 1, 5000, "数量")
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.slave_txt.delete("1.0", "end")
        lines = []
        for i in range(count):
            a = start + i
            lines.append("%5d : %s" % (a, self.slave_dev.get(zone, a)))
        self.slave_txt.insert("1.0", "\n".join(lines))

    # ---- 多设备对比页

    def _build_compare(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x", padx=6, pady=(6, 3))
        ttk.Label(top, text="设备 IP 列表（一行一个）").pack(side="left")
        self.cmp_ips_txt = tk.Text(top, height=3, width=30, font=FONT, wrap="none")
        self.cmp_ips_txt.pack(side="left", padx=4, pady=2)
        ttk.Label(top, text="端口").pack(side="left")
        self.var_cmp_port = tk.StringVar(value="502")
        ttk.Entry(top, textvariable=self.var_cmp_port, width=7).pack(side="left", padx=(2, 8))
        ttk.Label(top, text="Unit").pack(side="left")
        self.var_cmp_unit = tk.StringVar(value="1")
        ttk.Entry(top, textvariable=self.var_cmp_unit, width=4).pack(side="left", padx=(2, 8))
        ttk.Button(top, text="采集一次", command=self.compare_run).pack(side="left")
        self.var_cmp_follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="跟随轮询刷新", variable=self.var_cmp_follow).pack(side="left", padx=8)

        top2 = ttk.Frame(parent)
        top2.pack(fill="x", padx=6, pady=(0, 4))
        ttk.Label(top2, text="地址列表（一条一列）").pack(side="left")
        self.cmp_addrs_txt = tk.Text(top2, height=3, width=38, font=FONT, wrap="none")
        self.cmp_addrs_txt.pack(side="left", padx=4, pady=2)
        ttk.Label(top2, text="区").pack(side="left")
        self.var_cmp_zone = tk.StringVar(value="4x")
        ttk.Combobox(top2, textvariable=self.var_cmp_zone, values=ZONES, width=5,
                     state="readonly").pack(side="left", padx=2)
        ttk.Label(top2, text="类型").pack(side="left")
        self.var_cmp_type = tk.StringVar(value=TYPE_LIST[0])
        ttk.Combobox(top2, textvariable=self.var_cmp_type, values=TYPE_LIST, width=11,
                     state="readonly").pack(side="left", padx=2)
        ttk.Button(top2, text="按轮询表生成", command=self.compare_from_rows).pack(side="left", padx=8)

        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        self.cmp_canvas = tk.Canvas(wrap, bg="white", highlightthickness=0)
        vs = ttk.Scrollbar(wrap, orient="vertical", command=self.cmp_canvas.yview)
        hs = ttk.Scrollbar(wrap, orient="horizontal", command=self.cmp_canvas.xview)
        self.cmp_canvas.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        self.cmp_canvas.grid(row=0, column=0, sticky="nsew")
        vs.grid(row=0, column=1, sticky="ns")
        hs.grid(row=1, column=0, sticky="ew")
        wrap.rowconfigure(0, weight=1)
        wrap.columnconfigure(0, weight=1)
        self.cmp_inner = tk.Frame(self.cmp_canvas, bg="white")
        self.cmp_canvas.create_window((0, 0), window=self.cmp_inner, anchor="nw")
        self.cmp_cells = {}
        self.cmp_vals = {}

    def _cmp_get(self, w):
        return w.get("1.0", "end-1c")

    def _cmp_set(self, w, s):
        w.delete("1.0", "end")
        if s:
            w.insert("1.0", s)

    def _fill_compare_boxes(self):
        self._cmp_set(self.cmp_ips_txt, "\n".join(self.compare.get("ips") or []))
        self._cmp_set(self.cmp_addrs_txt, "\n".join(self.compare.get("addrs") or []))
        self.var_cmp_unit.set(str(self.compare.get("unit", 1) or 1))
        self.var_cmp_port.set(str(self.cfg["port"]))
        self._rebuild_compare_grid()

    def compare_from_rows(self):
        ips, addrs = [], []
        for r in self.snapshot():
            ip = str(r.get("ip", "")).strip()
            if ip and ip not in ips:
                ips.append(ip)
            a = str(r.get("addr", "")).strip()
            if a and a not in addrs:
                addrs.append(a)
        self._cmp_set(self.cmp_ips_txt, "\n".join(ips))
        self._cmp_set(self.cmp_addrs_txt, "\n".join(addrs))

    def compare_parse(self):
        ips = [s.strip() for s in self._cmp_get(self.cmp_ips_txt).replace("，", "\n").replace(";", "\n")
               .replace(",", "\n").replace(" ", "\n").split("\n") if s.strip()]
        addrs = [s.strip() for s in self._cmp_get(self.cmp_addrs_txt).replace("，", "\n")
                 .replace(";", "\n").replace(",", "\n").replace(" ", "\n").split("\n") if s.strip()]
        port = parse_int(self.var_cmp_port.get(), 1, 65535, "端口")
        unit = parse_int(self.var_cmp_unit.get(), 0, 255, "Unit")
        zone = self.var_cmp_zone.get()
        typ = self.var_cmp_type.get()
        if not ips:
            raise ValueError("IP 列表不能为空")
        if not addrs:
            raise ValueError("地址列表不能为空")
        return ips, [str(parse_addr(a)) for a in addrs], port, unit, zone, typ

    def _rebuild_compare_grid(self):
        for w in self.cmp_inner.winfo_children():
            w.destroy()
        self.cmp_cells = {}
        self.cmp_vals = {}
        ips = self.compare.get("ips") or []
        addrs = self.compare.get("addrs") or []
        if not ips or not addrs:
            tk.Label(self.cmp_inner, bg="white", fg="#888888", font=FONT,
                     text="填好 IP 列表和地址列表后点「采集一次」；同一列里数值不一致会自动标红。"
                     ).place(x=10, y=12)
            self.cmp_inner.configure(width=700, height=60)
            self.cmp_canvas.configure(scrollregion=(0, 0, 700, 60))
            return
        cw0, cw, rh = 150, 120, 26
        tk.Label(self.cmp_inner, text="IP \\ 地址", bg="#eaeaea", font=FONT,
                 relief="solid", bd=1).place(x=0, y=0, width=cw0, height=rh)
        for j, a in enumerate(addrs):
            tk.Label(self.cmp_inner, text=str(a), bg="#eaeaea", font=FONT,
                     relief="solid", bd=1).place(x=cw0 + j * cw, y=0, width=cw, height=rh)
        for k, ip in enumerate(ips):
            y = rh + k * rh
            tk.Label(self.cmp_inner, text=ip, bg="#f7f7f7", font=FONT, anchor="w",
                     relief="solid", bd=1).place(x=0, y=y, width=cw0, height=rh)
            for j, a in enumerate(addrs):
                lbl = tk.Label(self.cmp_inner, text="-", bg="white", font=FONT_MONO,
                               relief="solid", bd=1)
                lbl.place(x=cw0 + j * cw, y=y, width=cw, height=rh)
                self.cmp_cells[(ip, str(a))] = lbl
        w = cw0 + len(addrs) * cw
        h = rh + len(ips) * rh
        self.cmp_inner.configure(width=w, height=h)
        self.cmp_canvas.configure(scrollregion=(0, 0, w, h))

    def compare_run(self):
        try:
            ips, addrs, port, unit, zone, typ = self.compare_parse()
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.compare = {"ips": ips, "addrs": addrs, "unit": unit}
        self._rebuild_compare_grid()
        for ip in ips:
            for a in addrs:
                self.jobq.put({"op": "cmp", "cfg": {"ip": ip, "port": port, "unit": unit,
                                                    "zone": zone, "type": typ,
                                                    "addr": int(a)}})
        self.lbl_status.configure(text="对比采集：%d 台 × %d 个地址" % (len(ips), len(addrs)))

    def _set_cmp(self, ip, addr, text, ok):
        key = (ip, str(addr))
        lbl = self.cmp_cells.get(key)
        if lbl is None:
            return
        self.cmp_vals[key] = (text, ok)
        lbl.configure(text=text, fg="#1a7f37" if ok else "#c62828")
        self._cmp_recolor(str(addr))

    def _cmp_recolor(self, addr):
        vals = [v[0] for (ip, a), v in self.cmp_vals.items() if a == addr and v[1]]
        bad = len(set(vals)) > 1
        for (ip, a), lbl in self.cmp_cells.items():
            if a != addr:
                continue
            v = self.cmp_vals.get((ip, a))
            if v is None:
                continue
            lbl.configure(bg="#ffecec" if bad else "white",
                          fg="#c62828" if bad else ("#1a7f37" if v[1] else "#c62828"))

    # ---- 写记录页

    def _build_wrec(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x", padx=6, pady=(6, 4))
        ttk.Button(top, text="清空记录", width=9, command=self.clear_wrec).pack(side="left")
        ttk.Label(top, foreground="#666666", text="    每次成功写入都记一行").pack(side="left")
        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        cols = ("t", "ip", "unit", "zone", "addr", "fc", "val", "res")
        heads = ("时间", "IP", "Unit", "区", "地址", "功能码", "值", "结果")
        widths = (92, 150, 52, 48, 66, 112, 130, 200)
        self.wrec_tv = ttk.Treeview(wrap, columns=cols, show="headings", height=10)
        for c, h, w in zip(cols, heads, widths):
            self.wrec_tv.heading(c, text=h)
            self.wrec_tv.column(c, width=w, anchor="w")
        vs = ttk.Scrollbar(wrap, orient="vertical", command=self.wrec_tv.yview)
        self.wrec_tv.configure(yscrollcommand=vs.set)
        self.wrec_tv.pack(side="left", fill="both", expand=True)
        vs.pack(side="right", fill="y")

    def _wrec_add(self, rec):
        self.wrec.insert(0, rec)
        if len(self.wrec) > 500:
            self.wrec = self.wrec[:500]
        self.wrec_tv.insert("", 0, values=(rec["t"], rec["ip"], rec["unit"], rec["zone"],
                                           rec["addr"], rec["fc"], rec["val"], rec["res"]))
        kids = self.wrec_tv.get_children()
        if len(kids) > 500:
            self.wrec_tv.delete(kids[-1])

    def clear_wrec(self):
        self.wrec = []
        for k in self.wrec_tv.get_children():
            self.wrec_tv.delete(k)

    # ---- 表格增删

    def add_row(self):
        with self.rows_lock:
            base = dict(self.rows[-1]) if self.rows else self.make_row(0)
            r = dict(base)
            r["ip"] = base.get("ip") or self.var_ip.get().strip()
            try:
                r["addr"] = str(min(65535, parse_addr(base.get("addr", "0")) + 1))
            except ValueError:
                r["addr"] = "0"
            r["chk"] = True
            r["status"] = ""
            r["val"] = ""
            self.rows.append(r)
        self.rebuild_table()

    def del_rows(self):
        with self.rows_lock:
            keep = [r for i, r in enumerate(self.rows) if not r.get("chk")]
            if len(keep) == len(self.rows):
                if not self.rows:
                    return
                keep = self.rows[:-1]
            if not keep:
                keep = [self.make_row(0)]
            self.rows = [dict(r, chk=(i < 8)) for i, r in enumerate(keep)]
        self.rebuild_table()

    def dup_rows(self):
        with self.rows_lock:
            add = [dict(r, status="") for r in self.rows if r.get("chk")]
            self.rows.extend(add)
        self.rebuild_table()

    def clear_rows(self):
        with self.rows_lock:
            self.rows = [self.make_row(0)]
            self.rows[0]["chk"] = True
        self.rebuild_table()

    def apply_net_all(self):
        try:
            ip = self.var_ip.get().strip()
            port = str(parse_int(self.var_port.get(), 1, 65535, "端口"))
            unit = str(parse_int(self.var_unit.get(), 0, 255, "Unit"))
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        with self.rows_lock:
            for r in self.rows:
                r["ip"] = ip
                r["port"] = port
                r["unit"] = unit
        self.rebuild_table()
        self.lbl_status.configure(text="已把 %s:%s Unit %s 应用到所有行" % (ip, port, unit))

    def close_links(self):
        self.pool.close_all()
        self.lbl_conn.configure(text="连接：0")
        self.lbl_status.configure(text="已关闭全部连接")

    def clear_status(self):
        with self.rows_lock:
            for i, r in enumerate(self.rows):
                r["status"] = ""
                if i < len(self.row_vars):
                    self.row_vars[i]["status"].configure(text="", fg="#888888")

    # ---- 读写入口

    def checked(self):
        with self.rows_lock:
            return [i for i, r in enumerate(self.rows) if r.get("chk")]

    def selected(self):
        return list(self.checked())

    def _enqueue(self, idxes, kind):
        rows = self.snapshot()
        n = 0
        for i in idxes:
            if i >= len(rows):
                continue
            self.jobq.put({"op": kind, "i": i, "row": rows[i]})
            n += 1
        return n

    def read_all(self):
        with self.rows_lock:
            idx = list(range(len(self.rows)))
        self._enqueue(idx, "read")

    def read_sel(self):
        self._enqueue(self.checked(), "read")

    def write_all(self):
        with self.rows_lock:
            idx = list(range(len(self.rows)))
        n = 0
        for i in idx:
            with self.rows_lock:
                row = dict(self.rows[i])
            if int(row.get("fc", 3)) in WRITE_FCS:
                self.jobq.put({"op": "write", "i": i, "row": row})
                n += 1
        self.lbl_status.configure(text="已提交 %d 行写入" % n)

    def write_sel(self):
        n = 0
        for i in self.checked():
            with self.rows_lock:
                row = dict(self.rows[i])
            if int(row.get("fc", 3)) in WRITE_FCS:
                self.jobq.put({"op": "write", "i": i, "row": row})
                n += 1
        self.lbl_status.configure(text="已提交 %d 行写入" % n)

    def scan_units(self):
        if self.scan_busy:
            self.scan_cancel.set()
            self.lbl_status.configure(text="正在停止扫描…")
            return
        try:
            ip = self.var_ip.get().strip()
            port = parse_int(self.var_port.get(), 1, 65535, "端口")
        except ValueError as e:
            messagebox.showerror(APP_TITLE, str(e))
            return
        self.scan_busy = True
        self.scan_found = []
        self.scan_cancel.clear()
        self.btn_scan.configure(text="停止扫描")
        self.jobq.put({"op": "scan", "cfg": {"ip": ip, "port": port, "addr": 0}})

    # ---- 网络线程

    def _net_log(self, direction, frame, target):
        self.msgq.put(("log", direction, frame, target))

    def _timeout(self):
        return max(0.05, self.cfg["reply_ms"] / 1000.0)

    def _do_read(self, i, cfg):
        target = "%s:%d U%d" % (cfg["ip"], cfg["port"], cfg["unit"])
        zone = cfg["zone"]
        qty = 1 if zone in ("0x", "1x") else type_qty(cfg["type"])
        pdu = pdu_read(ZONE_READ_FC[zone], cfg["addr"], qty)
        link = self.pool.get(cfg["ip"], cfg["port"])
        ok, payload, err = call(link, pdu, cfg["unit"], self._timeout(),
                                self.pool.connect_timeout,
                                log=lambda d, f: self._net_log(d, f, target))
        if not ok:
            self.msgq.put(("status", i, err, "#c62828"))
            self.msgq.put(("fail",))
            return
        if zone in ("0x", "1x"):
            bits = payload[:qty] if isinstance(payload, list) else []
            text = "".join(str(b) for b in bits)
        else:
            typ = cfg["type"]
            text = fmt_val(decode_regs(payload[:2 * type_qty(typ)], typ, self.cfg["order"]))
        self.msgq.put(("value", i, text, (cfg["ip"], cfg["unit"], zone, cfg["addr"])))
        self.msgq.put(("status", i, "OK " + time.strftime("%H:%M:%S"), "#1a7f37"))

    def _do_write(self, i, cfg):
        target = "%s:%d U%d" % (cfg["ip"], cfg["port"], cfg["unit"])
        try:
            pdu = build_write_pdu(cfg, self.cfg["order"])
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            self.msgq.put(("fail",))
            return
        link = self.pool.get(cfg["ip"], cfg["port"])
        ok, payload, err = call(link, pdu, cfg["unit"], self._timeout(),
                                self.pool.connect_timeout,
                                log=lambda d, f: self._net_log(d, f, target))
        if not ok:
            self.msgq.put(("status", i, err, "#c62828"))
            self.msgq.put(("fail",))
            self.msgq.put(("wrec", {"t": time.strftime("%H:%M:%S"), "ip": cfg["ip"],
                                    "unit": cfg["unit"], "zone": cfg["zone"],
                                    "addr": cfg["addr"], "fc": cfg["fc"],
                                    "val": cfg["val"], "res": err}))
            return
        self.msgq.put(("status", i, "写入成功 " + time.strftime("%H:%M:%S"), "#1a7f37"))
        self.msgq.put(("wrec", {"t": time.strftime("%H:%M:%S"), "ip": cfg["ip"],
                                "unit": cfg["unit"], "zone": cfg["zone"],
                                "addr": cfg["addr"], "fc": cfg["fc"],
                                "val": cfg["val"], "res": "成功"}))

    def _do_row_read(self, i, row):
        try:
            cfg = self.row_cfg(row)
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            return
        self._do_read(i, cfg)

    def _do_row_write(self, i, row):
        try:
            cfg = self.row_cfg(row)
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            return
        if cfg["fc"] not in WRITE_FCS:
            self.msgq.put(("status", i, "功能码不是写功能码", "#c62828"))
            return
        self._do_write(i, cfg)

    def _do_compare(self, cfg):
        zone = cfg["zone"]
        qty = 1 if zone in ("0x", "1x") else type_qty(cfg["type"])
        pdu = pdu_read(ZONE_READ_FC[zone], cfg["addr"], qty)
        target = "%s:%d U%d" % (cfg["ip"], cfg["port"], cfg["unit"])
        link = self.pool.get(cfg["ip"], cfg["port"])
        ok, payload, err = call(link, pdu, cfg["unit"], self._timeout(),
                                self.pool.connect_timeout,
                                log=lambda d, f: self._net_log(d, f, target))
        if not ok:
            self.msgq.put(("cmp", cfg["ip"], str(cfg["addr"]), err, False))
            return
        if zone in ("0x", "1x"):
            text = "".join(str(b) for b in (payload[:qty] if isinstance(payload, list) else []))
        else:
            text = fmt_val(decode_regs(payload[:2 * type_qty(cfg["type"])], cfg["type"],
                                       self.cfg["order"]))
        self.msgq.put(("cmp", cfg["ip"], str(cfg["addr"]), text, True))

    def _do_scan(self, cfg):
        found = []
        # 扫描 255 个 Unit 是串行的：每个不应答的 Unit 都要等一次超时，
        # 所以这里把超时压到 120ms 以内，整轮大约 30 秒；点「停止扫描」可随时中断。
        to = min(0.12, max(0.05, self.cfg["reply_ms"] / 1000.0))
        for u in range(1, 256):
            if self.scan_cancel.is_set() or self.stop_evt.is_set():
                break
            self.msgq.put(("scan_progress", u, len(found)))
            link = self.pool.get(cfg["ip"], cfg["port"])
            ok, payload, err = call(link, pdu_read(3, cfg["addr"], 1), u, to, 1.0)
            if ok:
                found.append(u)
                self.msgq.put(("scan_hit", u))
        self.msgq.put(("scan_done", found))

    def _do_job(self, job):
        op = job.get("op")
        if op == "read":
            self._do_row_read(job["i"], job["row"])
        elif op == "write":
            self._do_row_write(job["i"], job["row"])
        elif op == "cmp":
            self._do_compare(job["cfg"])
        elif op == "scan":
            self._do_scan(job["cfg"])
        elif op == "row_read":
            self._do_read(job["i"], job["cfg"])

    def _row_itv(self, row):
        try:
            ms = int(str(row.get("itv", "")).strip())
            if ms >= 50:
                return ms / 1000.0
        except ValueError:
            pass
        return max(0.05, self.cfg["interval"] / 1000.0)

    def _net_loop(self):
        while not self.stop_evt.is_set():
            try:
                job = self.jobq.get(timeout=0.05)
            except queue.Empty:
                job = None
            if job is not None:
                try:
                    self._do_job(job)
                except Exception:
                    traceback.print_exc()
                continue
            if not self.poll_on:
                self.pool.sweep()
                time.sleep(0.05)
                continue
            try:
                self._poll_step()
            except Exception:
                traceback.print_exc()
                time.sleep(0.2)

    def _poll_step(self):
        rows = self.snapshot()
        idx = [i for i, r in enumerate(rows) if r.get("chk")]
        if not idx:
            time.sleep(0.1)
            return
        if self.cfg.get("cadence") == "perrow":
            now = time.time()
            ran = False
            for i in idx:
                if self.stop_evt.is_set() or not self.poll_on:
                    return
                if self._next_due.get(i, 0.0) > now:
                    continue
                self._do_row_read(i, rows[i])
                ran = True
                self._next_due[i] = time.time() + self._row_itv(rows[i])
                now = time.time()
            if not ran:
                nxt = [self._next_due.get(i, 0.0) for i in idx]
                nxt = [v for v in nxt if v > 0]
                wait = max(0.005, min(0.05, (min(nxt) - time.time()) if nxt else 0.05))
                time.sleep(wait)
        else:
            now = time.time()
            if now < self._next_round:
                time.sleep(min(0.05, max(0.005, self._next_round - now)))
                return
            for i in idx:
                if self.stop_evt.is_set() or not self.poll_on:
                    return
                self._do_row_read(i, rows[i])
            self._next_round = time.time() + max(0.05, self.cfg["interval"] / 1000.0)

    def on_poll_toggle(self):
        self.poll_on = bool(self.var_poll.get())
        self._next_due.clear()
        self._next_round = 0.0
        if self.poll_on:
            self.lbl_poll.configure(text="轮询：运行中", foreground="#1a7f37")
        else:
            self.lbl_poll.configure(text="轮询：停止", foreground="#888888")

    def _cadence_changed(self):
        self.cfg["cadence"] = "perrow" if self.var_cadence.get() == "每行间隔" else "uniform"
        self._next_due.clear()
        self._next_round = 0.0

    def _interval_changed(self):
        try:
            ms = int(str(self.var_interval.get()).strip())
        except ValueError:
            return
        self.cfg["interval"] = max(50, ms)

    # ---- 消息泵

    def _pump(self):
        try:
            for _ in range(800):
                try:
                    msg = self.msgq.get_nowait()
                except queue.Empty:
                    break
                try:
                    self._handle_msg(msg)
                except Exception:
                    traceback.print_exc()
        except Exception:
            traceback.print_exc()
        self.lbl_cnt.configure(text="发送 %d / 接收 %d / 失败 %d" % (self.tx, self.rx, self.err))
        try:
            self.lbl_conn.configure(text="连接：%d" % len(self.pool.alive()))
        except Exception:
            pass
        self.after(60, self._pump)

    def _handle_msg(self, msg):
        kind = msg[0]
        if kind == "log":
            self._log_append(msg[1], msg[2], msg[3])
        elif kind == "status":
            i, text, color = msg[1], msg[2], msg[3]
            if i < len(self.row_vars):
                self.row_vars[i]["status"].configure(text=text, fg=color)
            with self.rows_lock:
                if i < len(self.rows):
                    self.rows[i]["status"] = text
        elif kind == "value":
            i, text, key = msg[1], msg[2], msg[3]
            if i < len(self.row_vars):
                self.row_vars[i]["val"].set(text)
            self.last_vals[key] = text
            self._apply_value_to_compare(key, text)
        elif kind == "fail":
            self.err += 1
        elif kind == "wrec":
            self._wrec_add(msg[1])
        elif kind == "cmp":
            self._set_cmp(msg[1], msg[2], msg[3], msg[4])
        elif kind == "scan_progress":
            u, n = msg[1], msg[2]
            tail = ""
            if self.scan_found:
                tail = "，已找到：" + ", ".join(str(x) for x in self.scan_found[-12:])
            self.lbl_status.configure(text="正在扫描 Unit %d / 255%s" % (u, tail))
        elif kind == "scan_hit":
            u = msg[1]
            if u not in self.scan_found:
                self.scan_found.append(u)
            self.lbl_status.configure(
                text="扫描到 Unit %d（已找到 %d 个：%s）"
                     % (u, len(self.scan_found), ", ".join(str(x) for x in self.scan_found)))
        elif kind == "scan_done":
            self.scan_busy = False
            self.btn_scan.configure(text="扫描 Unit")
            found = msg[1]
            self.lbl_status.configure(
                text="扫描完成，找到 %d 个 Unit：%s" % (len(found), ", ".join(str(x) for x in found) or "无"))

    def _apply_value_to_compare(self, key, text):
        if not getattr(self, "var_cmp_follow", None) or not self.var_cmp_follow.get():
            return
        ip, unit, zone, addr = key
        if zone != self.var_cmp_zone.get():
            return
        if int(unit) != parse_int(self.var_cmp_unit.get() or "1", 0, 255, "Unit"):
            return
        lbl = self.cmp_cells.get((ip, str(addr)))
        if lbl is not None:
            self._set_cmp(ip, str(addr), text, True)

    def _log_append(self, direction, frame, target):
        if direction == "TX":
            self.tx += 1
        else:
            self.rx += 1
        if not self.var_log.get():
            return
        stamp = time.strftime("%H:%M:%S") + ".%03d" % (int(time.time() * 1000) % 1000)
        body = hexs(frame) if self.var_hex.get() else repr(frame)
        tag = "tx" if direction == "TX" else "rx"
        self.logtxt.insert("end", "%s %s %s  %s\n" % (stamp, direction, target, body), tag)
        self._log_lines += 1
        if self._log_lines > 4000:
            self.logtxt.delete("1.0", "1500.0")
            self._log_lines -= 1499
        self.logtxt.see("end")

    def clear_log(self):
        self.logtxt.delete("1.0", "end")
        self._log_lines = 0

    def export_log(self):
        path = filedialog.asksaveasfilename(
            title="导出日志", defaultextension=".txt",
            initialfile="modbus_tcp_log_%s.txt" % time.strftime("%Y%m%d_%H%M%S"),
            filetypes=(("文本文件", "*.txt"), ("所有文件", "*.*")))
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.logtxt.get("1.0", "end"))
        except OSError as e:
            messagebox.showerror(APP_TITLE, "导出失败：%s" % e)
            return
        self.lbl_status.configure(text="日志已导出：%s" % path)

    # ---- 配置

    def load_config(self):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), CFG_NAME)
        try:
            with open(path, "r", encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            return
        if not isinstance(d, dict):
            return
        cfg = d.get("cfg") or {}
        for k, conv in (("ip", str), ("port", int), ("conn_ms", int), ("reply_ms", int),
                        ("idle_s", int), ("unit", int), ("order", str), ("interval", int)):
            if k in cfg:
                try:
                    self.cfg[k] = conv(cfg[k])
                except (TypeError, ValueError):
                    pass
        if self.cfg["order"] not in BYTE_ORDERS:
            self.cfg["order"] = "ABCD"
        rows = d.get("rows")
        if isinstance(rows, list) and rows:
            new_rows = []
            for i, r in enumerate(rows):
                base = self.make_row(i)
                if isinstance(r, dict):
                    for k in ("chk", "ip", "port", "unit", "zone", "fc", "addr",
                              "type", "itv", "val"):
                        if k in r:
                            base[k] = r[k]
                if base["zone"] not in ZONES:
                    base["zone"] = "4x"
                if base["zone"] in ("0x", "1x"):
                    base["type"] = COIL_TYPE
                elif base["type"] == COIL_TYPE:
                    base["type"] = TYPE_LIST[0]
                base["status"] = ""
                new_rows.append(base)
            self.rows = new_rows
        cmp_ = d.get("compare")
        if isinstance(cmp_, dict):
            self.compare = {"ips": [str(x) for x in (cmp_.get("ips") or [])],
                            "addrs": [str(x) for x in (cmp_.get("addrs") or [])],
                            "unit": int(cmp_.get("unit", 1) or 1)}
        self.pool.reply_timeout = max(0.05, self.cfg["reply_ms"] / 1000.0)
        self.pool.connect_timeout = max(0.2, self.cfg["conn_ms"] / 1000.0)
        self.pool.idle = max(1.0, float(self.cfg["idle_s"]))
        sl = d.get("slave")
        if isinstance(sl, dict):
            # 此时界面还没建，先存在内存里，_build_slave 建变量时再取用
            self.slave_cfg = {"bind": str(sl.get("bind") or "0.0.0.0"),
                              "port": str(sl.get("port") or 502),
                              "units": str(sl.get("units") or "")}

    def save_config(self):
        d = {
            "cfg": dict(self.cfg),
            "rows": self.snapshot(),
            "compare": {"ips": self.compare.get("ips") or [],
                        "addrs": self.compare.get("addrs") or [],
                        "unit": self.compare.get("unit") or 1},
            "slave": {"bind": self.var_bind.get().strip(),
                      "port": self.var_slave_port.get().strip(),
                      "units": self.var_sl_units.get().strip()},
        }
        try:
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)), CFG_NAME)
            with open(path, "w", encoding="utf-8") as f:
                json.dump(d, f, ensure_ascii=False, indent=1)
        except OSError:
            pass

    def on_close(self):
        try:
            self.save_config()
        except Exception:
            traceback.print_exc()
        self.poll_on = False
        self.stop_evt.set()
        if self.slave_srv is not None:
            try:
                self.slave_srv.stop()
            except Exception:
                pass
            self.slave_srv = None
        try:
            self.pool.close_all()
        except Exception:
            pass
        self.destroy()


def build_write_pdu(cfg, order):
    """按一行的配置生成写请求 PDU。"""
    fc = int(cfg["fc"])
    addr = int(cfg["addr"])
    text = str(cfg.get("val", ""))
    typ = cfg.get("type", TYPE_LIST[0])
    if fc == 5:
        bits = parse_bits_text(text)
        if len(bits) != 1:
            raise ValueError("05 只能写 1 个线圈（填 0 或 1）")
        return pdu_write_coil(addr, bits[0])
    if fc == 15:
        bits = parse_bits_text(text)
        if not bits:
            raise ValueError("没有可写的线圈值")
        return pdu_write_multi(15, addr, bits)
    if fc not in (6, 16):
        raise ValueError("功能码 %d 不是写功能码" % fc)
    parts = [p.strip() for p in text.replace("，", ",").split(",") if p.strip()]
    if not parts:
        raise ValueError("值不能为空")
    vals = []
    for p in parts:
        vals += encode_regs(p, typ, order)
    if fc == 6:
        if len(vals) != 1:
            raise ValueError("06 只能写 1 个寄存器")
        return pdu_write_reg(addr, vals[0])
    return pdu_write_multi(16, addr, vals)


# ---------------------------------------------------------------- 入口

def main():
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    app = App()
    app.mainloop()


# ---------------------------------------------------------------- 自测

class _T:
    def __init__(self):
        self.n = 0
        self.fail = 0

    def eq(self, got, want, name):
        self.n += 1
        if got != want:
            self.fail += 1
            print("  FAIL  %s\n        got  %r\n        want %r" % (name, got, want))

    def ok(self, cond, name):
        self.n += 1
        if not cond:
            self.fail += 1
            print("  FAIL  %s" % name)

    def raises(self, fn, name):
        self.n += 1
        try:
            fn()
        except Exception:
            return
        self.fail += 1
        print("  FAIL  %s（本该抛异常）" % name)


def selftest():
    t = _T()
    print("== Modbus TCP 自测 ==")

    print("[1] 地址解析")
    t.eq(parse_addr("0"), 0, "addr 0")
    t.eq(parse_addr("65535"), 65535, "addr 65535")
    t.eq(parse_addr(" 123 "), 123, "addr 带空格")
    t.eq(parse_addr("0x10"), 16, "addr 十六进制")
    t.raises(lambda: parse_addr("65536"), "addr 65536 越界")
    t.raises(lambda: parse_addr("-1"), "addr 负数")
    t.raises(lambda: parse_addr(""), "addr 空")
    t.raises(lambda: parse_addr("abc"), "addr 非数字")
    t.eq(parse_int("502", 1, 65535, "端口"), 502, "端口 502")
    t.raises(lambda: parse_int("0", 1, 65535, "端口"), "端口 0")

    print("[2] MBAP 组包")
    f = mbap_pack(0x1234, 7, pdu_read(3, 100, 2))
    t.eq(hexs(f), "12 34 00 00 00 06 07 03 00 64 00 02", "读保持寄存器 MBAP")
    t.eq(be16(f[0:2]), 0x1234, "事务号")
    t.eq(be16(f[2:4]), 0, "协议号 0")
    t.eq(be16(f[4:6]), 6, "长度字段 = unit+pdu")
    t.eq(f[6], 7, "Unit ID")
    t.eq(mbap_frame_len(f), 12, "整帧长度 12")
    t.eq(len(f), 12, "实际长度 12")

    t.eq(len(mbap_pack(1, 1, pdu_write_coil(5, True))), 12, "写单线圈 12 字节")
    t.eq(hexs(mbap_pack(0, 1, pdu_write_coil(5, True))[7:]), "05 00 05 FF 00", "写单线圈 PDU")
    t.eq(hexs(mbap_pack(0, 1, pdu_write_reg(9, 0x00FA))[7:]), "06 00 09 00 FA", "写单寄存器 PDU")

    mw = pdu_write_multi(16, 10, [1, 2, 3])
    t.eq(hexs(mw), "10 00 0A 00 03 06 00 01 00 02 00 03", "16 写多寄存器 PDU")
    t.eq(mbap_frame_len(mbap_pack(0, 1, mw)), 13 + 6, "16 整帧 19 字节")
    mb = pdu_write_multi(15, 0, [1, 1, 0, 0, 1, 0, 0, 0, 1])
    t.eq(hexs(mb), "0F 00 00 00 09 02 13 01", "15 写多线圈 PDU")
    t.eq(mbap_frame_len(mbap_pack(0, 1, mb)), 15, "15 整帧 15 字节")
    t.eq(hexs(pdu_read(4, 0xFFFF, 4)), "04 FF FF 00 04", "读输入寄存器边界")

    print("[3] 应答解析")
    ok, p, e = parse_reply(bytes([3, 4, 0x00, 0x0A, 0x00, 0x14]))
    t.ok(ok and p == b"\x00\x0a\x00\x14", "03 应答字节")
    t.eq(decode_regs(p, "16位无符号"), 10, "03 首寄存器")
    ok, bits, e = parse_reply(bytes([1, 1, 0x03]))
    t.ok(ok and bits[:4] == [1, 1, 0, 0], "01 位应答展开")
    ok, p, e = parse_reply(bytes([0x83, 0x02]))
    t.ok((not ok) and "非法数据地址" in e, "异常应答 83 02")
    ok, p, e = parse_reply(bytes([6, 0, 9, 0, 250]))
    t.ok(ok and p == (9, 250), "06 应答回显")
    ok, p, e = parse_reply(bytes([16, 0, 10, 0, 3]))
    t.ok(ok and p == (10, 3), "16 应答数量")
    ok, p, e = parse_reply(bytes([3, 3, 1, 2]))
    t.ok(not ok, "03 应答奇数字节被判错")
    ok, p, e = parse_reply(b"")
    t.ok(not ok, "空应答")

    print("[4] 寄存器编解码")
    t.eq(decode_regs(b"\x00\x64", "16位无符号"), 100, "16 无符号")
    t.eq(decode_regs(b"\xFF\x9C", "16位有符号"), -100, "16 有符号")
    t.eq(decode_regs(b"\x00\x01\x00\x02", "32位无符号", "ABCD"), 65538, "32 ABC")
    t.eq(decode_regs(b"\x00\x02\x00\x01", "32位无符号", "CDAB"), 65538, "32 CDAB")
    t.eq(decode_regs(b"\xFF\xFF\xFF\xFF", "32位有符号", "ABCD"), -1, "32 有符号 -1")
    t.ok(abs(decode_regs(b"\x3F\x80\x00\x00", "32位浮点") - 1.0) < 1e-9, "float 1.0")
    t.ok(abs(decode_regs(b"\x00\x00\x3F\x80", "32位浮点", "CDAB") - 1.0) < 1e-9, "float CDAB")
    t.eq(encode_regs("100", "16位无符号"), [100], "编码 16")
    t.eq(encode_regs("-100", "16位有符号"), [0xFF9C], "编码 16 负")
    t.eq(encode_regs("65538", "32位无符号", "ABCD"), [1, 2], "编码 32 ABC")
    t.eq(encode_regs("65538", "32位无符号", "CDAB"), [2, 1], "编码 32 CDAB")
    t.eq(encode_regs("1.0", "32位浮点"), [0x3F80, 0], "编码 float")
    t.raises(lambda: encode_regs("70000", "16位无符号"), "编码 16 越界")
    t.raises(lambda: encode_regs("-1", "16位无符号"), "编码 16 负数")
    t.eq(fmt_val(1.5), "1.5", "float 显示")
    t.eq(parse_bits_text("1 1 0 0"), [1, 1, 0, 0], "位文本")
    t.raises(lambda: parse_bits_text("1201"), "位文本非法字符")

    print("[5] 类型与数量")
    t.eq(type_qty("16位无符号"), 1, "16 占 1")
    t.eq(type_qty("32位浮点"), 2, "32 占 2")
    t.eq(unit_qty(3, "32位浮点", ""), 2, "读 32 位要 2 个寄存器")
    t.eq(unit_qty(1, "16位无符号", ""), 1, "读线圈 1 位")

    print("[6] 帧长推算（MBAP 长度字段）")
    for tid, fc, unit in ((1, 3, 1), (2, 6, 255), (3, 16, 7)):
        frame = mbap_pack(tid, unit, pdu_read(fc, 1, 1))
        t.eq(mbap_frame_len(frame), len(frame), "整帧长度 fc%d" % fc)
    t.eq(mbap_frame_len(bytes.fromhex("00010000000201")), 8, "长度字段 2 -> 8")

    print("[7] 寄存器与线圈数量上限")
    t.eq(decode_regs(b"\x00\x00", "16位无符号"), 0, "空寄存器读 0")

    print("[8] 事务号过滤")
    a, b = socket.socketpair()
    try:
        lk = Link("selftest", 0)
        lk.sock = a
        lk.tid = 10                                   # 下一次 next_tid 得 11
        stale = mbap_pack(10, 1, bytes([3, 2, 0x11, 0x22]))
        good = mbap_pack(11, 1, bytes([3, 2, 0x33, 0x44]))
        b.sendall(stale + good)
        ok, pdu, err = transact(lk, pdu_read(3, 0, 1), 1, 1.0)
        t.ok(ok and pdu == bytes([3, 2, 0x33, 0x44]), "丢弃事务号不符的残留帧")
        b.close()
        try:
            ok, pdu, err = transact(lk, pdu_read(3, 0, 1), 1, 0.3)
        except OSError as e:
            ok, err = False, "连接被重置：%s" % e
        t.ok(not ok, "对端关闭后报错（%s）" % err)
    finally:
        a.close()
        try:
            b.close()
        except OSError:
            pass

    print("[9] 从站数据区")
    dev = SlaveDevice()
    t.eq(hexs(dev.handle(pdu_read(3, 100, 2))), "03 04 00 00 00 00", "空数据读 0")
    dev.handle(pdu_write_reg(100, 0x1234))
    t.eq(hexs(dev.handle(pdu_read(3, 100, 2))), "03 04 12 34 00 00", "06 写入后读回")
    t.eq(hexs(dev.handle(pdu_write_coil(3, True))), "05 00 03 FF 00", "05 写线圈回显")
    t.eq(hexs(dev.handle(pdu_read(1, 0, 8))), "01 01 08", "01 读线圈第 3 位")
    t.eq(hexs(dev.handle(pdu_read(3, 65535, 2))), "83 02", "越界 -> 异常 02")
    t.eq(hexs(dev.handle(bytes([7]))), "87 01", "非法功能码 -> 异常 01")
    t.eq(hexs(dev.handle(pdu_write_multi(16, 200, [1, 2, 3]))), "10 00 C8 00 03", "16 应答")
    t.eq(hexs(dev.handle(pdu_read(3, 200, 3))), "03 06 00 01 00 02 00 03", "16 写入后读回")
    t.eq(hexs(dev.handle(pdu_write_multi(15, 10, [1, 0, 1]))), "0F 00 0A 00 03", "15 应答")
    t.eq(hexs(dev.handle(pdu_read(1, 10, 3))), "01 01 05", "15 写入后读回")

    print("[10] 回环实测（自己连自己的从站）")
    srv = TcpSlaveServer(dev)
    port = srv.start("127.0.0.1", 0)
    t.ok(port > 0, "从站监听随机端口 %d" % port)
    try:
        pool = LinkPool(reply_timeout=1.0, idle=30)
        link = pool.get("127.0.0.1", port)
        ok, pdu, err = request(link, pdu_read(3, 100, 2), 1, 1.0)
        t.ok(ok, "e2e 读保持寄存器（%s）" % err)
        t.eq(decode_regs(pdu[2:], "16位无符号"), 0x1234, "e2e 读回值")
        ok, pdu, err = request(link, pdu_write_multi(16, 300, [0x4000, 0x0000]), 1, 1.0)
        t.ok(ok, "e2e 写 32 位（%s）" % err)
        ok, pdu, err = request(link, pdu_read(3, 300, 2), 1, 1.0)
        t.ok(ok and abs(decode_regs(pdu[2:], "32位浮点") - 2.0) < 1e-6, "e2e 32 位浮点 2.0")
        ok, pdu, err = call(link, pdu_read(3, 65535, 2), 1, 1.0)
        t.ok((not ok) and "非法数据地址" in err, "e2e 异常码透传（%s）" % err)
        s1 = link.sock
        ok, pdu, err = request(link, pdu_read(3, 100, 1), 1, 1.0)
        t.ok(ok and link.sock is s1, "长连接复用同一个 socket")

        dev2 = SlaveDevice()
        dev2.set("4x", 500, 777)
        srv2 = TcpSlaveServer(dev2)
        port2 = srv2.start("127.0.0.1", 0)
        l2 = pool.get("127.0.0.1", port2)
        ok, pdu, err = request(l2, pdu_read(3, 500, 1), 1, 1.0)
        t.ok(ok and decode_regs(pdu[2:], "16位无符号") == 777, "第二个设备同一地址不同值")
        srv2.stop()

        l2.last -= 100
        t.eq(pool.sweep(), 1, "闲置连接被断开")
        pool.close_all()
        t.eq(pool.alive(), [], "close_all 后无活动连接")
    finally:
        srv.stop()
    ok, pdu, err = request(Link("127.0.0.1", port), pdu_read(3, 0, 1), 1, 0.5)
    t.ok(not ok, "从站停掉后报连接失败（%s）" % err)

    print("[11] 写请求构造（build_write_pdu）")
    t.eq(hexs(build_write_pdu({"fc": 5, "addr": 5, "val": "1", "type": COIL_TYPE}, "ABCD")),
         "05 00 05 FF 00", "05 写 1")
    t.eq(hexs(build_write_pdu({"fc": 5, "addr": 5, "val": "0", "type": COIL_TYPE}, "ABCD")),
         "05 00 05 00 00", "05 写 0")
    t.eq(hexs(build_write_pdu({"fc": 6, "addr": 5, "val": "1234", "type": TYPE_LIST[0]}, "ABCD")),
         "06 00 05 04 D2", "06 写 1234")
    t.eq(hexs(build_write_pdu({"fc": 16, "addr": 5, "val": "1,2,3", "type": TYPE_LIST[0]}, "ABCD")),
         "10 00 05 00 03 06 00 01 00 02 00 03", "16 写 3 个寄存器")
    t.eq(hexs(build_write_pdu({"fc": 16, "addr": 5, "val": "70000", "type": "32位无符号"}, "ABCD")),
         "10 00 05 00 02 04 00 01 11 70", "16 写一个 32 位值")
    t.eq(hexs(build_write_pdu({"fc": 15, "addr": 5, "val": "1 0 1", "type": COIL_TYPE}, "ABCD")),
         "0F 00 05 00 03 01 05", "15 写 3 个线圈")
    t.raises(lambda: build_write_pdu({"fc": 5, "addr": 5, "val": "1 1", "type": COIL_TYPE}, "ABCD"),
             "05 多个值报错")
    t.raises(lambda: build_write_pdu({"fc": 5, "addr": 5, "val": "2", "type": COIL_TYPE}, "ABCD"),
             "05 非 0/1 报错")
    t.raises(lambda: build_write_pdu({"fc": 6, "addr": 5, "val": "1,2", "type": TYPE_LIST[0]}, "ABCD"),
             "06 多个值报错")
    t.raises(lambda: build_write_pdu({"fc": 3, "addr": 5, "val": "1", "type": TYPE_LIST[0]}, "ABCD"),
             "读功能码不能写")
    t.raises(lambda: build_write_pdu({"fc": 16, "addr": 5, "val": "", "type": TYPE_LIST[0]}, "ABCD"),
             "16 空值报错")
    t.raises(lambda: build_write_pdu({"fc": 16, "addr": 5, "val": "70000", "type": TYPE_LIST[0]}, "ABCD"),
             "16 十六位越界报错")

    print("[12] 行配置解析（每行独立目标）")
    app = App.__new__(App)
    app.cfg = {"order": "ABCD", "ip": "192.168.1.5", "port": 502, "unit": 1, "interval": 500}
    c = app.row_cfg({"ip": "10.0.0.9", "port": "1502", "unit": "3", "zone": "3x", "fc": 4,
                     "addr": "0x10", "type": "32位浮点", "itv": "800", "val": "1.5"})
    t.eq((c["ip"], c["port"], c["unit"], c["addr"], c["fc"]), ("10.0.0.9", 1502, 3, 16, 4),
         "行配置逐项解析")
    t.eq(c["itv"], "800", "行独立间隔保留")
    t.eq(app.row_cfg({"ip": "1.1.1.1", "port": "502", "unit": "0", "addr": "0"})["unit"], 0,
         "Unit 0 允许（部分网关用 0）")
    t.raises(lambda: app.row_cfg({"ip": "", "port": "502", "unit": "1", "addr": "0"}), "IP 空报错")
    t.raises(lambda: app.row_cfg({"ip": "1.1.1.1", "port": "0", "unit": "1", "addr": "0"}),
             "端口 0 报错")
    t.raises(lambda: app.row_cfg({"ip": "1.1.1.1", "port": "502", "unit": "256", "addr": "0"}),
             "Unit 256 越界报错")
    t.raises(lambda: app.row_cfg({"ip": "1.1.1.1", "port": "502", "unit": "1", "addr": "70000"}),
             "地址越界报错")
    t.eq(app._row_itv({"itv": "800"}), 0.8, "每行间隔 800ms")
    t.eq(app._row_itv({"itv": ""}), 0.5, "空则回落统一间隔")
    t.eq(app._row_itv({"itv": "10"}), 0.5, "行间隔过小回落统一间隔")
    t.eq(app._row_itv({"itv": "abc"}), 0.5, "行间隔非法回落统一间隔")
    t.eq(app._row_itv({"itv": "2000"}), 2.0, "每行间隔 2000ms")

    print("[13] 多设备 × 多地址轮询")
    d1, d2 = SlaveDevice(), SlaveDevice()
    d1.set("4x", 100, 111)
    d2.set("4x", 100, 222)
    d1.set("4x", 200, 333)
    d2.set("4x", 200, 444)
    d2.set("0x", 7, 1)
    s1srv, s2srv = TcpSlaveServer(d1), TcpSlaveServer(d2)
    p1 = s1srv.start("127.0.0.1", 0)
    p2 = s2srv.start("127.0.0.1", 0)
    pool2 = LinkPool(reply_timeout=1.0, idle=30)
    try:
        res = []
        for port in (p1, p2, p1):
            for addr in (100, 200):
                ok, pdu, err = request(pool2.get("127.0.0.1", port),
                                       pdu_read(3, addr, 1), 1, 1.0)
                res.append(decode_regs(pdu[2:], "16位无符号") if ok else err)
        t.eq(res, [111, 333, 222, 444, 111, 333], "同地址不同 IP / 不同地址都读对")
        ok, pdu, err = request(pool2.get("127.0.0.1", p2), pdu_read(1, 7, 1), 1, 1.0)
        t.ok(ok and parse_reply(pdu)[1][0] == 1, "同一路径下位区也能读")
        t.eq(len(pool2.alive()), 2, "两台设备各一条长连接")
        lk = Link("127.0.0.1", 502)
        tid1 = lk.next_tid()
        t.eq(lk.next_tid(), (tid1 + 1) & 0xFFFF, "事务号自增")
        t.eq(lk.next_tid(), (tid1 + 2) & 0xFFFF, "事务号继续自增")
    finally:
        pool2.close_all()
        s1srv.stop()
        s2srv.stop()

    print("[14] 边角与工具函数")
    t.eq(type_qty("16位有符号"), 1, "16 位有符号占 1")
    t.eq(type_qty("32位无符号"), 2, "32 位无符号占 2")
    t.eq(type_qty("32位有符号"), 2, "32 位有符号占 2")
    t.eq(encode_regs("1.5", "32位浮点", "CDAB"), [0, 0x3FC0], "浮点 CDAB 编码")
    t.eq(fmt_val(100), "100", "整数显示")
    t.eq(hexs(b"\x01\xAB"), "01 AB", "十六进制显示")
    t.eq(decode_regs(b"\x80\x00", "16位有符号"), -32768, "16 有符号最小值")
    t.eq(encode_regs("-32768", "16位有符号"), [0x8000], "编码 16 有符号最小值")
    t.eq(parse_int("65535", 0, 65535, "值"), 65535, "整数上边界")
    t.eq(mbap_frame_len(mbap_pack(0xFFFF, 255, pdu_read(3, 0, 1))), 12,
         "事务号 0xFFFF / Unit 255")
    t.eq(reply_frame_len(mbap_pack(1, 1, bytes([3, 2, 0, 1]))), 11, "应答短帧长度 11")
    t.raises(lambda: unit_qty(15, "16位无符号", ""), "15 不能按类型算数量")
    t.raises(lambda: unit_qty(16, "16位无符号", ""), "16 不能按类型算数量")

    print("[15] 从站 Unit 过滤")
    t.eq(parse_units(""), None, "空文本=不限 Unit")
    t.eq(sorted(parse_units("1")), [1], "单个 Unit")
    t.eq(sorted(parse_units("1,2 5")), [1, 2, 5], "逗号/空格混写")
    t.eq(sorted(parse_units("1-3")), [1, 2, 3], "Unit 范围")
    t.eq(sorted(parse_units("3,1-2,8")), [1, 2, 3, 8], "范围与单值混写")
    t.raises(lambda: parse_units("256"), "Unit 越界报错")
    t.raises(lambda: parse_units("5-3"), "Unit 范围写反报错")
    srv_u = TcpSlaveServer(SlaveDevice())
    srv_u.dev.set("4x", 0, 42)
    srv_u.units = parse_units("1,2")
    pu = srv_u.start("127.0.0.1", 0)
    pool_u = LinkPool(reply_timeout=0.4, idle=30)
    try:
        ok, pdu, err = request(pool_u.get("127.0.0.1", pu), pdu_read(3, 0, 1), 2, 0.4)
        t.ok(ok and decode_regs(pdu[2:], "16位无符号") == 42, "允许的 Unit 正常应答")
        ok2, pdu2, err2 = request(pool_u.get("127.0.0.1", pu), pdu_read(3, 0, 1), 3, 0.4)
        t.ok(not ok2, "不在名单的 Unit 不应答（超时）")
    finally:
        pool_u.close_all()
        srv_u.stop()

    print("")
    print("共 %d 项，失败 %d 项" % (t.n, t.fail))
    if t.fail:
        print("自测未通过")
        return 1
    print("自测通过")
    return 0


if __name__ == "__main__":
    main()
