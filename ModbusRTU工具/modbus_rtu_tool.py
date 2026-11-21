# -*- coding: utf-8 -*-
"""Modbus RTU 调试工具（主机读写 / 从机模拟）

运行：python modbus_rtu_tool.py            正常启动界面
      python modbus_rtu_tool.py --selftest 协议层自测（不开界面）
"""
import json
import os
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError as _err:
    _r = tk.Tk()
    _r.withdraw()
    messagebox.showerror("缺少依赖", "未找到 pyserial 模块：\n%s\n\n请双击 run.bat 启动（使用文件夹内自带的 python）。" % _err)
    sys.exit(1)

APP_TITLE = "Modbus RTU 调试工具"
FONT = ("Microsoft YaHei UI", 9)
FONT_MONO = ("Consolas", 9)
SLAVE_REG_COUNT = 65536         # 从机每类数据表地址数（全 16 位地址空间 0-65535）
CFG_NAME = "modbus_config.json"     # 配置文件（与程序同目录）
TYPE_LIST = ("16位无符号", "16位有符号", "32位无符号", "32位有符号", "32位浮点")
COIL_TYPE = "位"
BYTE_ORDERS = ("ABCD", "CDAB")

# ============================ 协议层 ============================

def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def add_crc(body):
    c = crc16(body)
    return body + bytes((c & 0xFF, c >> 8))


def crc_ok(frame):
    return len(frame) >= 4 and crc16(frame[:-2]) == (frame[-1] << 8 | frame[-2])


def hexs(b):
    return " ".join("%02X" % x for x in b)


EXC_TEXT = {1: "非法功能码", 2: "非法数据地址", 3: "非法数据值", 4: "从站设备故障",
            5: "确认(处理中)", 6: "从站忙", 8: "存储奇偶校验错",
            10: "网关路径不可用", 11: "网关目标无响应"}

ZONE_ITEMS = {
    "4x": ["03 读保持寄存器", "06 写单寄存器", "10 写多寄存器"],
    "3x": ["04 读输入寄存器"],
    "0x": ["01 读线圈", "05 写单线圈", "0F 写多线圈"],
    "1x": ["02 读离散输入"],
}
ZONE_READ_FC = {"4x": 3, "3x": 4, "0x": 1, "1x": 2}
WRITE_FCS = (5, 6, 15, 16)


def request_len(buf):
    """按请求帧头推算整帧长度；信息不足返回 0"""
    if len(buf) < 2:
        return 0
    fc = buf[1]
    if fc in (1, 2, 3, 4, 5, 6):
        return 8
    if fc in (15, 16):
        return 9 + buf[6] if len(buf) >= 7 else 0
    return 0


def reply_len(buf):
    """按应答帧头推算整帧长度；信息不足返回 0"""
    if len(buf) < 2:
        return 0
    fc = buf[1]
    if fc & 0x80:
        return 5
    if fc in (1, 2, 3, 4):
        return 3 + buf[2] + 2 if len(buf) >= 3 else 0
    return 8


class SlaveDevice:
    """从站数据表 + 请求应答"""

    def __init__(self):
        self.regs4 = [0] * SLAVE_REG_COUNT     # 保持寄存器 4x（可读写）
        self.regs3 = [0] * SLAVE_REG_COUNT     # 输入寄存器 3x（只读）
        self.coils0 = [0] * SLAVE_REG_COUNT    # 线圈 0x（可读写）
        self.dis1 = [0] * SLAVE_REG_COUNT      # 离散输入 1x（只读）
        self.on_write = None                   # 主机写入回调：on_write(fc, 起始地址, [值...])

    def table(self, fc):
        return {1: self.coils0, 2: self.dis1, 3: self.regs4, 4: self.regs3}[fc]

    def _note(self, fc, addr, vals):
        """写成功后通知界面（回调在从机线程里执行，只投递消息）"""
        if self.on_write:
            try:
                self.on_write(fc, addr, vals)
            except Exception:
                pass

    @staticmethod
    def _exc(slave, fc, code):
        return add_crc(bytes((slave, fc | 0x80, code)))

    def handle(self, frame):
        """收一帧完整请求，返回应答帧（含 CRC）；无法识别返回 None"""
        if len(frame) < 4 or not crc_ok(frame):
            return None
        slave, fc = frame[0], frame[1]
        try:
            if fc in (1, 2, 3, 4):
                addr = frame[2] << 8 | frame[3]
                qty = frame[4] << 8 | frame[5]
                limit = 2000 if fc in (1, 2) else 125
                if qty < 1 or qty > limit:
                    return self._exc(slave, fc, 3)
                tbl = self.table(fc)
                if addr + qty > len(tbl):
                    return self._exc(slave, fc, 2)
                if fc in (1, 2):
                    nbytes = (qty + 7) // 8
                    data = bytearray(nbytes)
                    for i in range(qty):
                        if tbl[addr + i]:
                            data[i // 8] |= 1 << (i % 8)
                    return add_crc(bytes((slave, fc, nbytes)) + bytes(data))
                body = b"".join(v.to_bytes(2, "big") for v in tbl[addr:addr + qty])
                return add_crc(bytes((slave, fc, len(body))) + body)

            if fc == 5:
                addr = frame[2] << 8 | frame[3]
                val = frame[4] << 8 | frame[5]
                if val not in (0x0000, 0xFF00):
                    return self._exc(slave, fc, 3)
                if addr >= len(self.coils0):
                    return self._exc(slave, fc, 2)
                self.coils0[addr] = 1 if val == 0xFF00 else 0
                self._note(5, addr, [self.coils0[addr]])
                return add_crc(frame[:6])

            if fc == 6:
                addr = frame[2] << 8 | frame[3]
                if addr >= len(self.regs4):
                    return self._exc(slave, fc, 2)
                self.regs4[addr] = frame[4] << 8 | frame[5]
                self._note(6, addr, [self.regs4[addr]])
                return add_crc(frame[:6])

            if fc == 15:
                addr = frame[2] << 8 | frame[3]
                qty = frame[4] << 8 | frame[5]
                nbytes = frame[6]
                if qty < 1 or qty > 1968 or nbytes != (qty + 7) // 8:
                    return self._exc(slave, fc, 3)
                if addr + qty > len(self.coils0):
                    return self._exc(slave, fc, 2)
                for i in range(qty):
                    self.coils0[addr + i] = (frame[7 + i // 8] >> (i % 8)) & 1
                self._note(15, addr, [self.coils0[addr + i] for i in range(qty)])
                return add_crc(frame[:6])

            if fc == 16:
                addr = frame[2] << 8 | frame[3]
                qty = frame[4] << 8 | frame[5]
                nbytes = frame[6]
                if qty < 1 or qty > 123 or nbytes != qty * 2:
                    return self._exc(slave, fc, 3)
                if addr + qty > len(self.regs4):
                    return self._exc(slave, fc, 2)
                for i in range(qty):
                    self.regs4[addr + i] = frame[7 + 2 * i] << 8 | frame[8 + 2 * i]
                self._note(16, addr, [self.regs4[addr + i] for i in range(qty)])
                return add_crc(frame[:6])

            return self._exc(slave, fc, 1)
        except Exception:
            return None


def parse_reply(req_fc, resp):
    """解析应答帧 -> (成功?, 数据列表 或 错误文本)"""
    if len(resp) < 5:
        return False, "应答帧过短"
    if not crc_ok(resp):
        return False, "CRC 校验错"
    if resp[1] == (req_fc | 0x80):
        code = resp[2]
        return False, "异常码%02X %s" % (code, EXC_TEXT.get(code, "未知异常"))
    if resp[1] != req_fc:
        return False, "功能码不符 %02X" % resp[1]
    try:
        if req_fc in (1, 2):
            n = resp[2]
            bits = [(resp[3 + i // 8] >> (i % 8)) & 1 for i in range(n * 8)]
            return True, bits
        if req_fc in (3, 4):
            n = resp[2] // 2
            return True, [(resp[3 + 2 * i] << 8) | resp[4 + 2 * i] for i in range(n)]
    except IndexError:
        return False, "应答帧长度异常"
    return True, []


def parse_int(text, default=None):
    t = str(text).strip()
    if not t:
        if default is None:
            raise ValueError("空值")
        return default
    if t.lower().startswith("0x"):
        return int(t, 16)
    return int(t, 10)


def parse_addr(text):
    """地址输入：直接按协议地址解析（十进制或 0x 十六进制），范围 0-65535，不做任何换算。"""
    try:
        n = parse_int(text)
    except ValueError:
        raise ValueError("地址格式错")
    if not 0 <= n <= 0xFFFF:
        raise ValueError("地址超出 0-65535")
    return n


def type_qty(tname):
    """该类型占几个寄存器"""
    return 2 if tname.startswith("32") else 1


def decode_regs(tname, regs, swap=False):
    """寄存器 -> 数值。swap=True 时两个字交换（ABCD 最高字在前，CDAB 反之）"""
    if tname == "16位无符号":
        return regs[0]
    if tname == "16位有符号":
        v = regs[0]
        return v - 0x10000 if v & 0x8000 else v
    hi, lo = (regs[1], regs[0]) if swap else (regs[0], regs[1])
    word = (hi << 16) | lo
    if tname == "32位无符号":
        return word
    if tname == "32位有符号":
        return word - 0x100000000 if word & 0x80000000 else word
    return struct.unpack(">f", word.to_bytes(4, "big"))[0]


def encode_regs(tname, text, swap=False):
    """输入文本 -> 寄存器列表（1 个或 2 个）"""
    raw = str(text).strip()
    if not raw:
        raise ValueError("空值")
    if tname == "32位浮点":
        try:
            f = float(raw)
        except ValueError:
            raise ValueError("浮点格式错")
        word = struct.unpack(">I", struct.pack(">f", f))[0]
    else:
        try:
            v = parse_int(raw)
        except ValueError:
            raise ValueError("数值格式错")
        if tname == "16位无符号":
            if not 0 <= v <= 0xFFFF:
                raise ValueError("值超出 0-65535")
            return [v]
        if tname == "16位有符号":
            if not -0x8000 <= v <= 0x7FFF:
                raise ValueError("值超出 -32768~32767")
            return [v & 0xFFFF]
        if tname == "32位无符号":
            if not 0 <= v <= 0xFFFFFFFF:
                raise ValueError("值超出 0-4294967295")
            word = v
        else:
            if not -0x80000000 <= v <= 0x7FFFFFFF:
                raise ValueError("值超出 32 位有符号范围")
            word = v & 0xFFFFFFFF
    hi, lo = word >> 16, word & 0xFFFF
    return [lo, hi] if swap else [hi, lo]


def fmt_val(v):
    return "%.7g" % v if isinstance(v, float) else str(v)


def parse_hex_frame(text, with_crc=True):
    """HEX 文本 -> 字节；with_crc=True 时自动补 CRC"""
    t = "".join(str(text).replace(",", " ").replace("0X", " ").replace("0x", " ").split())
    if not t:
        raise ValueError("报文为空")
    if len(t) % 2:
        raise ValueError("HEX 位数不是偶数")
    try:
        body = bytes.fromhex(t)
    except ValueError:
        raise ValueError("含非 HEX 字符")
    if not body:
        raise ValueError("报文为空")
    if len(body) + 2 > 256:
        raise ValueError("RTU 一帧最多 256 字节")
    return add_crc(body) if with_crc else body


def make_read_frame(slave, fc, addr, qty):
    return add_crc(bytes((slave, fc, addr >> 8 & 0xFF, addr & 0xFF, qty >> 8 & 0xFF, qty & 0xFF)))


def make_write_frame(slave, fc, addr, val):
    hi, lo = addr >> 8 & 0xFF, addr & 0xFF
    if fc == 6:
        return add_crc(bytes((slave, 6, hi, lo, val >> 8 & 0xFF, val & 0xFF)))
    if fc == 5:
        return add_crc(bytes((slave, 5, hi, lo)) + (b"\xFF\x00" if val else b"\x00\x00"))
    if fc == 16:
        v = val & 0xFFFF
        return add_crc(bytes((slave, 16, hi, lo, 0, 1, 2, v >> 8, v & 0xFF)))
    if fc == 15:
        return add_crc(bytes((slave, 15, hi, lo, 0, 1, 1)) + (b"\x01" if val else b"\x00"))
    raise ValueError("功能码 %s 不支持写" % fc)


def make_write_regs_frame(slave, addr, vals):
    """FC16 写多个寄存器（vals 是 0-65535 的整数列表，1-123 个）"""
    n = len(vals)
    if not 1 <= n <= 123:
        raise ValueError("一次写 1-123 个寄存器")
    body = b"".join((v & 0xFFFF).to_bytes(2, "big") for v in vals)
    return add_crc(bytes((slave, 16, addr >> 8 & 0xFF, addr & 0xFF,
                          n >> 8 & 0xFF, n & 0xFF, len(body))) + body)


# ============================ 总线监控 ============================

def frame_gap(baud):
    """判断一帧结束的空闲间隔（秒）：3.5 个字符时间，至少 1.75 ms"""
    try:
        b = int(baud)
    except (TypeError, ValueError):
        b = 9600
    return max(0.00175, 3.5 * 11.0 / max(b, 1))


def parse_mask(text):
    """解析屏蔽站号：3,5,10-20 这种写法；空 → 空集合；写错 → None"""
    txt = (text or "").replace("，", ",").replace(" ", "").replace("\t", "")
    if not txt:
        return set()
    out = set()
    for part in txt.split(","):
        if not part:
            continue
        if "-" in part:
            a, b = part.split("-", 1)
            try:
                a, b = int(a), int(b)
            except ValueError:
                return None
            if a > b:
                a, b = b, a
            out.update(range(a, b + 1))
        else:
            try:
                out.add(int(part))
            except ValueError:
                return None
    return out


def parse_bus_frame(frame):
    """按帧结构判断请求/应答。看不出结构就返回 None（噪声帧）。
    返回 dict：sid / fc / dir / addr / qty / val / crc / exc / raw
    """
    if len(frame) < 4:
        return None
    d = {"sid": frame[0], "fc": frame[1], "dir": "未知", "addr": None, "qty": None,
         "val": None, "crc": crc_ok(frame), "exc": None, "raw": frame}
    if len(frame) < 5:
        return d
    fc = d["fc"]
    body = frame[3:-2]
    if not d["crc"]:
        return d
    if fc & 0x80:                                   # 异常应答：站号 功能码|0x80 异常码 CRC
        d["dir"] = "应答"
        d["exc"] = frame[2]
    elif fc in (1, 2, 3, 4):
        if len(frame) == 8:                         # 请求：站号 功能码 地址 数量 CRC
            d["dir"] = "请求"
            d["addr"] = frame[2] << 8 | frame[3]
            d["qty"] = frame[4] << 8 | frame[5]
        elif len(frame) == 5 + frame[2]:            # 应答：站号 功能码 字节数 数据 CRC
            d["dir"] = "应答"
            d["qty"] = frame[2] // 2 if fc in (3, 4) else frame[2] * 8
            if fc in (3, 4) and len(body) >= 2:
                d["val"] = body[0] << 8 | body[1]
    elif fc in (5, 6):                              # 写单个：请求与应答同构，判断不了方向
        if len(frame) == 8:
            d["addr"] = frame[2] << 8 | frame[3]
            d["val"] = frame[4] << 8 | frame[5]
    elif fc in (15, 16):
        if len(frame) == 8:                         # 应答：回显地址与数量
            d["dir"] = "应答"
            d["addr"] = frame[2] << 8 | frame[3]
            d["qty"] = frame[4] << 8 | frame[5]
        elif len(frame) >= 9 and len(frame) == 9 + frame[6]:
            d["dir"] = "请求"
            d["addr"] = frame[2] << 8 | frame[3]
            d["qty"] = frame[4] << 8 | frame[5]
    return d


def frame_masked(d, sids, hide_req, hide_rsp):
    """命中屏蔽条件返回 True：这种帧完全不处理"""
    if d is None:
        return False
    if d["sid"] in sids:
        return True
    if hide_req and d["dir"] == "请求":
        return True
    if hide_rsp and d["dir"] == "应答":
        return True
    return False


def bus_frame_at(buf, i):
    """buf[i] 开头如果是一帧完整合法的帧，返回它的字节数，否则 None。
    先按结构算长度（请求/应答看功能码），再用 CRC 认；认不出的功能码就按 CRC 找最短合法帧。
    """
    m = len(buf) - i
    if m < 5:
        return None
    fc = buf[i + 1]
    cand = []
    if fc & 0x80:                                   # 异常应答：站号 功能码|0x80 异常码 CRC
        cand.append(5)
    elif fc in (1, 2, 3, 4):
        cand.append(8)                              # 请求：站号 功能码 地址 数量 CRC
        bc = buf[i + 2]
        if 2 <= bc <= 250:
            cand.append(5 + bc)                     # 应答：站号 功能码 字节数 数据 CRC
    elif fc in (5, 6):
        cand.append(8)
    elif fc in (15, 16):
        cand.append(8)                              # 应答：回显地址与数量
        if m > 6:
            bc = buf[i + 6]
            if 1 <= bc <= 250:
                cand.append(9 + bc)                 # 请求：带字节数与数据
    for L in cand:
        if L <= m and crc_ok(bytes(buf[i:i + L])):
            return L
    if 1 <= buf[i] <= 247:                          # 兜底：不认识的帧按 CRC 硬找
        for L in range(5, min(m, 260) + 1):
            if crc_ok(bytes(buf[i:i + L])):
                return L
    return None


def split_bus_frames(buf):
    """把收到的字节流拆成一帧一帧：靠 CRC 认帧，不靠空闲间隔。
    总线上连着发好几帧（中间没有 3.5 字符静默）也能拆开。
    返回 (帧列表, 没拆成的尾部字节)
    """
    frames = []
    i = 0
    end = 0
    n = len(buf)
    while i < n:
        L = bus_frame_at(buf, i)
        if L:
            frames.append(bytes(buf[i:i + L]))
            i += L
            end = i
        else:
            i += 1
    return frames, bytes(buf[end:])


def read_frame_from(ser, timeout, want_len_fn):
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        n = ser.in_waiting
        chunk = ser.read(n if n else 1)
        if chunk:
            buf += chunk
            need = want_len_fn(buf)
            if need and len(buf) >= need:
                return buf[:need]
    return buf


# ============================ 界面 ============================

class App:
    def __init__(self, root):
        self.root = root
        self.ser = None
        self.io_lock = threading.Lock()
        self.msgq = queue.Queue()
        self.slave = SlaveDevice()
        self.slave_stop = False
        self.slave_thread = None
        self.busy = False
        self.rows = []
        self.wrec = {}          # (区, 地址) → Treeview 行 iid
        self.port_map = {}
        self.tx_count = self.rx_count = self.err_count = 0
        self.log_backlog = []   # 日志暂停刷新时积压的行
        # 监控
        self.mon_thread = None
        self.mon_stop = False
        self.mon_total = self.mon_ok = self.mon_bad = self.mon_noise = self.mon_exc = 0
        self.mon_iids = []          # 监控表行 iid，按插入顺序，用来裁上限
        self.mon_hist = []          # 最近 1 秒的帧时间戳，算帧率
        self.sid_rows = {}          # 站号 → 统计 dict
        self.sid_iids = {}          # 站号 → 统计表行 iid
        self.pending = {}           # 站号 → 发请求的时间（等应答，超 1 秒算超时）
        self._build()
        self.refresh_ports()
        self.load_config(quiet=True)
        self._pump()
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------- 布局 ----------
    def _build(self):
        r = self.root
        r.title(APP_TITLE)
        # 按屏幕算，不写死尺寸：1366×768 的笔记本也放得下
        sw, sh = r.winfo_screenwidth(), r.winfo_screenheight()
        self.win_default = (min(1200, max(880, sw - 60)), min(900, max(560, sh - 140)))
        r.geometry("%dx%d" % self.win_default)
        r.minsize(880, 520)
        self.log_h = 220            # 日志区高度（可拖，存配置）
        try:
            ttk.Style().theme_use("vista")
        except Exception:
            pass
        ttk.Style().configure(".", font=FONT)

        self.var_port = tk.StringVar()
        self.var_baud = tk.StringVar(value="9600")
        self.var_stop = tk.StringVar(value="1")
        self.var_parity = tk.StringVar(value="无 N")
        self.var_slave = tk.StringVar(value="1")
        self.var_mode = tk.StringVar(value="master")
        self.var_poll = tk.BooleanVar(value=False)
        self.var_interval = tk.StringVar(value="500")
        self.var_byteorder = tk.StringVar(value="ABCD")

        self._build_port_bar()

        # 上下可拖：上面的页面 + 下面的报文日志
        self.vpan = ttk.PanedWindow(r, orient="vertical")
        self.vpan.pack(fill="both", expand=True, padx=8, pady=2)
        self.frm_body = ttk.Frame(self.vpan)
        self.vpan.add(self.frm_body, weight=4)
        self.frm_master = ttk.LabelFrame(self.frm_body, text=" 主机：地址表（20 行） ")
        self.frm_slave = ttk.LabelFrame(self.frm_body, text=" 从机模拟：数据表 ")
        self.frm_monitor = ttk.LabelFrame(self.frm_body, text=" 总线监控（只听不发） ")
        self._build_master()
        self._build_slave()
        self._build_monitor()
        self.frm_master.pack(fill="both", expand=True)

        self._build_log()
        self._log_h_applied = False
        self.vpan.bind("<Configure>", self._on_vpan_configure)
        self.root.after(150, self.apply_log_height)

    def _on_vpan_configure(self, _e=None):
        """第一次拿到真实高度后再摆日志区，不然算出来的分隔位置是错的"""
        if getattr(self, "_log_h_applied", False):
            return
        if self.vpan.winfo_height() > 260:
            self.apply_log_height()
            self._log_h_applied = True

    def apply_log_height(self):
        """把日志区高度设成配置里的值（默认 220px），并夹到窗口内"""
        try:
            total = self.vpan.winfo_height()
            if total <= 120:
                return
            want = max(80, min(int(self.log_h), total - 200))
            self.vpan.sashpos(0, total - want)
        except Exception:
            pass

    def _build_port_bar(self):
        box = ttk.LabelFrame(self.root, text=" 串口设置 ")
        box.pack(fill="x", padx=8, pady=(8, 2))
        r1 = ttk.Frame(box)
        r1.pack(fill="x", padx=6, pady=(2, 6))

        ttk.Label(r1, text="端口").pack(side="left")
        self.cb_port = ttk.Combobox(r1, width=22, state="readonly", textvariable=self.var_port)
        self.cb_port.pack(side="left", padx=(2, 3))
        ttk.Button(r1, text="刷新", width=6, command=self.refresh_ports).pack(side="left")

        ttk.Label(r1, text="    波特率").pack(side="left")
        self.cb_baud = ttk.Combobox(r1, width=8, state="readonly", values=(
            "1200", "2400", "4800", "9600", "19200", "38400", "57600", "115200"),
            textvariable=self.var_baud)
        self.cb_baud.pack(side="left", padx=2)

        ttk.Label(r1, text="  数据位").pack(side="left")
        ttk.Label(r1, text="8").pack(side="left", padx=(2, 0))

        ttk.Label(r1, text="  停止位").pack(side="left")
        ttk.Combobox(r1, width=4, state="readonly", values=("1", "2"),
                     textvariable=self.var_stop).pack(side="left", padx=2)

        ttk.Label(r1, text="  校验").pack(side="left")
        ttk.Combobox(r1, width=7, state="readonly", values=("无 N", "偶 E", "奇 O"),
                     textvariable=self.var_parity).pack(side="left", padx=2)

        ttk.Label(r1, text="  站号").pack(side="left")
        ttk.Spinbox(r1, from_=1, to=247, width=6, textvariable=self.var_slave).pack(side="left", padx=2)

        ttk.Label(r1, text="  模式").pack(side="left")
        ttk.Radiobutton(r1, text="主机", value="master", variable=self.var_mode,
                        command=self.on_mode).pack(side="left", padx=(4, 0))
        ttk.Radiobutton(r1, text="从机", value="slave", variable=self.var_mode,
                        command=self.on_mode).pack(side="left", padx=(4, 0))
        ttk.Radiobutton(r1, text="监控", value="monitor", variable=self.var_mode,
                        command=self.on_mode).pack(side="left", padx=(4, 0))

        self.btn_open = ttk.Button(r1, text="打开串口", width=10, command=self.toggle_port)
        self.btn_open.pack(side="left", padx=10)
        self.lb_state = tk.Label(r1, text="● 未连接", fg="#888888", font=FONT)
        self.lb_state.pack(side="left")

        r2 = ttk.Frame(box)
        r2.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Button(r2, text="保存配置", width=9, command=self.save_config).pack(side="left")
        ttk.Button(r2, text="加载配置", width=9, command=self.load_config).pack(side="left", padx=4)
        ttk.Label(r2, text="配置文件 %s（与程序同目录，关窗口自动保存）" % CFG_NAME,
                  foreground="#777777").pack(side="left", padx=8)

    def _build_master(self):
        holder = self.frm_master

        # 底部按钮栏固定不动，20 行地址表放在可滚动区域里（小屏幕也能看全）
        bar = ttk.Frame(holder)
        bar.pack(side="bottom", fill="x", padx=4, pady=(2, 4))
        ttk.Button(bar, text="读全部", command=lambda: self.start_op("read", list(range(20)))).pack(
            side="left")
        ttk.Button(bar, text="写全部", command=lambda: self.start_op("write", list(range(20)))).pack(
            side="left", padx=4)
        ttk.Button(bar, text="读选中", command=lambda: self.start_op("read", self.checked())).pack(
            side="left")
        ttk.Button(bar, text="写选中", command=lambda: self.start_op("write", self.checked())).pack(
            side="left", padx=4)
        ttk.Button(bar, text="清空状态", command=self.clear_status).pack(side="left")
        ttk.Button(bar, text="扫描站号", command=self.scan_slaves).pack(side="left", padx=(12, 0))
        ttk.Label(bar, text="  字节序").pack(side="left")
        ttk.Combobox(bar, width=6, state="readonly", values=BYTE_ORDERS,
                     textvariable=self.var_byteorder).pack(side="left", padx=2)

        ttk.Checkbutton(bar, text="自动轮询", variable=self.var_poll,
                        command=self.on_poll).pack(side="left", padx=(20, 2))
        ttk.Combobox(bar, width=6, state="readonly", values=("200", "500", "1000", "2000", "5000"),
                     textvariable=self.var_interval).pack(side="left")
        ttk.Label(bar, text="ms").pack(side="left", padx=(2, 0))

        canvas = tk.Canvas(holder, highlightthickness=0, borderwidth=0,
                           bg=ttk.Style().lookup("TFrame", "background") or "#f0f0f0")
        sbv = ttk.Scrollbar(holder, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=sbv.set)
        sbv.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        f = ttk.Frame(canvas)
        win = canvas.create_window((0, 0), window=f, anchor="nw")
        f.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))

        def _wheel(e):
            canvas.yview_scroll(int(-e.delta / 120), "units")

        canvas.bind("<Enter>", lambda e: canvas.bind_all("<MouseWheel>", _wheel))
        canvas.bind("<Leave>", lambda e: canvas.unbind_all("<MouseWheel>"))

        head = ("✓", "#", "读写", "功能区", "地址(0-65535)", "功能码", "类型", "值 / 读结果", "状态")
        for c, t in enumerate(head):
            tk.Label(f, text=t, font=FONT, anchor="w").grid(
                row=0, column=c, sticky="w", padx=3, pady=(4, 2))

        for i in range(20):
            rw = i + 1
            chk = tk.BooleanVar(value=(i < 8))
            cb_zone = ttk.Combobox(f, width=5, state="readonly", values=("4x", "3x", "0x", "1x"))
            cb_zone.set("4x")
            ent_addr = tk.StringVar(value=str(i))
            cb_fc = ttk.Combobox(f, width=16, state="readonly", values=ZONE_ITEMS["4x"])
            cb_fc.set(ZONE_ITEMS["4x"][0])
            cb_type = ttk.Combobox(f, width=11, state="readonly", values=TYPE_LIST)
            cb_type.set(TYPE_LIST[0])
            ent_val = tk.StringVar(value="0")
            lb_st = tk.Label(f, text="—", fg="#888888", font=FONT, anchor="w")
            row = {"chk": chk, "zone": cb_zone, "addr": ent_addr, "fc": cb_fc,
                   "type": cb_type, "val": ent_val, "status": lb_st}
            self.rows.append(row)

            tk.Checkbutton(f, variable=chk).grid(row=rw, column=0, sticky="w", padx=2)
            tk.Label(f, text=str(rw), font=FONT, width=3, anchor="w").grid(
                row=rw, column=1, sticky="w")
            op = ttk.Frame(f)
            op.grid(row=rw, column=2, sticky="w", padx=(2, 6))
            ttk.Button(op, text="读", width=3, command=lambda n=i: self.start_op("read", [n])).pack(
                side="left")
            ttk.Button(op, text="写", width=3, command=lambda n=i: self.start_op("write", [n])).pack(
                side="left", padx=(3, 0))
            cb_zone.grid(row=rw, column=3, sticky="w", padx=2, pady=1)
            ttk.Entry(f, width=9, textvariable=ent_addr).grid(row=rw, column=4, sticky="w", padx=2)
            cb_fc.grid(row=rw, column=5, sticky="w", padx=2)
            cb_type.grid(row=rw, column=6, sticky="w", padx=2)
            ttk.Entry(f, width=12, textvariable=ent_val).grid(row=rw, column=7, sticky="w", padx=2)
            lb_st.grid(row=rw, column=8, sticky="w", padx=2)

            cb_zone.bind("<<ComboboxSelected>>",
                         lambda e, n=i: self.on_zone_change(n))
            cb_fc.bind("<<ComboboxSelected>>",
                       lambda e, n=i: self.on_fc_change(n))

        f.columnconfigure(9, weight=1)

    def _build_slave(self):
        f = self.frm_slave
        bar = ttk.Frame(f)
        bar.pack(fill="x", padx=6, pady=4)
        ttk.Label(bar, text="每行格式：地址 值（例：0 123 或 41200:12）。地址直接填协议地址 0-65535，"
                            "写多少就是多少，不做换算；也可以用 0x 开头的十六进制。").pack(
            side="left")
        ttk.Button(bar, text="应用数据", command=self.apply_slave_text).pack(side="right")
        ttk.Button(bar, text="重新载入", command=self.load_slave_text).pack(side="right", padx=4)

        pan = ttk.PanedWindow(f, orient="horizontal")
        pan.pack(fill="both", expand=True, padx=6, pady=(0, 6))

        nb = ttk.Notebook(pan)
        pan.add(nb, weight=3)
        self.slave_texts = {}
        for key, title in (("regs4", "保持寄存器 4x"), ("coils0", "线圈 0x"),
                           ("regs3", "输入寄存器 3x"), ("dis1", "离散输入 1x")):
            page = ttk.Frame(nb)
            nb.add(page, text=title)
            txt = tk.Text(page, height=9, font=FONT_MONO, wrap="none", undo=True)
            sb = ttk.Scrollbar(page, command=txt.yview)
            txt.configure(yscrollcommand=sb.set)
            sb.pack(side="right", fill="y")
            txt.pack(side="left", fill="both", expand=True)
            self.slave_texts[key] = txt

        box = ttk.LabelFrame(pan, text=" 主机写入记录（双击「值」可修改） ")
        pan.add(box, weight=2)
        ttk.Button(box, text="清空记录", command=self.clear_wrec).pack(anchor="e", padx=4, pady=2)
        wrap = ttk.Frame(box)
        wrap.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        self.wrec_tree = ttk.Treeview(wrap, columns=("zone", "addr", "val", "fc", "time"),
                                      show="headings", height=12)
        for col, txt, w in (("zone", "区", 40), ("addr", "地址", 90), ("val", "值", 90),
                            ("fc", "功能码", 70), ("time", "时间", 90)):
            self.wrec_tree.heading(col, text=txt)
            self.wrec_tree.column(col, width=w, anchor="center", stretch=(col == "addr"))
        ws = ttk.Scrollbar(wrap, command=self.wrec_tree.yview)
        self.wrec_tree.configure(yscrollcommand=ws.set)
        ws.pack(side="right", fill="y")
        self.wrec_tree.pack(side="left", fill="both", expand=True)
        self.wrec_tree.bind("<Double-1>", self.on_wrec_dclick)
        self.slave.on_write = self.on_slave_write

    def _build_monitor(self):
        f = self.frm_monitor
        bar = ttk.Frame(f)
        bar.pack(fill="x", padx=6, pady=(4, 2))

        ttk.Label(bar, text="屏蔽站号").pack(side="left")
        self.var_mask = tk.StringVar()
        self.ent_mask = ttk.Entry(bar, width=16, textvariable=self.var_mask)
        self.ent_mask.pack(side="left", padx=(2, 4))
        ttk.Label(bar, text="如 3,5,10-20，留空=不屏蔽",
                  foreground="#777777").pack(side="left")
        self.var_maskreq = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="屏蔽请求", variable=self.var_maskreq).pack(side="left", padx=(12, 0))
        self.var_maskrsp = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="屏蔽应答", variable=self.var_maskrsp).pack(side="left", padx=(6, 0))

        ttk.Button(bar, text="导出 txt", command=self.export_monitor).pack(side="right")
        ttk.Button(bar, text="清空监控", command=self.clear_monitor).pack(side="right", padx=4)
        self.var_monfollow = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="自动滚动", variable=self.var_monfollow).pack(side="right", padx=8)
        self.lb_mon = ttk.Label(bar, text="帧 0  有效 0  CRC错 0  异常 0  0 帧/秒")
        self.lb_mon.pack(side="right", padx=8)

        pan = ttk.PanedWindow(f, orient="horizontal")
        pan.pack(fill="both", expand=True, padx=6, pady=(2, 6))

        box1 = ttk.Frame(pan)
        pan.add(box1, weight=3)
        cols = (("time", "时间", 70), ("dir", "方向", 50), ("sid", "站号", 45),
                ("fc", "功能码", 62), ("addr", "地址", 70), ("val", "数量/值", 80),
                ("crc", "CRC", 45), ("raw", "原始报文", 240))
        self.mon_tree = ttk.Treeview(box1, columns=[c[0] for c in cols],
                                     show="headings", height=8)
        for name, txt, w in cols:
            self.mon_tree.heading(name, text=txt)
            self.mon_tree.column(name, width=w, anchor="w", stretch=(name == "raw"))
        self.mon_tree.tag_configure("exc", foreground="#c62828")
        self.mon_tree.tag_configure("bad", foreground="#a05a00")
        msb = ttk.Scrollbar(box1, command=self.mon_tree.yview)
        self.mon_tree.configure(yscrollcommand=msb.set)
        msb.pack(side="right", fill="y")
        self.mon_tree.pack(side="left", fill="both", expand=True)

        rbox = ttk.PanedWindow(pan, orient="vertical")
        pan.add(rbox, weight=2)

        box2 = ttk.LabelFrame(rbox, text=" 各站号 ")
        rbox.add(box2, weight=3)
        scols = (("sid", "站号", 48), ("req", "请求", 48), ("rsp", "应答", 48),
                 ("to", "超时", 48), ("last", "最后应答", 80))
        self.sid_tree = ttk.Treeview(box2, columns=[c[0] for c in scols],
                                     show="headings", height=6)
        for name, txt, w in scols:
            self.sid_tree.heading(name, text=txt)
            self.sid_tree.column(name, width=w, anchor="center")
        ssb = ttk.Scrollbar(box2, command=self.sid_tree.yview)
        self.sid_tree.configure(yscrollcommand=ssb.set)
        ssb.pack(side="right", fill="y")
        self.sid_tree.pack(side="left", fill="both", expand=True)

        box3 = ttk.LabelFrame(rbox, text=" 异常应答 ")
        rbox.add(box3, weight=2)
        ecols = (("time", "时间", 70), ("sid", "站号", 45),
                 ("fc", "功能码", 62), ("text", "异常", 150))
        self.exc_tree = ttk.Treeview(box3, columns=[c[0] for c in ecols],
                                     show="headings", height=4)
        for name, txt, w in ecols:
            self.exc_tree.heading(name, text=txt)
            self.exc_tree.column(name, width=w, anchor="w")
        esb = ttk.Scrollbar(box3, command=self.exc_tree.yview)
        self.exc_tree.configure(yscrollcommand=esb.set)
        esb.pack(side="right", fill="y")
        self.exc_tree.pack(side="left", fill="both", expand=True)

    def _build_log(self):
        box = ttk.LabelFrame(self.vpan, text=" 报文日志 ")
        self.vpan.add(box, weight=3)
        bar = ttk.Frame(box)
        bar.pack(fill="x", padx=6, pady=(2, 0))
        ttk.Button(bar, text="清空日志", command=self.clear_log).pack(side="left")
        self.var_hexonly = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="仅显示报文", variable=self.var_hexonly).pack(side="left", padx=8)
        self.var_follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="自动滚动", variable=self.var_follow).pack(side="left")
        self.var_pauselog = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="暂停刷新", variable=self.var_pauselog,
                        command=self.on_pause_log).pack(side="left", padx=8)
        ttk.Button(bar, text="滚到底部", command=self.scroll_log_end).pack(side="left")
        self.lb_count = ttk.Label(bar, text="TX 0  RX 0  错 0")
        self.lb_count.pack(side="right")

        bar2 = ttk.Frame(box)
        bar2.pack(fill="x", padx=6, pady=(4, 0))
        ttk.Label(bar2, text="自定义报文").pack(side="left")
        self.ent_raw = tk.StringVar()
        ttk.Entry(bar2, width=44, font=FONT_MONO,
                  textvariable=self.ent_raw).pack(side="left", padx=6)
        self.var_rawcrc = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar2, text="自动加 CRC", variable=self.var_rawcrc).pack(side="left")
        ttk.Button(bar2, text="发送", width=8, command=self.send_raw).pack(side="left", padx=6)
        ttk.Button(bar2, text="清空", width=6,
                   command=lambda: self.ent_raw.set("")).pack(side="left")
        ttk.Label(bar2, text="例 01 03 00 00 00 01", foreground="#777777").pack(
            side="left", padx=8)

        wrap = ttk.Frame(box)
        wrap.pack(fill="both", expand=True, padx=6, pady=4)
        self.txt_log = tk.Text(wrap, height=11, font=FONT_MONO, wrap="none")
        sb = ttk.Scrollbar(wrap, command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt_log.pack(side="left", fill="both", expand=True)
        self.txt_log.tag_configure("tx", foreground="#1565c0")
        self.txt_log.tag_configure("rx", foreground="#1a7f37")
        self.txt_log.tag_configure("err", foreground="#c62828")
        self.txt_log.tag_configure("info", foreground="#777777")

    # ---------- 串口 ----------
    def refresh_ports(self):
        self.port_map.clear()
        items = []
        try:
            for p in sorted(list_ports.comports(), key=lambda x: x.device):
                label = "%s  %s" % (p.device, p.description or "")
                items.append(label.strip())
                self.port_map[label.strip()] = p.device
        except Exception as e:
            self.log_line("枚举串口失败: %s" % e, "err")
        self.cb_port["values"] = items
        if items and self.var_port.get() not in items:
            self.var_port.set(items[0])
        if not items:
            self.var_port.set("")
            self.log_line("未发现串口设备", "err")

    def toggle_port(self):
        if self.ser:
            self.close_port()
            return
        label = self.var_port.get()
        dev = self.port_map.get(label, label.split("　")[0].split()[0] if label else "")
        if not dev:
            messagebox.showwarning("提示", "请先选择串口")
            return
        parity = {"无 N": serial.PARITY_NONE, "偶 E": serial.PARITY_EVEN,
                  "奇 O": serial.PARITY_ODD}[self.var_parity.get()]
        stopbits = serial.STOPBITS_TWO if self.var_stop.get() == "2" else serial.STOPBITS_ONE
        try:
            self.ser = serial.Serial(port=dev, baudrate=int(self.var_baud.get()),
                                     bytesize=serial.EIGHTBITS, parity=parity,
                                     stopbits=stopbits, timeout=0.02, write_timeout=1)
        except Exception as e:
            self.ser = None
            messagebox.showerror("打开串口失败", "无法打开 %s：\n%s" % (dev, e))
            return
        self.btn_open.configure(text="关闭串口")
        self.lb_state.configure(text="● 已连接 %s" % dev, fg="#1a7f37")
        self.log_line("打开 %s  %s bps  8%s%s" % (
            dev, self.var_baud.get(), self.var_parity.get()[:1], self.var_stop.get()), "info")
        if self.var_mode.get() == "slave":
            self.start_slave()
        elif self.var_mode.get() == "monitor":
            self.start_monitor()

    def close_port(self):
        self.var_poll.set(False)
        self.stop_slave()
        self.stop_monitor()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.btn_open.configure(text="打开串口")
        self.lb_state.configure(text="● 未连接", fg="#888888")
        self.log_line("串口已关闭", "info")

    # ---------- 模式 ----------
    def on_mode(self):
        mode = self.var_mode.get()
        self.var_poll.set(False)
        for fr in (self.frm_master, self.frm_slave, self.frm_monitor):
            fr.pack_forget()
        if mode == "slave":
            self.stop_monitor()
            self.frm_slave.pack(fill="both", expand=True)
            self.load_slave_text()
            if self.ser:
                self.start_slave()
            self.log_line("切换到从机模式（本机作为从站应答，站号 %s）" % self.var_slave.get(), "info")
        elif mode == "monitor":
            self.stop_slave()
            self.frm_monitor.pack(fill="both", expand=True)
            if self.ser:
                self.start_monitor()
            self.log_line("切换到监控模式：只听不发，旁听总线上的报文", "info")
        else:
            self.stop_slave()
            self.stop_monitor()
            self.frm_master.pack(fill="both", expand=True)
            self.log_line("切换到主机模式", "info")

    # ---------- 从机 ----------
    def start_slave(self):
        if self.slave_thread and self.slave_thread.is_alive():
            return
        self.slave_stop = False
        self.slave_thread = threading.Thread(target=self._slave_loop, daemon=True)
        self.slave_thread.start()

    def stop_slave(self):
        self.slave_stop = True
        t = self.slave_thread
        if t and t.is_alive():
            t.join(timeout=0.5)
        self.slave_thread = None

    def _slave_loop(self):
        ser = self.ser
        buf = b""
        while not self.slave_stop and ser and ser.is_open:
            try:
                n = ser.in_waiting
                chunk = ser.read(n if n else 1)
            except Exception:
                break
            if not chunk:
                buf = b""
                continue
            buf += chunk
            while buf:
                need = request_len(buf)
                if not need or len(buf) < need:
                    if len(buf) > 300:
                        buf = b""
                    break
                frame, buf = buf[:need], buf[need:]
                if frame[0] != self.slave_id():
                    continue
                resp = self.slave.handle(frame)
                if resp:
                    try:
                        ser.write(resp)
                        ser.flush()
                    except Exception:
                        break
                    self.msgq.put(("log", "RX", frame))
                    self.msgq.put(("log", "TX", resp))

    def slave_id(self):
        try:
            v = int(self.var_slave.get())
            return v if 1 <= v <= 247 else 1
        except ValueError:
            return 1

    # ---------- 监控（只听不发） ----------
    def start_monitor(self):
        if self.mon_thread and self.mon_thread.is_alive():
            return
        self.mon_stop = False
        self.mon_thread = threading.Thread(target=self._monitor_loop,
                                          args=(frame_gap(self.var_baud.get()),),
                                          daemon=True)
        self.mon_thread.start()

    def stop_monitor(self):
        self.mon_stop = True
        t = self.mon_thread
        if t and t.is_alive():
            t.join(timeout=0.5)
        self.mon_thread = None

    def _monitor_loop(self, gap):
        """只读串口。Modbus RTU 里 3.5 个字符时间的静默是帧边界，但有些主站发完一帧
        马上发下一帧、中间没有静默，这时候光靠空闲间隔会把好几帧粘成一坨（CRC 全错）。
        所以这里靠 CRC 认帧：收到字节就按结构拆，拆出一帧就先送出去，剩下的字节留着等下一段。
        """
        ser = self.ser
        buf = bytearray()
        last = 0.0
        while not self.mon_stop and ser and ser.is_open:
            try:
                data = ser.read(128)
            except Exception:
                break
            now = time.time()
            if data:
                buf += data
                last = now
                frames, rest = split_bus_frames(buf)
                if frames:
                    for f in frames:
                        self.msgq.put(("bus", f))
                    buf = bytearray(rest)
            elif buf and now - last > gap:          # 安静下来了还有剩字节：残帧/噪声
                self.msgq.put(("busraw", bytes(buf)))
                del buf[:]

    def _mask_sids(self):
        sids = parse_mask(self.var_mask.get())
        if sids is None:                      # 写法错：红字提示，先当没屏蔽
            self.ent_mask.configure(foreground="#c62828")
            return set()
        self.ent_mask.configure(foreground="#000000")
        return sids

    def on_bus_frame(self, frame):
        d = parse_bus_frame(frame)
        if frame_masked(d, self._mask_sids(), self.var_maskreq.get(), self.var_maskrsp.get()):
            return                            # 屏蔽的帧当它不存在：不显示、不计数、不写日志
        self.mon_total += 1
        ts = time.strftime("%H:%M:%S")
        now = time.time()
        self.mon_hist.append(now)
        while self.mon_hist and now - self.mon_hist[0] > 1.0:
            self.mon_hist.pop(0)

        if d is None:
            self.mon_noise += 1
            row = (ts, "噪声", "", "", "", "", "错", hexs(frame))
            tag = "bad"
        else:
            crc_txt = "对"
            if d["crc"]:
                self.mon_ok += 1
            else:
                self.mon_bad += 1
                crc_txt = "错"
            if d["val"] is not None:
                val_txt = str(d["val"])
            elif d["qty"] is not None:
                val_txt = "%d 个" % d["qty"]
            else:
                val_txt = ""
            row = (ts, d["dir"], str(d["sid"]),
                   "%02X%s" % (d["fc"], " 异常" if d["exc"] else ""),
                   "" if d["addr"] is None else str(d["addr"]),
                   val_txt, crc_txt, hexs(frame))
            tag = "exc" if d["exc"] else ("" if d["crc"] else "bad")
        iid = self.mon_tree.insert("", "end", values=row, tags=(tag,) if tag else ())
        self.mon_iids.append(iid)
        if len(self.mon_iids) > 2000:        # 只留最近 2000 帧
            for old in self.mon_iids[:500]:
                self.mon_tree.delete(old)
            del self.mon_iids[:500]
        if self.var_monfollow.get():
            self.mon_tree.see(iid)

        if d is not None and d["crc"]:
            self._mon_stats(d, ts, now)
        self.lb_mon.configure(text="帧 %d  有效 %d  CRC错 %d  异常 %d  %d 帧/秒" % (
            self.mon_total, self.mon_ok, self.mon_bad, self.mon_exc, len(self.mon_hist)))
        self.log_frame("RX", frame)

    def _mon_stats(self, d, ts, now):
        sid = d["sid"]
        st = self.sid_rows.get(sid)
        if st is None:
            st = {"req": 0, "rsp": 0, "to": 0, "last": "—"}
            self.sid_rows[sid] = st
        if d["exc"]:
            self.mon_exc += 1
            self.exc_tree.insert("", "end", values=(
                ts, sid, "%02X" % d["fc"],
                "异常码 %02X %s" % (d["exc"], EXC_TEXT.get(d["exc"], ""))), tags=("exc",))
            kids = self.exc_tree.get_children()
            if len(kids) > 500:
                self.exc_tree.delete(kids[0])
        if d["dir"] == "请求":
            st["req"] += 1
            self.pending[sid] = now
        elif d["dir"] == "应答":
            st["rsp"] += 1
            st["last"] = ts
            self.pending.pop(sid, None)
        self._render_sid(sid)

    def _render_sid(self, sid):
        st = self.sid_rows[sid]
        vals = (sid, st["req"], st["rsp"], st["to"], st["last"])
        iid = self.sid_iids.get(sid)
        if iid and self.sid_tree.exists(iid):
            self.sid_tree.item(iid, values=vals)
        else:
            self.sid_iids[sid] = self.sid_tree.insert("", "end", values=vals)

    def _tick_timeout(self):
        """请求发出去 1 秒还没应答，算该站号一次超时"""
        if not self.pending or not self.mon_thread:
            return
        now = time.time()
        for sid, t0 in list(self.pending.items()):
            if now - t0 > 1.0:
                st = self.sid_rows.get(sid)
                if st:
                    st["to"] += 1
                    self._render_sid(sid)
                del self.pending[sid]

    def clear_monitor(self):
        for iid in self.mon_tree.get_children():
            self.mon_tree.delete(iid)
        for iid in self.sid_tree.get_children():
            self.sid_tree.delete(iid)
        for iid in self.exc_tree.get_children():
            self.exc_tree.delete(iid)
        self.mon_iids, self.mon_hist, self.pending = [], [], {}
        self.sid_rows, self.sid_iids = {}, {}
        self.mon_total = self.mon_ok = self.mon_bad = self.mon_noise = self.mon_exc = 0
        self.lb_mon.configure(text="帧 0  有效 0  CRC错 0  异常 0  0 帧/秒")

    def export_monitor(self):
        rows = self.mon_tree.get_children()
        if not rows:
            messagebox.showinfo("提示", "监控表还是空的，没有可导出的记录")
            return
        path = filedialog.asksaveasfilename(
            title="导出监控记录", defaultextension=".txt",
            initialfile=time.strftime("modbus_%Y%m%d_%H%M%S.txt"),
            filetypes=(("文本文件", "*.txt"), ("所有文件", "*.*")))
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8-sig") as fp:
                fp.write("时间\t方向\t站号\t功能码\t地址\t数量/值\tCRC\t原始报文\n")
                for iid in rows:
                    fp.write("\t".join(str(v) for v in self.mon_tree.item(iid, "values")) + "\n")
        except Exception as e:
            messagebox.showerror("导出失败", str(e))
            return
        self.log_line("监控记录已导出：%s（%d 行）" % (path, len(rows)), "info")

    def load_slave_text(self):
        for key, txt in self.slave_texts.items():
            tbl = getattr(self.slave, key)
            idxs = list(range(16)) + [i for i, v in enumerate(tbl) if v][:500]
            seen, lines = set(), []
            for i in idxs:
                if i in seen:
                    continue
                seen.add(i)
                lines.append("%d: %d" % (i, tbl[i]))
            txt.delete("1.0", "end")
            txt.insert("1.0", "\n".join(lines))

    def apply_slave_text(self):
        total, skipped = 0, 0
        for key, txt in self.slave_texts.items():
            tbl = getattr(self.slave, key)
            for line in txt.get("1.0", "end").splitlines():
                line = line.strip()
                if not line:
                    continue
                parts = line.replace(":", " ").replace("=", " ").replace(",", " ").replace("\t", " ").split()
                try:
                    if len(parts) < 2:
                        raise ValueError("格式应为「地址 值」")
                    addr = parse_addr(parts[0])
                    raw = parts[1].upper()
                    if raw in ("ON", "TRUE"):
                        val = 1
                    elif raw in ("OFF", "FALSE"):
                        val = 0
                    else:
                        try:
                            val = int(raw, 0)
                        except ValueError:
                            raise ValueError("值格式错")
                except ValueError as e:
                    skipped += 1
                    self.log_line("跳过 %s（%s）" % (line, e), "err")
                    continue
                if key in ("coils0", "dis1"):
                    tbl[addr] = 1 if val else 0
                else:
                    tbl[addr] = val & 0xFFFF
                total += 1
        self.log_line("从机数据已应用 %d 条（跳过 %d 行）；文本框保留原文，改完再点「应用数据」即可"
                      % (total, skipped), "info")

    # ---------- 地址表辅助 ----------
    def checked(self):
        return [i for i, r in enumerate(self.rows) if r["chk"].get()]

    def on_zone_change(self, i):
        row = self.rows[i]
        zone = row["zone"].get()
        items = ZONE_ITEMS[zone]
        row["fc"]["values"] = items
        row["fc"].set(items[0])
        if zone in ("4x", "3x"):
            row["type"]["values"] = TYPE_LIST
            row["type"].configure(state="readonly")
            if row["type"].get() not in TYPE_LIST:
                row["type"].set(TYPE_LIST[0])
        else:
            row["type"]["values"] = (COIL_TYPE,)
            row["type"].set(COIL_TYPE)
            row["type"].configure(state="disabled")

    def on_fc_change(self, i):
        pass

    def set_status(self, i, text, color="#666666"):
        self.rows[i]["status"].configure(text=text, fg=color)

    def clear_status(self):
        for i in range(20):
            self.set_status(i, "—", "#888888")

    # ---------- 读写 ----------
    def start_op(self, action, idxes):
        if not idxes:
            messagebox.showinfo("提示", "请先勾选要操作的行")
            return
        if not self.ser:
            messagebox.showwarning("提示", "请先打开串口")
            return
        if self.busy:
            return
        self.busy = True
        threading.Thread(target=self._worker, args=(action, list(idxes)), daemon=True).start()

    def _worker(self, action, idxes):
        try:
            for i in idxes:
                if action == "read":
                    self._do_read(i)
                else:
                    self._do_write(i)
        finally:
            self.msgq.put(("done",))

    def timeout_s(self):
        try:
            baud = int(self.var_baud.get())
        except ValueError:
            baud = 9600
        return max(0.10, 12 * 11 / baud)

    def _transact(self, frame):
        ser = self.ser
        want = reply_len
        with self.io_lock:
            ser.reset_input_buffer()
            ser.write(frame)
            ser.flush()
            return read_frame_from(ser, self.timeout_s(), want)

    def _do_read(self, i):
        row = self.rows[i]
        zone = row["zone"].get()
        fc = ZONE_READ_FC[zone]
        tname = row["type"].get() if zone in ("4x", "3x") else COIL_TYPE
        qty = type_qty(tname)
        try:
            addr = parse_addr(row["addr"].get())
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            return
        if addr + qty - 1 > 0xFFFF:
            self.msgq.put(("status", i, "地址+字长超出 0-65535", "#c62828"))
            return
        try:
            slave = int(self.var_slave.get().strip())
        except ValueError:
            self.msgq.put(("status", i, "站号格式错", "#c62828"))
            return
        frame = make_read_frame(slave, fc, addr, qty)
        self.msgq.put(("log", "TX", frame))
        try:
            resp = self._transact(frame)
        except Exception as e:
            self.msgq.put(("status", i, "串口错误", "#c62828"))
            self.msgq.put(("logerr", "读 %s 失败: %s" % (hexs(frame), e)))
            return
        if not resp:
            self.msgq.put(("status", i, "超时无应答", "#c62828"))
            return
        self.msgq.put(("log", "RX", resp))
        ok, data = parse_reply(fc, resp)
        if not ok:
            self.msgq.put(("status", i, str(data), "#c62828"))
            return
        if len(data) < qty:
            self.msgq.put(("status", i, "应答数据不足", "#c62828"))
            return
        if zone in ("0x", "1x"):
            text = str(data[0])
        else:
            text = fmt_val(decode_regs(tname, data, self.var_byteorder.get() == "CDAB"))
        self.msgq.put(("value", i, text))
        self.msgq.put(("status", i, "读成功", "#1a7f37"))

    def _do_write(self, i):
        row = self.rows[i]
        zone = row["zone"].get()
        if zone in ("3x", "1x"):
            self.msgq.put(("status", i, "只读区不可写", "#c62828"))
            return
        try:
            fc = int(row["fc"].get().split()[0], 16)
        except (ValueError, IndexError):
            self.msgq.put(("status", i, "功能码无效", "#c62828"))
            return
        if fc not in WRITE_FCS:
            self.msgq.put(("status", i, "该区不可写", "#c62828"))
            return
        try:
            addr = parse_addr(row["addr"].get())
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            return
        try:
            slave = int(self.var_slave.get().strip())
        except ValueError:
            self.msgq.put(("status", i, "站号格式错", "#c62828"))
            return
        try:
            if zone == "0x":
                val = parse_int(row["val"].get(), 0)
                if val not in (0, 1):
                    raise ValueError("线圈值只能是 0 或 1")
                frame = make_write_frame(slave, fc, addr, val)
                fc_used = fc
            else:
                tname = row["type"].get()
                regs = encode_regs(tname, row["val"].get(),
                                   self.var_byteorder.get() == "CDAB")
                if addr + len(regs) - 1 > 0xFFFF:
                    raise ValueError("地址+字长超出 0-65535")
                if len(regs) > 1 or fc == 16:
                    frame = make_write_regs_frame(slave, addr, regs)
                    fc_used = 16
                else:
                    frame = make_write_frame(slave, 6, addr, regs[0])
                    fc_used = 6
        except ValueError as e:
            self.msgq.put(("status", i, str(e), "#c62828"))
            return
        self.msgq.put(("log", "TX", frame))
        try:
            resp = self._transact(frame)
        except Exception as e:
            self.msgq.put(("status", i, "串口错误", "#c62828"))
            self.msgq.put(("logerr", "写 %s 失败: %s" % (hexs(frame), e)))
            return
        if not resp:
            self.msgq.put(("status", i, "超时无应答", "#c62828"))
            return
        self.msgq.put(("log", "RX", resp))
        if not crc_ok(resp):
            self.msgq.put(("status", i, "CRC 校验错", "#c62828"))
            return
        if resp[1] == (fc_used | 0x80):
            code = resp[2]
            self.msgq.put(("status", i, "异常码%02X %s" % (code, EXC_TEXT.get(code, "")), "#c62828"))
            return
        if resp[1] != fc_used:
            self.msgq.put(("status", i, "功能码不符", "#c62828"))
            return
        self.msgq.put(("status", i, "写成功", "#1a7f37"))

    def on_poll(self):
        if self.var_poll.get():
            self._poll_tick()

    def _poll_tick(self):
        if not self.var_poll.get():
            return
        if self.ser and not self.busy and self.var_mode.get() == "master":
            idxes = self.checked() or list(range(20))
            self.start_op("read", idxes)
        self.root.after(max(200, int(self.var_interval.get() or 500)), self._poll_tick)

    # ---------- 站号扫描 ----------
    def scan_slaves(self):
        if not self.ser:
            messagebox.showwarning("提示", "请先打开串口")
            return
        if self.var_mode.get() != "master":
            messagebox.showinfo("提示", "请先切到主机模式再扫描")
            return
        if self.busy:
            messagebox.showinfo("提示", "正在收发数据，稍后再扫")
            return
        if not messagebox.askyesno("扫描站号",
                                   "从 1 扫到 247，每个站号发一帧「读保持寄存器 0」请求。\n"
                                   "没有从站时大约需要 20 秒。现在开始？"):
            return
        self.busy = True
        threading.Thread(target=self._scan_worker, daemon=True).start()

    def _scan_worker(self):
        found = []
        try:
            for sid in range(1, 248):
                ser = self.ser
                if not ser or not ser.is_open:
                    break
                frame = make_read_frame(sid, 3, 0, 1)
                try:
                    with self.io_lock:
                        ser.reset_input_buffer()
                        ser.write(frame)
                        ser.flush()
                        resp = read_frame_from(ser, 0.08, reply_len)
                except Exception:
                    resp = b""
                if resp and len(resp) >= 5 and crc_ok(resp) and resp[0] == sid:
                    found.append(sid)
                    self.msgq.put(("logline", "站号 %d 在线：%s" % (sid, hexs(resp)), "rx"))
                if sid % 25 == 0:
                    self.msgq.put(("logline", "扫描进度 %d/247" % sid, "info"))
        finally:
            self.msgq.put(("scanfound", found))
            self.msgq.put(("done",))

    def on_scan_found(self, found):
        if found:
            text = "、".join(str(x) for x in found)
            self.log_line("扫描完成，在线站号：%s" % ", ".join(str(x) for x in found), "info")
            messagebox.showinfo("扫描完成", "在线站号：%s" % text)
        else:
            self.log_line("扫描完成，没有收到任何应答", "info")
            messagebox.showinfo("扫描完成",
                                "1-247 都没应答。\n请检查接线、波特率、校验位和站号设置。")

    # ---------- 自定义报文 ----------
    def send_raw(self):
        if self.var_mode.get() == "monitor":
            messagebox.showwarning("提示", "监控模式只听不发，先切回主机模式再发报文")
            return
        if not self.ser:
            messagebox.showwarning("提示", "请先打开串口")
            return
        if self.busy:
            return
        try:
            frame = parse_hex_frame(self.ent_raw.get(), self.var_rawcrc.get())
        except ValueError as e:
            messagebox.showwarning("报文格式错", str(e))
            return
        self.busy = True
        threading.Thread(target=self._raw_worker, args=(frame,), daemon=True).start()

    def _raw_worker(self, frame):
        try:
            self.msgq.put(("log", "TX", frame))
            try:
                resp = self._transact(frame)
            except Exception as e:
                self.msgq.put(("logerr", "自定义报文发送失败: %s" % e))
                return
            if not resp:
                self.msgq.put(("logerr", "自定义报文无应答（超时）"))
                return
            self.msgq.put(("log", "RX", resp))
            if not crc_ok(resp):
                self.msgq.put(("logerr", "应答 CRC 校验错"))
        finally:
            self.msgq.put(("done",))

    # ---------- 配置 ----------
    def cfg_path(self):
        return os.path.join(os.path.dirname(os.path.abspath(sys.argv[0])), CFG_NAME)

    def _current_log_h(self):
        try:
            h = self.vpan.winfo_height() - self.vpan.sashpos(0)
            if 60 <= h <= 2000:
                return int(h)
        except Exception:
            pass
        return int(self.log_h)

    def save_config(self, quiet=False):
        data = {
            "port": self.var_port.get(), "baud": self.var_baud.get(),
            "stop": self.var_stop.get(), "parity": self.var_parity.get(),
            "slave": self.var_slave.get(), "mode": self.var_mode.get(),
            "interval": self.var_interval.get(), "byteorder": self.var_byteorder.get(),
            "mask": self.var_mask.get(), "mask_req": bool(self.var_maskreq.get()),
            "mask_rsp": bool(self.var_maskrsp.get()),
            "win": [self.root.winfo_width(), self.root.winfo_height()],
            "logh": self._current_log_h(),
            "rows": [{"chk": bool(r["chk"].get()), "zone": r["zone"].get(),
                      "addr": r["addr"].get(), "fc": r["fc"].get(),
                      "type": r["type"].get(), "val": r["val"].get()} for r in self.rows],
            "tables": {k: {str(i): v for i, v in enumerate(getattr(self.slave, k)) if v}
                       for k in ("regs4", "regs3", "coils0", "dis1")},
        }
        try:
            with open(self.cfg_path(), "w", encoding="utf-8") as fp:
                json.dump(data, fp, ensure_ascii=False, indent=1)
        except Exception as e:
            self.log_line("保存配置失败：%s" % e, "err")
            return False
        if not quiet:
            self.log_line("配置已保存：%s" % self.cfg_path(), "info")
        return True

    def load_config(self, quiet=False):
        p = self.cfg_path()
        if not os.path.exists(p):
            if not quiet:
                self.log_line("没有配置文件：%s" % p, "err")
            return False
        try:
            with open(p, "r", encoding="utf-8") as fp:
                data = json.load(fp)
            for key, var in (("baud", self.var_baud), ("stop", self.var_stop),
                             ("parity", self.var_parity), ("slave", self.var_slave),
                             ("interval", self.var_interval),
                             ("byteorder", self.var_byteorder)):
                if data.get(key) is not None:
                    var.set(str(data[key]))
            for i, r in enumerate((data.get("rows") or [])[:20]):
                row = self.rows[i]
                if r.get("zone") in ZONE_ITEMS:
                    row["zone"].set(r["zone"])
                self.on_zone_change(i)
                if r.get("fc") in row["fc"]["values"]:
                    row["fc"].set(r["fc"])
                if r.get("type") in row["type"]["values"]:
                    row["type"].set(r["type"])
                row["addr"].set(str(r.get("addr", i)))
                row["val"].set(str(r.get("val", "0")))
                row["chk"].set(bool(r.get("chk", i < 8)))
            tables = data.get("tables") or {}
            for k in ("regs4", "regs3", "coils0", "dis1"):
                tbl = getattr(self.slave, k)
                for a, v in (tables.get(k) or {}).items():
                    try:
                        idx = int(a)
                    except (TypeError, ValueError):
                        continue
                    if 0 <= idx < SLAVE_REG_COUNT:
                        tbl[idx] = int(v) & 0xFFFF
            if data.get("port") in self.cb_port["values"]:
                self.var_port.set(data["port"])
            self.var_mask.set(str(data.get("mask", "")))
            self.var_maskreq.set(bool(data.get("mask_req", False)))
            self.var_maskrsp.set(bool(data.get("mask_rsp", False)))
            lh = data.get("logh")
            if isinstance(lh, (int, float)) and 60 <= lh <= 2000:
                self.log_h = int(lh)
            win = data.get("win")
            if isinstance(win, list) and len(win) == 2:
                try:
                    w, h = int(win[0]), int(win[1])
                except (TypeError, ValueError):
                    w = h = 0
                sw = self.root.winfo_screenwidth()
                sh = self.root.winfo_screenheight()
                if w >= 880 and h >= 520:    # 夹到当前屏幕里，换了显示器也不会跑出去
                    self.root.geometry("%dx%d" % (min(w, sw - 20), min(h, sh - 40)))
            self.apply_log_height()
            if data.get("mode") in ("master", "slave", "monitor") and \
                    data["mode"] != self.var_mode.get():
                self.var_mode.set(data["mode"])
                self.on_mode()
        except Exception as e:
            self.log_line("加载配置失败：%s" % e, "err")
            return False
        if not quiet:
            self.log_line("已加载配置：%s" % p, "info")
        return True

    # ---------- 日志与消息泵 ----------
    def _append_log(self, text, tag):
        if self.var_pauselog.get():
            self.log_backlog.append((text, tag))
            if len(self.log_backlog) > 2000:
                del self.log_backlog[:500]
            return
        if tag == "info" and self.var_hexonly.get():
            return
        self.txt_log.insert("end", text, tag)
        if self.var_follow.get():
            self.txt_log.see("end")
        self._trim_log()

    def log_line(self, text, tag="info"):
        ts = time.strftime("%H:%M:%S")
        self._append_log("%s  %s\n" % (ts, text), tag)

    def log_frame(self, direction, frame):
        ts = time.strftime("%H:%M:%S")
        if direction == "TX":
            self.tx_count += 1
        else:
            self.rx_count += 1
        self._append_log("%s %s → %s\n" % (ts, direction, hexs(frame)),
                         "tx" if direction == "TX" else "rx")
        self.lb_count.configure(text="TX %d  RX %d  错 %d" % (self.tx_count, self.rx_count, self.err_count))

    def scroll_log_end(self):
        self.txt_log.see("end")

    def on_pause_log(self):
        """取消暂停时把积压的行补进日志"""
        if not self.var_pauselog.get():
            for text, tag in self.log_backlog:
                self.txt_log.insert("end", text, tag)
            self.log_backlog.clear()
            self.txt_log.see("end")
            self._trim_log()

    def _trim_log(self):
        try:
            if int(self.txt_log.index("end-1c").split(".")[0]) > 1200:
                self.txt_log.delete("1.0", "300.0")
        except Exception:
            pass

    def error_line(self, text):
        self.err_count += 1
        self.lb_count.configure(text="TX %d  RX %d  错 %d" % (self.tx_count, self.rx_count, self.err_count))
        self.log_line(text, "err")

    def _pump(self):
        try:
            while True:
                msg = self.msgq.get_nowait()
                kind = msg[0]
                if kind == "log":
                    self.log_frame(msg[1], msg[2])
                elif kind == "status":
                    self.set_status(msg[1], msg[2], msg[3])
                elif kind == "value":
                    self.rows[msg[1]]["val"].set(msg[2])
                elif kind == "logline":
                    self.log_line(msg[1], msg[2])
                elif kind == "logerr":
                    self.error_line(msg[1])
                elif kind == "done":
                    self.busy = False
                elif kind == "slavewrite":
                    self.record_slave_write(msg[1], msg[2], msg[3])
                elif kind == "scanfound":
                    self.on_scan_found(msg[1])
                elif kind == "bus":
                    self.on_bus_frame(msg[1])
                elif kind == "busraw":
                    if len(msg[1]) >= 4:            # 拆不出帧的残字节：当成一帧坏帧看
                        self.on_bus_frame(msg[1])
        except queue.Empty:
            pass
        if self.mon_thread:
            self._tick_timeout()
        self.root.after(40, self._pump)

    # ---------- 主机写入记录 ----------
    def on_slave_write(self, fc, addr, vals):
        """从机线程里被调用：只投递消息，界面在主线程更新"""
        self.msgq.put(("slavewrite", fc, addr, list(vals)))

    def record_slave_write(self, fc, addr, vals):
        """新地址加一行，已有地址就地改值"""
        zone = "0x" if fc in (5, 15) else "4x"
        ts = time.strftime("%H:%M:%S")
        tree = self.wrec_tree
        for i, v in enumerate(vals):
            a = addr + i
            item = (zone, a, v, "%02X" % fc, ts)
            iid = self.wrec.get((zone, a))
            if iid and tree.exists(iid):
                tree.item(iid, values=item)
            else:
                if len(self.wrec) >= 2000:
                    old = tree.get_children()[:500]
                    tree.delete(*old)
                    for k in [k for k, x in self.wrec.items() if x in old]:
                        del self.wrec[k]
                iid = tree.insert("", "end", values=item)
                self.wrec[(zone, a)] = iid
            tree.see(iid)

    def clear_wrec(self):
        self.wrec_tree.delete(*self.wrec_tree.get_children())
        self.wrec.clear()

    def on_wrec_dclick(self, event):
        tree = self.wrec_tree
        iid = tree.identify_row(event.y)
        if not iid or tree.identify_column(event.x) != "#3":
            return
        zone, addr, val, fc, _ts = tree.item(iid, "values")
        addr = int(addr)
        cur = ("ON" if int(val) else "OFF") if zone == "0x" else str(val)
        new = simpledialog.askstring(
            "修改从机数据",
            "地址 %d（%s）的新值：\n线圈填 ON/OFF，寄存器填 0-65535" % (addr, zone),
            initialvalue=cur, parent=self.root)
        if new is None:
            return
        try:
            if zone == "0x":
                t = new.strip().upper()
                if t in ("ON", "1", "TRUE"):
                    v = 1
                elif t in ("OFF", "0", "FALSE"):
                    v = 0
                else:
                    raise ValueError("线圈只能填 ON/OFF/1/0")
                self.slave.coils0[addr] = v
            else:
                v = parse_int(new)
                if not 0 <= v <= 0xFFFF:
                    raise ValueError("值超出 0-65535")
                self.slave.regs4[addr] = v
        except ValueError as e:
            self.log_line("改值失败：%s" % e, "err")
            return
        self.record_slave_write(int(fc, 16), addr, [v])
        self.log_line("手工改值：%s 地址 %d = %d（从机现在按这个值应答）" % (zone, addr, v), "info")

    def clear_log(self):
        self.txt_log.delete("1.0", "end")
        self.tx_count = self.rx_count = self.err_count = 0
        self.lb_count.configure(text="TX 0  RX 0  错 0")

    def on_close(self):
        try:
            self.save_config(quiet=True)
        except Exception:
            pass
        try:
            self.var_poll.set(False)
            self.stop_slave()
            self.stop_monitor()
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.root.destroy()


# ============================ 自测 ============================

def selftest():
    fails = []
    checks = []

    def chk(name, cond, detail=""):
        checks.append(name)
        if not cond:
            fails.append("%s%s" % (name, ("  →  " + detail) if detail else ""))
        print("  %s  %s%s" % ("[OK]  " if cond else "[FAIL]", name, "" if cond else "  →  " + str(detail)))

    def f(h):
        return hexs(add_crc(bytes.fromhex(h.replace(" ", ""))))

    print("=== 1. CRC16 标准报文 ===")
    chk("01 03 00 00 00 0A → C5 CD", f("01 03 00 00 00 0A") == "01 03 00 00 00 0A C5 CD", f("01 03 00 00 00 0A"))
    chk("01 03 00 00 00 01 → 84 0A", f("01 03 00 00 00 01") == "01 03 00 00 00 01 84 0A", f("01 03 00 00 00 01"))
    chk("11 03 00 6B 00 03 → 76 87", f("11 03 00 6B 00 03") == "11 03 00 6B 00 03 76 87", f("11 03 00 6B 00 03"))
    chk("01 06 00 01 00 03 → 98 0B", f("01 06 00 01 00 03") == "01 06 00 01 00 03 98 0B", f("01 06 00 01 00 03"))
    chk("01 10 ... → 53 FC", f("01 10 00 00 00 02 04 00 0A 01 02") == "01 10 00 00 00 02 04 00 0A 01 02 53 FC",
        f("01 10 00 00 00 02 04 00 0A 01 02"))
    chk("01 05 00 AC FF 00 → 4C 1B", f("01 05 00 AC FF 00") == "01 05 00 AC FF 00 4C 1B", f("01 05 00 AC FF 00"))
    chk("01 01 00 13 00 25 → 0C 14", f("01 01 00 13 00 25") == "01 01 00 13 00 25 0C 14", f("01 01 00 13 00 25"))
    chk("crc_ok 正确帧", crc_ok(bytes.fromhex("010300000001840A")))
    chk("crc_ok 检出坏帧", not crc_ok(bytes.fromhex("010300000001840B")))

    print("=== 2. 组帧 ===")
    chk("make_read_frame(1,3,0,1)", hexs(make_read_frame(1, 3, 0, 1)) == "01 03 00 00 00 01 84 0A",
        hexs(make_read_frame(1, 3, 0, 1)))
    chk("make_write_frame(1,6,1,3)", hexs(make_write_frame(1, 6, 1, 3)) == "01 06 00 01 00 03 98 0B",
        hexs(make_write_frame(1, 6, 1, 3)))
    chk("make_write_frame(1,5,0xAC,1)", hexs(make_write_frame(1, 5, 0xAC, 1)) == "01 05 00 AC FF 00 4C 1B",
        hexs(make_write_frame(1, 5, 0xAC, 1)))
    chk("make_write_frame(1,16,0,10)", "01 10 00 00 00 01 02 00 0A" in hexs(make_write_frame(1, 16, 0, 10)),
        hexs(make_write_frame(1, 16, 0, 10)))

    print("=== 3. 长度推算 ===")
    chk("request_len FC03 = 8", request_len(bytes.fromhex("010300000001")) == 8)
    chk("request_len FC16 = 9+4", request_len(bytes.fromhex("01100000000204")) == 13,
        request_len(bytes.fromhex("01100000000204")))
    chk("request_len 不足 2 字节 = 0", request_len(b"\x01") == 0)
    chk("reply_len FC03 nb=6 = 11", reply_len(bytes.fromhex("010306")) == 11)
    chk("reply_len 异常帧 = 5", reply_len(bytes.fromhex("0183")) == 5)

    print("=== 4. 从机应答 ===")
    dev = SlaveDevice()
    dev.regs4[0:3] = [10, 20, 30]
    r = dev.handle(add_crc(bytes((1, 3, 0, 0, 0, 3))))
    chk("FC03 读 3 个保持寄存器", hexs(r) == "01 03 06 00 0A 00 14 00 1E 79 78", hexs(r))
    ok, data = parse_reply(3, r)
    chk("parse_reply 得到 [10,20,30]", ok and data[:3] == [10, 20, 30], data)

    r = dev.handle(add_crc(bytes((1, 3, 0, 0, 0, 1))))
    chk("FC03 读 1 个 → 01 03 02 00 0A", hexs(r)[:14] == "01 03 02 00 0A", hexs(r))

    dev.dis1[0:4] = [1, 0, 1, 1]
    r = dev.handle(add_crc(bytes((1, 2, 0, 0, 0, 4))))
    chk("FC02 读 4 位离散输入 → 0D", r is not None and r[2] == 1 and r[3] == 0x0D, hexs(r) if r else None)

    dev.coils0[0x13:0x13 + 8] = [1, 0, 1, 0, 1, 0, 1, 1]
    r = dev.handle(add_crc(bytes((1, 1, 0, 0x13, 0, 8))))
    chk("FC01 读 8 线圈 → D5", r is not None and r[3] == 0xD5, hexs(r) if r else None)

    r = dev.handle(add_crc(bytes((1, 3, 0xFF, 0xFF, 0, 2))))
    chk("FC03 地址越界 → 01 83 02 C0 F1", hexs(r) == "01 83 02 C0 F1", hexs(r))
    ok, data = parse_reply(3, r)
    chk("parse_reply 识别异常码", (not ok) and "异常码02" in data, data)

    r = dev.handle(add_crc(bytes((1, 7, 0, 0, 0, 1))))
    chk("不支持的 FC07 → 异常码 01", hexs(r).startswith("01 87 01"), hexs(r))

    r = dev.handle(add_crc(bytes((1, 6, 0, 5, 0x12, 0x34))))
    chk("FC06 写 → 回显 01 06 00 05 12 34", hexs(r).startswith("01 06 00 05 12 34"), hexs(r))
    chk("FC06 写后数据为 0x1234", dev.regs4[5] == 0x1234, dev.regs4[5])

    r = dev.handle(add_crc(bytes((1, 5, 0, 9, 0xFF, 0))))
    chk("FC05 置位线圈 9", dev.coils0[9] == 1 and r[1] == 5, dev.coils0[9])

    r = dev.handle(add_crc(bytes((1, 16, 0, 20, 0, 2, 4, 0x00, 0x11, 0x00, 0x22))))
    chk("FC16 写 2 寄存器 → 回显", hexs(r).startswith("01 10 00 14 00 02"), hexs(r))
    chk("FC16 写入值正确", dev.regs4[20] == 0x11 and dev.regs4[21] == 0x22, dev.regs4[20:22])

    r = dev.handle(add_crc(bytes((1, 15, 0, 30, 0, 3, 1, 0x05))))
    chk("FC15 写 3 线圈 101", dev.coils0[30:33] == [1, 0, 1], dev.coils0[30:33])

    chk("坏 CRC 请求被丢弃", dev.handle(bytes.fromhex("010300000001850A")) is None)

    print("=== 5. 工具函数 ===")
    chk("parse_int('0x10')=16", parse_int("0x10") == 16)
    chk("parse_int('') 用默认值", parse_int("", 7) == 7)
    try:
        parse_int("abc")
        chk("parse_int('abc') 抛 ValueError", False)
    except ValueError:
        chk("parse_int('abc') 抛 ValueError", True)

    print("=== 6. 收发循环（假串口）===")

    class FakeSerial:
        """把主机发出的帧直接交给 SlaveDevice，回包按原样塞回接收缓冲"""

        def __init__(self, device):
            self.device = device
            self.rxbuf = b""
            self.sent = []

        @property
        def in_waiting(self):
            return len(self.rxbuf)

        def write(self, data):
            self.sent.append(bytes(data))
            resp = self.device.handle(bytes(data))
            if resp:
                self.rxbuf += resp
            return len(data)

        def flush(self):
            pass

        def reset_input_buffer(self):
            self.rxbuf = b""

        def read(self, n=1):
            chunk, self.rxbuf = self.rxbuf[:n], self.rxbuf[n:]
            return chunk

    dev2 = SlaveDevice()
    dev2.regs4[7] = 4321
    fs = FakeSerial(dev2)
    fs.write(make_read_frame(1, 3, 7, 1))
    resp = read_frame_from(fs, 0.5, reply_len)
    chk("读寄存器整链：应答 7 字节", hexs(resp) == "01 03 02 10 E1 " + hexs(resp)[-5:], hexs(resp))
    ok, data = parse_reply(3, resp)
    chk("读寄存器整链：解析 = [4321]", ok and data == [4321], data)

    fs.reset_input_buffer()
    fs.write(make_write_frame(1, 6, 9, 1234))
    resp = read_frame_from(fs, 0.5, reply_len)
    chk("写寄存器整链：回显 FC06", resp.startswith(bytes.fromhex("01060009")), hexs(resp))
    chk("写寄存器整链：值已改", dev2.regs4[9] == 1234, dev2.regs4[9])

    fs.reset_input_buffer()
    empty = read_frame_from(fs, 0.12, reply_len)
    chk("无应答时 read_frame_from 超时返回空", empty == b"", hexs(empty))

    print("=== 7. 地址解析（直接按协议地址，不换算）===")
    chk("1199 → 1199", parse_addr("1199") == 1199, parse_addr("1199"))
    chk("41200 → 41200（原样）", parse_addr("41200") == 41200, parse_addr("41200"))
    chk("40001 → 40001（原样）", parse_addr("40001") == 40001, parse_addr("40001"))
    chk("0x9C40 → 40000", parse_addr("0x9C40") == 40000, parse_addr("0x9C40"))
    chk("0 → 0", parse_addr("0") == 0)
    chk("0xFFFF 上限可接受", parse_addr("0xFFFF") == 65535)
    for bad in ("0x41200", "65536", "", "abc"):
        try:
            parse_addr(bad)
            chk("非法地址 %r 报错" % bad, False)
        except ValueError:
            chk("非法地址 %r 报错" % bad, True)
    r = dev.handle(add_crc(bytes((1, 6, 0xFF, 0xFF, 0x00, 0x0C))))
    chk("FC06 可写最大地址 0xFFFF", r is not None and dev.regs4[0xFFFF] == 12, dev.regs4[0xFFFF])
    chk("从机 41200 直接落在 regs4[41200]", dev.handle(add_crc(bytes((1, 6, 0xA0, 0xF0, 0x00, 0x2A)))) is not None
        and dev.regs4[41200] == 42, dev.regs4[41200])

    print("=== 8. 主机写入回调（从机把写进来的地址/值报给界面）===")
    got = []
    dev3 = SlaveDevice()
    dev3.on_write = lambda fc, addr, vals: got.append((fc, addr, vals))
    dev3.handle(add_crc(bytes((1, 6, 0x00, 0x0A, 0x01, 0x2C))))
    chk("FC06 写入 → (6, 10, [300])", got[-1] == (6, 10, [300]), got[-1])
    dev3.handle(add_crc(bytes((1, 16, 0, 20, 0, 3, 6, 0, 1, 0, 2, 0, 3))))
    chk("FC16 写 3 个 → (16, 20, [1,2,3])", got[-1] == (16, 20, [1, 2, 3]), got[-1])
    dev3.handle(add_crc(bytes((1, 5, 0, 30, 0xFF, 0x00))))
    chk("FC05 线圈写入 → (5, 30, [1])", got[-1] == (5, 30, [1]), got[-1])
    dev3.handle(add_crc(bytes((1, 15, 0, 40, 0, 2, 1, 0x03))))
    chk("FC15 写 2 个线圈 → (15, 40, [1,1])", got[-1] == (15, 40, [1, 1]), got[-1])
    dev4 = SlaveDevice()
    hit = []
    dev4.on_write = lambda fc, addr, vals: hit.append(1)
    r4 = dev4.handle(add_crc(bytes((1, 16, 0, 0, 0, 2, 2, 0, 1))))     # 数量 2 但只给 2 字节
    chk("异常应答不触发回调（FC16 字节数错）", str(hit) == "[]" and r4[1] == 0x90, (len(hit), hexs(r4)))
    r4 = dev4.handle(add_crc(bytes((1, 5, 0, 1, 0x12, 0x34))))         # 线圈值非 FF00/0000
    chk("异常应答不触发回调（FC05 值非法）", str(hit) == "[]" and r4[1] == 0x85, (len(hit), hexs(r4)))
    dev4.handle(add_crc(bytes((1, 3, 0, 0, 0, 1))))
    dev4.handle(add_crc(bytes((1, 4, 0, 0, 0, 1))))
    chk("读请求不触发回调", str(hit) == "[]", len(hit))
    dev5 = SlaveDevice()
    dev5.on_write = lambda fc, addr, vals: 1 / 0
    chk("回调抛异常不影响应答", dev5.handle(add_crc(bytes((1, 6, 0, 1, 0, 9)))) is not None)

    print("=== 9. 数值类型编解码 ===")
    chk("16 位无符号 解码 65535", decode_regs("16位无符号", [0xFFFF]) == 65535)
    chk("16 位有符号 解码 -2", decode_regs("16位有符号", [0xFFFE]) == -2)
    chk("16 位有符号 解码 32767", decode_regs("16位有符号", [0x7FFF]) == 32767)
    chk("32 位无符号 解码 ABCD", decode_regs("32位无符号", [0x0001, 0x0002]) == 0x00010002,
        decode_regs("32位无符号", [0x0001, 0x0002]))
    chk("32 位无符号 解码 CDAB", decode_regs("32位无符号", [0x0001, 0x0002], True) == 0x00020001,
        decode_regs("32位无符号", [0x0001, 0x0002], True))
    chk("32 位有符号 解码 -1", decode_regs("32位有符号", [0xFFFF, 0xFFFF]) == -1)
    w0 = struct.unpack(">I", struct.pack(">f", 3.14159))[0]
    chk("32 位浮点 解码", abs(decode_regs("32位浮点", [w0 >> 16, w0 & 0xFFFF]) - 3.14159) < 1e-5,
        decode_regs("32位浮点", [w0 >> 16, w0 & 0xFFFF]))
    chk("32 位浮点 解码 CDAB", abs(decode_regs("32位浮点", [w0 & 0xFFFF, w0 >> 16], True) - 3.14159) < 1e-5)
    chk("16 位有符号 编码 -2", encode_regs("16位有符号", "-2") == [0xFFFE], encode_regs("16位有符号", "-2"))
    chk("32 位无符号 编码 65538", encode_regs("32位无符号", "65538") == [0x0001, 0x0002],
        encode_regs("32位无符号", "65538"))
    enc = encode_regs("32位浮点", "3.14159")
    chk("32 位浮点 编码再解码", len(enc) == 2 and abs(decode_regs("32位浮点", enc) - 3.14159) < 1e-5, enc)
    enc2 = encode_regs("32位浮点", "3.14159", True)
    chk("32 位浮点 CDAB 是字交换", enc2 == [enc[1], enc[0]], enc2)
    chk("qty 16 位占 1 个寄存器", type_qty("16位无符号") == 1)
    chk("qty 32 位占 2 个寄存器", type_qty("32位浮点") == 2)
    for tname, bad in (("16位无符号", "70000"), ("16位有符号", "-40000"),
                       ("32位无符号", "-1"), ("32位有符号", "3000000000"),
                       ("32位浮点", "abc"), ("16位无符号", "")):
        try:
            encode_regs(tname, bad)
            chk("%s 编码 %r 报错" % (tname, bad), False)
        except ValueError:
            chk("%s 编码 %r 报错" % (tname, bad), True)
    chk("fmt_val 浮点格式", fmt_val(3.14159265) == "3.141593", fmt_val(3.14159265))
    chk("fmt_val 整数不带小数点", fmt_val(65535) == "65535", fmt_val(65535))

    print("=== 10. 多寄存器写帧（FC16）===")
    fr = make_write_regs_frame(3, 100, [1, 2, 3])
    chk("站号/功能码/地址", fr[0:4] == b"\x03\x10\x00\x64", hexs(fr))
    chk("数量与字节数", fr[4:7] == b"\x00\x03\x06", hexs(fr))
    chk("帧长 = 9 + 2*数量", len(fr) == 9 + 2 * 3, len(fr))
    chk("CRC 正确", crc_ok(fr), hexs(fr))
    dv = SlaveDevice()
    rr = dv.handle(make_write_regs_frame(1, 5, [0x11, 0x22]))
    chk("从机能接收 FC16 多写", rr is not None and dv.regs4[5] == 0x11 and dv.regs4[6] == 0x22,
        hexs(rr) if rr else None)
    chk("FC16 多写应答原样回显地址数量", rr is not None and rr[2:6] == b"\x00\x05\x00\x02", hexs(rr) if rr else None)
    for bad in ([], list(range(124))):
        try:
            make_write_regs_frame(1, 0, bad)
            chk("FC16 数量 %d 报错" % len(bad), False)
        except ValueError:
            chk("FC16 数量 %d 报错" % len(bad), True)

    print("=== 11. 自定义报文解析 ===")
    body = b"\x01\x03\x00\x00\x00\x01"
    chk("空格分隔 + 自动补 CRC", parse_hex_frame("01 03 00 00 00 01") == add_crc(body),
        hexs(parse_hex_frame("01 03 00 00 00 01")))
    chk("自带的 84 0A 就是正确 CRC", hexs(add_crc(body)) == "01 03 00 00 00 01 84 0A", hexs(add_crc(body)))
    chk("逗号分隔", parse_hex_frame("01,03,00,00,00,01") == add_crc(body))
    chk("0x 前缀", parse_hex_frame("0x01 0x03 0x00 0x00 0x00 0x01") == add_crc(body))
    chk("with_crc=False 原样不补", parse_hex_frame("01 03 00", False) == b"\x01\x03\x00")
    chk("整帧带 CRC 时 with_crc=False 原样", parse_hex_frame("01 03 00 00 00 01 84 0A", False) == add_crc(body))
    for bad in ("", "01 0", "zz", "0G", " ".join(["00"] * 255)):
        try:
            parse_hex_frame(bad)
            chk("非法报文 %r 报错" % bad[:10], False)
        except ValueError:
            chk("非法报文 %r 报错" % bad[:10], True)

    print("=== 12. 总线监控解析 ===")
    chk("frame_gap(9600) = 3.5 字符", abs(frame_gap(9600) - 3.5 * 11 / 9600) < 1e-9, frame_gap(9600))
    chk("frame_gap(115200) 取 1.75ms 下限", abs(frame_gap(115200) - 0.00175) < 1e-9, frame_gap(115200))
    chk("parse_mask('3,5,10-20')", parse_mask("3,5,10-20") == {3, 5} | set(range(10, 21)),
        parse_mask("3,5,10-20"))
    chk("parse_mask 全角逗号也认", parse_mask("1，2") == {1, 2}, parse_mask("1，2"))
    chk("parse_mask('20-10') 自动反序", parse_mask("20-10") == set(range(10, 21)), parse_mask("20-10"))
    chk("parse_mask('') = 空集合", parse_mask("") == set())
    chk("parse_mask('abc') = None", parse_mask("abc") is None)
    d = parse_bus_frame(add_crc(bytes((1, 3, 0, 0, 0, 1))))
    chk("FC03 请求 → 请求/地址0/数量1",
        d["dir"] == "请求" and d["addr"] == 0 and d["qty"] == 1, d)
    d = parse_bus_frame(add_crc(bytes((1, 3, 2, 0, 10))))
    chk("FC03 应答 → 应答/数量1/值10", d["dir"] == "应答" and d["qty"] == 1 and d["val"] == 10, d)
    d = parse_bus_frame(add_crc(bytes((1, 0x83, 2))))
    chk("异常应答 → 应答/异常码2", d["dir"] == "应答" and d["exc"] == 2, d)
    d = parse_bus_frame(make_write_regs_frame(1, 5, [0x11, 0x22]))
    chk("FC16 请求 → 请求/地址5/数量2", d["dir"] == "请求" and d["addr"] == 5 and d["qty"] == 2, d)
    d = parse_bus_frame(add_crc(bytes((1, 16, 0, 5, 0, 2))))
    chk("FC16 应答 → 应答/地址5/数量2", d["dir"] == "应答" and d["addr"] == 5 and d["qty"] == 2, d)
    d = parse_bus_frame(add_crc(bytes((1, 5, 0, 9, 0xFF, 0))))
    chk("FC05 请求应答同构 → 方向未知", d["dir"] == "未知" and d["addr"] == 9, d)
    chk("太短的帧 → None", parse_bus_frame(b"\x01\x03") is None)
    d = parse_bus_frame(bytes.fromhex("010300000001850A"))
    chk("坏 CRC 标出来", d is not None and d["crc"] is False, d)
    d = parse_bus_frame(add_crc(bytes((7, 3, 0, 0, 0, 1))))
    chk("屏蔽站号命中", frame_masked(d, {7}, False, False) is True)
    chk("屏蔽站号不命中", frame_masked(d, {8}, False, False) is False)
    chk("屏蔽请求方向", frame_masked(d, set(), True, False) is True)
    chk("屏蔽应答方向不命中请求", frame_masked(d, set(), False, True) is False)

    print("=== 13. 总线帧切分（连着发也能拆开）===")
    glue = bytes.fromhex("0110001400020400000000F35001100014000201CC")
    fs, rest = split_bus_frames(glue)
    chk("两帧粘一起 → 拆成 2 帧", len(fs) == 2 and rest == b"", str((len(fs), rest.hex())))
    chk("拆出来的帧 CRC 都对", all(crc_ok(f) for f in fs), str([f.hex() for f in fs]))
    d0, d1 = parse_bus_frame(fs[0]), parse_bus_frame(fs[1])
    chk("拆出来的方向是 请求→应答", d0["dir"] == "请求" and d1["dir"] == "应答", str((d0["dir"], d1["dir"])))
    chk("FC16 请求拆开后地址 20 数量 2", d0["addr"] == 20 and d0["qty"] == 2, str(d0))
    two = add_crc(bytes((1, 3, 0, 0, 0, 1))) + add_crc(bytes((1, 3, 2, 0, 10)))
    f3 = make_write_regs_frame(1, 5, [0x11, 0x22])
    mix = two + f3
    fs, rest = split_bus_frames(mix)
    chk("三帧粘一起 → 拆成 3 帧", len(fs) == 3 and rest == b"", str((len(fs), rest.hex())))
    f3 = make_write_regs_frame(1, 5, [0x11, 0x22])
    fs, rest = split_bus_frames(two + f3[:5])
    chk("尾部不完整 → 只出前两帧，剩下的原样留着",
        len(fs) == 2 and rest == f3[:5], str((len(fs), rest.hex())))
    fs, rest = split_bus_frames(b"\xff\xff" + mix)
    chk("前面有垃圾字节也能对齐", len(fs) == 3 and rest == b"", str((len(fs), rest.hex())))
    fs, rest = split_bus_frames(b"\xff" * 20)
    chk("纯噪声 → 不出帧，全留尾部", len(fs) == 0 and rest == b"\xff" * 20, str((len(fs), len(rest))))
    bad = bytearray(add_crc(bytes((1, 3, 0, 0, 0, 1))))
    bad[4] ^= 0xFF
    fs, rest = split_bus_frames(bytes(bad))
    chk("CRC 错的不会被当成帧", len(fs) == 0 and rest == bytes(bad), str((len(fs), rest.hex())))
    fs, _ = split_bus_frames(add_crc(bytes((1, 6, 0, 9, 0xFF, 0))) + add_crc(bytes((1, 6, 0, 9, 0xFF, 0))))
    chk("FC06 请求应答同构 → 两帧都标未知",
        len(fs) == 2 and [parse_bus_frame(f)["dir"] for f in fs] == ["未知", "未知"], str([f.hex() for f in fs]))
    chk("bus_frame_at 太短返回 None", bus_frame_at(b"\x01\x03", 0) is None)

    # 监控线程端到端：串口分三次把两帧送上来，中间正好切在帧中间
    class FakeSer:
        def __init__(self, chunks):
            self.chunks = list(chunks)
            self.is_open = True

        def read(self, n):
            if self.chunks:
                return self.chunks.pop(0)
            time.sleep(0.002)
            return b""

    class Stub:
        pass

    st = Stub()
    st.msgq = queue.Queue()
    st.mon_stop = False
    st.ser = FakeSer([glue[:5], glue[5:13], glue[13:]])
    th = threading.Thread(target=App._monitor_loop, args=(st, 0.002), daemon=True)
    th.start()
    time.sleep(0.3)
    st.mon_stop = True
    th.join(1.0)
    got = []
    while not st.msgq.empty():
        k = st.msgq.get()
        if k[0] == "bus":
            got.append(k[1])
    chk("监控线程收到三段半帧 → 拼出 2 整帧",
        got == [glue[:13], glue[13:]], str([g.hex() for g in got]))

    print()
    print("---- 共 %d 项，失败 %d 项 ----" % (len(checks), len(fails)))
    for x in fails:
        print("  失败: " + x)
    return 0 if not fails else 1


def main():
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
