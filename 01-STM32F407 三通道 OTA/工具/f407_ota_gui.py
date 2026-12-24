# -*- coding: utf-8 -*-
r"""
f407_ota_gui.py —— STM32F407 三通道 OTA 一体化工具（单文件 GUI + 可选 CLI）
================================================================================
将原 6 个分散脚本（串口 / WiFi / CAN / 协议加载 / USB-CAN 自检 / GUI）整合为单一文件：
  · 串口  USART1 (115200)  Xmodem-1K + CRC32 + W25Q128 暂存提交 + 一键复位/探活
  · WiFi  TCP:8888         mDNS / ARP / 网段自动发现 + 心跳保活 + Xmodem-1K
  · CAN   ISO-TP (500K)    usbcan_x64.dll 驱动自检 + 串口协同复位抢窗 + 1KB 块传输

默认双击或直接运行进入图形界面：
    python f407_ota_gui.py

亦支持命令行模式（便于自动化/批处理测试）：
    python f407_ota_gui.py --cli -c serial -p COM13 -f foc电机.bin -b 0 --reset
    python f407_ota_gui.py --cli -c wifi --host 192.168.137.50 -f foc电机.bin -b 0
    python f407_ota_gui.py --cli -c can --can-ch 0 -f foc电机.bin -b 0 --reset -p COM13
    python f407_ota_gui.py --cli --self-test
================================================================================
"""

import argparse
import atexit
import concurrent.futures
import contextlib
import ctypes
import glob
import io
import os
import platform
import queue
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time
import traceback
import zlib
from ctypes import wintypes
import tkinter as tk
from tkinter import filedialog, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

HERE = os.path.dirname(os.path.abspath(__file__))

# Windows 定时器精度提到 1ms，避免 CAN ISO-TP STmin / 串口轮询被 15.6ms 量化放大
if sys.platform == "win32":
    try:
        ctypes.windll.winmm.timeBeginPeriod(1)
        atexit.register(ctypes.windll.winmm.timeEndPeriod, 1)
    except OSError:
        pass


# =============================================================================
#  1. 协议常量加载（同源解析 SYSTEM/ota_proto.h，找不到时内置兜底）
# =============================================================================
class OtaProto:
    _FALLBACK = {
        "OTA_MAGIC": "oottaa",
        "OTA_ACK": "OTA_SET",
        "OTA_IDENT_TEXT": "bl?",
        "OTA_CAN_RX_ID": 0x101,
        "OTA_CAN_TX_ID": 0x102,
        "OTA_CAN_IDE_EXT": 1,
        "OTA_CAN_BAUD": 500000,
        "OTA_CMD_PING": 0x04,
        "OTA_CMD_START": 0x01,
        "OTA_CMD_DATA": 0x02,
        "OTA_CMD_END": 0x03,
        "OTA_CMD_COPY": 0x05,
        "OTA_CMD_IDENT": 0x06,
        "OTA_ACK_PING": 0x84,
        "OTA_ACK_START": 0x81,
        "OTA_ACK_DATA": 0x82,
        "OTA_ACK_END": 0x83,
        "OTA_ACK_COPY": 0x85,
        "OTA_ACK_IDENT": 0x86,
        "OTA_RES_OK": 0x00,
        "OTA_RES_FLASH_ERR": 0x01,
        "OTA_RES_PARAM_ERR": 0x02,
        "OTA_RES_CRC_ERR": 0x03,
        "OTA_RES_BUSY": 0xFF,
        "OTA_BL_VERSION": 0x0101,
        "OTA_XM_PACKET_SIZE": 1024,
        "OTA_XM_STX": 0x02,
        "OTA_XM_EOT": 0x04,
        "OTA_XM_ACK": 0x06,
        "OTA_XM_NAK": 0x15,
        "OTA_XM_POLL_CHAR": 0x43,
    }
    _DEFINE_RE = re.compile(
        r'^\s*#\s*define\s+(OTA_[A-Za-z0-9_]+)\s+'
        r'("(?:[^"\\]|\\.)*"|0[xX][0-9A-Fa-f]+|\d+)\s*(?:/\*.*\*/)?\s*$'
    )

    def __init__(self):
        self.headers = self._find_headers()
        self.header_path = None
        kv = {}
        if self.headers:
            kv = self._parse(self.headers[0])
            if kv:
                self.header_path = self.headers[0]
        merged = dict(self._FALLBACK)
        merged.update(kv)
        self.kv = merged

        self.MAGIC = merged["OTA_MAGIC"]
        self.ACK = merged["OTA_ACK"]
        self.IDENT_TEXT = merged["OTA_IDENT_TEXT"]

        self.CAN_RX_ID = merged["OTA_CAN_RX_ID"]
        self.CAN_TX_ID = merged["OTA_CAN_TX_ID"]
        self.CAN_IDE_EXT = bool(merged["OTA_CAN_IDE_EXT"])
        self.CAN_BAUD = merged["OTA_CAN_BAUD"]

        self.CMD_PING = merged["OTA_CMD_PING"]
        self.CMD_START = merged["OTA_CMD_START"]
        self.CMD_DATA = merged["OTA_CMD_DATA"]
        self.CMD_END = merged["OTA_CMD_END"]
        self.CMD_COPY = merged["OTA_CMD_COPY"]
        self.CMD_IDENT = merged["OTA_CMD_IDENT"]

        self.ACK_PING = merged["OTA_ACK_PING"]
        self.ACK_START = merged["OTA_ACK_START"]
        self.ACK_DATA = merged["OTA_ACK_DATA"]
        self.ACK_END = merged["OTA_ACK_END"]
        self.ACK_COPY = merged["OTA_ACK_COPY"]
        self.ACK_IDENT = merged["OTA_ACK_IDENT"]

        self.RES_OK = merged["OTA_RES_OK"]
        self.RES_FLASH_ERR = merged["OTA_RES_FLASH_ERR"]
        self.RES_PARAM_ERR = merged["OTA_RES_PARAM_ERR"]
        self.RES_CRC_ERR = merged["OTA_RES_CRC_ERR"]
        self.RES_BUSY = merged["OTA_RES_BUSY"]

        self.BL_VERSION = merged["OTA_BL_VERSION"]

        self.XM_PACKET_SIZE = merged["OTA_XM_PACKET_SIZE"]
        self.XM_STX = merged["OTA_XM_STX"]
        self.XM_EOT = merged["OTA_XM_EOT"]
        self.XM_ACK = merged["OTA_XM_ACK"]
        self.XM_NAK = merged["OTA_XM_NAK"]
        self.XM_POLL_CHAR = merged["OTA_XM_POLL_CHAR"]

        self.RES_NAME = {
            self.RES_OK: "OK",
            self.RES_FLASH_ERR: "Flash 擦写失败",
            self.RES_PARAM_ERR: "参数/长度错误",
            self.RES_CRC_ERR: "CRC32 校验失败",
            self.RES_BUSY: "忙(未先收 START)",
        }

    def res_str(self, code):
        return self.RES_NAME.get(code, "未知错误(0x%02X)" % code)

    @staticmethod
    def _find_headers():
        out = []

        def add(p):
            if p and os.path.isfile(p):
                ap = os.path.abspath(p)
                if ap not in out:
                    out.append(ap)

        add(os.environ.get("OTA_PROTO_H"))
        add(os.path.join(HERE, "SYSTEM", "ota_proto.h"))
        for p in sorted(glob.glob(os.path.join(HERE, "*", "SYSTEM", "ota_proto.h"))):
            add(p)
        parent = os.path.dirname(HERE)
        add(os.path.join(parent, "SYSTEM", "ota_proto.h"))
        for p in sorted(glob.glob(os.path.join(parent, "程序", "*", "SYSTEM", "ota_proto.h"))):
            add(p)
        return out

    def _parse(self, path):
        kv = {}
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as fp:
                for line in fp:
                    m = self._DEFINE_RE.match(line)
                    if not m:
                        continue
                    name, raw = m.group(1), m.group(2)
                    if raw.startswith('"'):
                        kv[name] = raw[1:-1]
                    else:
                        try:
                            kv[name] = int(raw, 0)
                        except ValueError:
                            pass
        except OSError:
            return {}
        return kv

    def summary(self):
        return (
            "BL 0x%04X · Xmodem-%dB · CAN 0x%03X/0x%03X %dK(%s) · TCP 8888"
            % (
                self.BL_VERSION,
                self.XM_PACKET_SIZE,
                self.CAN_RX_ID,
                self.CAN_TX_ID,
                self.CAN_BAUD // 1000,
                "扩展" if self.CAN_IDE_EXT else "标准",
            )
        )


PROTO = OtaProto()


# =============================================================================
#  2. 公共算法与固件预校验
# =============================================================================
APP_START = 0x08008000
APP_END = 0x080FFFFF
APP_MAX_SIZE = 992 * 1024
BACKUP_MAX_SIZE = 896 * 1024
XM_PAD = 0x1A


def crc16_xmodem(data: bytes) -> int:
    crc = 0x0000
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def inspect_firmware(data: bytes):
    """解析 STM32F407 A 区固件元数据与向量表合法性（下载前提前拦截错误固件）"""
    size = len(data)
    crc = zlib.crc32(data) & 0xFFFFFFFF
    if size < 8:
        return {
            "size": size,
            "crc": crc,
            "sp": 0,
            "pc": 0,
            "vec_ok": False,
            "vec_msg": "文件不足 8 字节",
        }
    sp, pc = struct.unpack_from("<II", data, 0)
    sp_ok = (((0x20000000 < sp <= 0x20020000) or (0x10000000 < sp <= 0x10010000)) and (sp & 3) == 0)
    pc_ok = (APP_START <= pc <= APP_END) and ((pc & 1) == 1)
    if sp_ok and pc_ok:
        vec_msg = "向量表正常 (SP=0x%08X PC=0x%08X)" % (sp, pc)
    elif sp_ok and (0x08000000 <= pc < APP_START):
        vec_msg = "疑似 B 区 BootLoader 固件 (PC=0x%08X < 0x08008000)" % pc
    else:
        vec_msg = "向量表异常 (SP=0x%08X PC=0x%08X)" % (sp, pc)
    return {
        "size": size,
        "crc": crc,
        "sp": sp,
        "pc": pc,
        "vec_ok": sp_ok and pc_ok,
        "vec_msg": vec_msg,
    }


def check_cancelled(stop_event):
    if stop_event is not None and stop_event.is_set():
        raise InterruptedError("用户已中止操作")


# =============================================================================
#  3. 通道 1：串口 OTA 引擎（USART1 115200 + Xmodem-1K + CRC32）
# =============================================================================
DEFAULT_BAUD = 115200
SER_PKT_TIMEOUT = 0.5
SER_EOT_TIMEOUT = 1.0
SER_MAX_RETRIES = 5

WIFI_MODE_KEY = b"ota update mode (wifi)"
WIFI_READY_KEY = b"wifi console ready"
MENU_KEY = b"[3]"
BL_BANNER_KEY = b"[BL] send"
ALIVE_SERIAL_KEY = b"[BL] alive usart1"
APP_KEYS = (b"APP template", b"[APP] alive", b"[APP] send", b"=== STM32F407")
APP_BRINGUP_KEYS = (b"Join AP", b"mDNS up", b"TCP server listening", b"[APP] TCP ready")
APP_RUNNING_KEY = b"[APP] running"


def list_serial_ports():
    """返回 [(device, label, is_bt)]，CH340 / USB-SERIAL / ST-Link 排最前，蓝牙串口置底"""
    if list_ports is None:
        return []
    raw = list(list_ports.comports())

    def rank(p):
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        is_bt = ("bluetooth" in desc) or ("蓝牙" in desc) or ("bthenum" in hwid)
        if is_bt:
            return (3, p.device)
        if "ch340" in desc or "1a86:7523" in hwid:
            return (0, p.device)
        if "cp210" in desc or "ftdi" in desc or "usb-serial" in desc:
            return (1, p.device)
        return (2, p.device)

    raw.sort(key=rank)
    out = []
    for p in raw:
        desc = (p.description or "").strip()
        hwid = (p.hwid or "").lower()
        is_bt = ("bluetooth" in desc.lower()) or ("蓝牙" in desc) or ("bthenum" in hwid)
        # 去掉末尾重复的 "(COMxx)"
        short_desc = re.sub(r"\s*\(%s\)\s*$" % re.escape(p.device), "", desc, flags=re.I)
        label = "%s  —  %s" % (p.device, short_desc) if short_desc else p.device
        out.append((p.device, label, is_bt))
    return out


def open_serial_no_reset(port: str, baud: int = DEFAULT_BAUD, timeout: float = 0.1):
    if serial is None:
        raise RuntimeError("缺少 pyserial 依赖，请先执行: pip install pyserial")
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.bytesize = serial.EIGHTBITS
    ser.parity = serial.PARITY_NONE
    ser.stopbits = serial.STOPBITS_ONE
    ser.timeout = timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def ser_read_avail(ser, maxlen: int = 256, block: bool = True) -> bytes:
    n = ser.in_waiting
    if n:
        return ser.read(min(n, maxlen))
    if not block:
        return b""
    return ser.read(1)


def ser_pulse_reset(ser) -> None:
    """F407 冠军板 CH340 复位电路：DTR 与 RTS 必须同时拉高再同时释放"""
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    ser.dtr = True
    ser.rts = True
    time.sleep(0.10)
    ser.dtr = False
    ser.rts = False
    time.sleep(0.05)


def serial_reset_and_listen(port: str, stop_event=None) -> str:
    ser = open_serial_no_reset(port, timeout=0.05)
    got = b""
    try:
        ser_pulse_reset(ser)
        t0 = time.time()
        floor = t0 + 2.6
        hard = t0 + 4.5
        quiet = hard
        while time.time() < hard:
            check_cancelled(stop_event)
            chunk = ser_read_avail(ser)
            now = time.time()
            if chunk:
                got += chunk
                sys.stdout.write(chunk.decode("utf-8", errors="replace"))
                sys.stdout.flush()
                quiet = now + 0.7
            if now > floor and now > quiet:
                break
    finally:
        try:
            ser.close()
        except Exception:
            pass
    if not got:
        return "已复位，但 4.5s 内无输出（请检查上电/端口号）"
    return "已复位，收到 %d 字节启动输出" % len(got)


def serial_probe_identity(port: str, timeout: float = 1.2):
    """零副作用探活：发送 bl? 区分 BL / APP，不改 EEPROM、不复位"""
    ser = open_serial_no_reset(port, timeout=0.05)
    try:
        ser.reset_input_buffer()
        ser.write(PROTO.IDENT_TEXT.encode("ascii") + b"\r\n")
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            chunk = ser_read_avail(ser)
            if chunk:
                buf += chunk
                m = re.search(rb"\b(BL|APP) ([0-9A-Fa-f]{4})\b", buf)
                if m:
                    return m.group(1).decode(), int(m.group(2), 16), buf
        m = re.search(rb"\b(BL|APP) ([0-9A-Fa-f]{4})\b", buf)
        if m:
            return m.group(1).decode(), int(m.group(2), 16), buf
        return None, None, buf
    finally:
        try:
            ser.close()
        except Exception:
            pass


class _SerialRx:
    def __init__(self, ser, echo=True):
        self.ser = ser
        self.echo = echo
        self.buf = b""

    def feed(self, seconds: float, stop_event=None) -> bytes:
        end = time.time() + seconds
        data = b""
        while time.time() < end:
            check_cancelled(stop_event)
            chunk = ser_read_avail(self.ser)
            if chunk:
                data += chunk
                break
        if data:
            self.buf += data
            if self.echo:
                sys.stdout.write(data.decode("utf-8", errors="replace"))
                sys.stdout.flush()
        return data

    def wait(self, seconds: float, needles=(), stop_event=None):
        end = time.time() + seconds
        while True:
            check_cancelled(stop_event)
            hits = [(self.buf.find(n), n) for n in needles]
            hits = [(i, n) for i, n in hits if i >= 0]
            if hits:
                i, n = min(hits, key=lambda x: x[0])
                self.buf = self.buf[i + len(n):]
                return n
            if time.time() >= end:
                return None
            self.feed(0.1, stop_event)


def _ser_wait_wifi_fallback(ser, rx: _SerialRx, stop_event=None):
    print("\n[INFO] 串口暂未拿到命令窗口，等待板子状态判定或 WiFi 回落 ...")
    deadline = time.time() + 50.0
    while time.time() < deadline:
        check_cancelled(stop_event)
        left = deadline - time.time()
        hit = rx.wait(
            min(4.0, max(0.2, left)),
            (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY, BL_BANNER_KEY) + APP_KEYS,
            stop_event,
        )
        if hit in (MENU_KEY, ALIVE_SERIAL_KEY):
            time.sleep(0.15)
            return "menu"
        if hit == BL_BANNER_KEY:
            print("\n[INFO] 捕获 BL 2s 窗口，立刻补发 %s ..." % PROTO.MAGIC)
            ser.write(PROTO.MAGIC.encode("ascii") + b"\r\n")
            hit2 = rx.wait(3.0, (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY), stop_event)
            if hit2 in (MENU_KEY, ALIVE_SERIAL_KEY):
                return "menu"
            continue
        if hit in (WIFI_MODE_KEY, WIFI_READY_KEY):
            print("\n[WARN] 板子处于 WiFi 升级通道，等待建链失败(15s)或空闲回落(30s) ...")
            continue
        if hit in APP_KEYS:
            return "app"
    return None


def serial_enter_bl(ser, allow_reset: bool = True, stop_event=None) -> bool:
    rx = _SerialRx(ser)
    if allow_reset:
        print("[1/4] 触发硬件复位 (DTR+RTS)，等待 BootLoader 2s 窗口 ...")
        ser_pulse_reset(ser)
        rx.buf = b""
        hit = rx.wait(
            3.0,
            (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY, BL_BANNER_KEY, b"within 2s"),
            stop_event,
        )
        if hit in (MENU_KEY, ALIVE_SERIAL_KEY):
            return True
        if hit in (WIFI_MODE_KEY, WIFI_READY_KEY):
            return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"
    else:
        print("[1/4] 不复位，按板子当前状态进入 BootLoader ...")
        hit = rx.wait(
            1.4,
            (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY, BL_BANNER_KEY)
            + APP_BRINGUP_KEYS
            + APP_KEYS,
            stop_event,
        )
        if hit in (MENU_KEY, ALIVE_SERIAL_KEY):
            print("\n[OK] 板子已在 BootLoader 串口命令行")
            return True
        if hit in (WIFI_MODE_KEY, WIFI_READY_KEY):
            return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"
        if hit in APP_BRINGUP_KEYS:
            print("\n[INFO] APP 正在 WiFi 组网，等待主循环就绪 ...")
            got = rx.wait(
                25.0,
                (APP_RUNNING_KEY, MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY),
                stop_event,
            )
            if got in (MENU_KEY, ALIVE_SERIAL_KEY):
                return True
            if got in (WIFI_MODE_KEY, WIFI_READY_KEY):
                return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"

    for attempt in (1, 2, 3):
        check_cancelled(stop_event)
        print("\n[2/4] 第 %d 次发送 \"%s\" ..." % (attempt, PROTO.MAGIC))
        ser.write(PROTO.MAGIC.encode("ascii") + b"\r\n")
        hit = rx.wait(
            4.0,
            (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY, BL_BANNER_KEY, b"OTA_SET", b"reset only")
            + APP_BRINGUP_KEYS
            + APP_KEYS,
            stop_event,
        )
        if hit in (MENU_KEY, ALIVE_SERIAL_KEY):
            time.sleep(0.15)
            return True
        if hit in (WIFI_MODE_KEY, WIFI_READY_KEY):
            return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"
        if hit in (b"OTA_SET", b"reset only"):
            print("\n[INFO] APP 已响应复位，等待 BL 菜单或 2s 窗口 ...")
            hit2 = rx.wait(
                8.0,
                (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY, BL_BANNER_KEY) + APP_KEYS,
                stop_event,
            )
            if hit2 in (MENU_KEY, ALIVE_SERIAL_KEY):
                return True
            if hit2 in (WIFI_MODE_KEY, WIFI_READY_KEY):
                return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"
            if hit2 == BL_BANNER_KEY:
                ser.write(PROTO.MAGIC.encode("ascii") + b"\r\n")
                hit3 = rx.wait(3.0, (MENU_KEY, ALIVE_SERIAL_KEY, WIFI_MODE_KEY, WIFI_READY_KEY), stop_event)
                if hit3 in (MENU_KEY, ALIVE_SERIAL_KEY):
                    return True
                if hit3 in (WIFI_MODE_KEY, WIFI_READY_KEY):
                    return _ser_wait_wifi_fallback(ser, rx, stop_event) == "menu"
            continue
        if hit == BL_BANNER_KEY:
            continue

    st = _ser_wait_wifi_fallback(ser, rx, stop_event)
    return st == "menu"


def _ser_wait_for_c(ser, timeout: float = 120.0, stop_event=None):
    end = time.time() + timeout
    text = b""
    prev = b"\n"
    armed = False
    fallback_at = time.time() + 10.0
    buf = b""

    while time.time() < end:
        check_cancelled(stop_event)
        chunk = ser_read_avail(ser)
        if chunk:
            sys.stdout.write(chunk.decode("utf-8", errors="replace"))
            sys.stdout.flush()
            buf += chunk
        while buf:
            b = buf[:1]
            buf = buf[1:]
            if b == bytes([PROTO.XM_POLL_CHAR]):
                if (armed and prev in (b"\n", b"C")) or ((not armed) and time.time() > fallback_at):
                    return "C"
            text += b
            prev = b
            if b"\n" in text:
                if b"Invalid size" in text:
                    return "INVALID"
                if (not armed) and (b"ready" in text):
                    armed = True
                text = b""
        if b"Invalid size" in buf:
            return "INVALID"
    return None


def _ser_send_size(ser, fw: bytes, use_crc: bool = True, stop_event=None) -> bool:
    buf = b""
    end = time.time() + 5.0
    while time.time() < end:
        check_cancelled(stop_event)
        chunk = ser_read_avail(ser)
        if chunk:
            buf += chunk
            sys.stdout.write(chunk.decode("utf-8", errors="replace"))
            sys.stdout.flush()
            if b"hex" in buf.lower() or b"size" in buf.lower():
                break
    if not (b"hex" in buf.lower() or b"size" in buf.lower()):
        raise RuntimeError("板子未提示输入固件大小")
    size_hex = format(len(fw), "X")
    line = "%s,%08X" % (size_hex, zlib.crc32(fw) & 0xFFFFFFFF) if use_crc else size_hex
    print("\n[3/4] 发送大小与校验: %s (%d 字节)" % (line, len(fw)))
    ser.write((line + "\r\n").encode("ascii"))
    return True


def _ser_xmodem_send(ser, fw: bytes, on_progress=None, stop_event=None) -> bool:
    pkt_sz = PROTO.XM_PACKET_SIZE
    n_pkts = (len(fw) + pkt_sz - 1) // pkt_sz
    print("\n[4/4] Xmodem-1K 传输中: 共 %d 包 (%d 字节, %d B/包)" % (n_pkts, len(fw), pkt_sz))
    t0 = time.time()
    pkt_no = 1
    offset = 0

    for idx in range(n_pkts):
        check_cancelled(stop_event)
        chunk = fw[offset:offset + pkt_sz]
        offset += pkt_sz
        if len(chunk) < pkt_sz:
            chunk += bytes([XM_PAD]) * (pkt_sz - len(chunk))
        seq = pkt_no & 0xFF
        crc = crc16_xmodem(chunk)
        frame = bytes([PROTO.XM_STX, seq, 0xFF - seq]) + chunk + bytes([(crc >> 8) & 0xFF, crc & 0xFF])

        acked = False
        resp = b""
        for _ in range(SER_MAX_RETRIES):
            check_cancelled(stop_event)
            ser.write(frame)
            resp = b""
            end = time.time() + SER_PKT_TIMEOUT
            got = None
            while time.time() < end:
                b = ser.read(1)
                if b:
                    resp += b
                    if b[0] in (PROTO.XM_ACK, PROTO.XM_NAK, PROTO.XM_POLL_CHAR):
                        got = b[0]
                        break
            if got == PROTO.XM_ACK:
                acked = True
                break
            time.sleep(0.02)

        extra = bytes(x for x in resp if x not in (PROTO.XM_ACK, PROTO.XM_NAK, PROTO.XM_POLL_CHAR, PROTO.XM_EOT, 0x01))
        if extra.strip():
            print("[BL] %s" % extra.decode("utf-8", errors="replace").strip())

        if not acked:
            raise RuntimeError("Xmodem 包 %d 重试 %d 次失败" % (idx + 1, SER_MAX_RETRIES))

        if on_progress:
            dt = max(time.time() - t0, 1e-3)
            on_progress(idx + 1, n_pkts, min(offset, len(fw)) / dt / 1024.0)

        pkt_no = (pkt_no + 1) & 0xFF
        if pkt_no == 0:
            pkt_no = 1

    for attempt in range(3):
        check_cancelled(stop_event)
        ser.reset_input_buffer()
        ser.write(bytes([PROTO.XM_EOT]))
        end = time.time() + SER_EOT_TIMEOUT
        while time.time() < end:
            b = ser.read(1)
            if b and b[0] == PROTO.XM_ACK:
                print("\n[OK] Xmodem EOT 已确认，等待板端 CRC32 校验与提交 ...")
                return True
            if b and b[0] == PROTO.XM_NAK:
                break
        print("[WARN] EOT 第 %d 次未收到 ACK，重试 ..." % (attempt + 1))
    return False


def serial_run_ota(port: str, op: str, block: int, fw: bytes = b"",
                   auto_reset: bool = True, use_crc: bool = True,
                   on_progress=None, stop_event=None) -> str:
    t_start = time.time()
    ser = open_serial_no_reset(port, timeout=0.1)
    try:
        if not serial_enter_bl(ser, allow_reset=auto_reset, stop_event=stop_event):
            raise RuntimeError("未能进入 BootLoader 串口命令行（请检查接线或勾选传输前自动复位）")

        if op == "copy":
            if not (1 <= block <= 8):
                raise RuntimeError("拷贝块号必须为 1~8")
            print("\n[3/4] 发送 '3' 拷贝外部备份块 %d -> A 区 ..." % block)
            ser.write(b"3")
            rx = _SerialRx(ser)
            if rx.wait(5.0, (b"1~8",), stop_event) is None:
                raise RuntimeError("板子未提示选择备份块")
            time.sleep(0.15)
            ser.write(str(block).encode("ascii"))
            print("\n[4/4] 板端校验备份源 CRC32 并搬运至 A 区，请稍候 ...")
            hit = rx.wait(180.0, (b"Restart", b"apply failed", b"CRC32 mismatch", b"Invalid block"), stop_event)
            if hit == b"Restart":
                return "串口拷贝块 %d → A 区完成（耗时 %.1fs）" % (block, time.time() - t_start)
            if hit in (b"apply failed", b"CRC32 mismatch"):
                raise RuntimeError("板端校验/拷贝失败，A 区未被改动")
            raise RuntimeError("等待板端拷贝结果超时")

        # Download mode
        if block == 0:
            print("\n[3/4] 选择 [1] 内部 A 区下载（W25Q128 Block 0 暂存提交）")
            ser.write(b"1")
            _ser_send_size(ser, fw, use_crc=use_crc, stop_event=stop_event)
        else:
            print("\n[3/4] 选择 [2] 外部 W25Q128 备份块 %d" % block)
            ser.write(b"2")
            rx = _SerialRx(ser)
            if rx.wait(5.0, (b"1~8",), stop_event) is None:
                raise RuntimeError("板子未响应命令 [2]")
            time.sleep(0.15)
            ser.write(str(block).encode("ascii"))
            _ser_send_size(ser, fw, use_crc=use_crc, stop_event=stop_event)

        r = _ser_wait_for_c(ser, timeout=120.0, stop_event=stop_event)
        if r == "INVALID" and use_crc:
            print("\n[WARN] 老版本 BL 不识别 CRC 后缀，自动降级为纯大小重发 ...")
            ser.write((format(len(fw), "X") + "\r\n").encode("ascii"))
            r = _ser_wait_for_c(ser, timeout=120.0, stop_event=stop_event)
        if r != "C":
            raise RuntimeError("等待 Xmodem 启动字符 'C' 超时")

        ok = _ser_xmodem_send(ser, fw, on_progress=on_progress, stop_event=stop_event)

        # 读取板端校验、提交、复位与新固件启动日志
        tail = b""
        end_hard = time.time() + 12.0
        end_quiet = time.time() + 2.5
        while time.time() < end_hard and time.time() < end_quiet:
            check_cancelled(stop_event)
            chunk = ser_read_avail(ser)
            if chunk:
                tail += chunk
                sys.stdout.write(chunk.decode("utf-8", errors="replace"))
                sys.stdout.flush()
                if b"CRC32 check FAILED" in tail:
                    raise RuntimeError("板端整片 CRC32 校验失败，A 区未应用")
                if b"flash finish failed" in tail or b"stage commit failed" in tail:
                    raise RuntimeError("板端 Flash 写入或提交失败")
                if b"Restart STM32" in tail:
                    end_quiet = min(end_hard, time.time() + 1.2)
                else:
                    end_quiet = time.time() + 1.8

        if not ok:
            raise RuntimeError("Xmodem EOT 未获确认（请查看上方板端日志）")
        dt = time.time() - t_start
        return "串口下载块 %d 完成（%d B，%.1fs，%.1f KB/s）" % (
            block, len(fw), dt, len(fw) / max(dt, 0.1) / 1024.0
        )
    finally:
        try:
            ser.close()
        except Exception:
            pass


# =============================================================================
#  4. 通道 2：WiFi OTA 引擎（TCP:8888 + 心跳判态 + Xmodem-1K）
# =============================================================================
WIFI_TCP_PORT = 8888
WIFI_PC_AP_SSID = "pc-f407"
WIFI_PC_AP_SUBNET = "192.168.137"
WIFI_MDNS_HOST = "f407ota.local"
WIFI_PKT_TIMEOUT = 1.5
WIFI_EOT_TIMEOUT = 3.0
WIFI_MAX_RETRIES = 5
WIFI_HB_WAIT = 3.0

_HB_RE = re.compile(rb"\[BL\] alive ([A-Za-z0-9]+) ([0-9A-Fa-f]{4})\r?\n")
_LINK_LOCK = threading.Lock()

ESPRESSIF_OUI = {
    "5c:cf:7f", "a0:20:a6", "18:fe:34", "60:01:94", "68:c6:3a",
    "84:f3:eb", "90:97:d5", "b4:e6:2d", "bc:dd:c2", "c4:4f:33",
    "cc:50:e3", "d8:f1:5b", "dc:4f:22", "ec:fa:bc", "f4:cf:a2",
    "24:0a:c4", "24:6f:28", "30:ae:a4", "3c:71:bf", "7c:9e:bd",
    "80:7d:3a", "84:0d:8e", "8c:aa:b5", "a4:cf:12", "ac:d0:74",
    "b8:d6:1a", "c8:c9:a3", "c8:2b:96", "e0:98:06", "e8:db:84",
    "f0:08:d1", "fc:f5:c4", "40:f5:20", "48:3f:da", "50:02:91",
    "98:f4:ab", "a8:48:fa", "34:94:54", "70:03:9f", "e8:68:e7",
}


def _run_cmd_text(cmd):
    try:
        out = subprocess.run(cmd, capture_output=True, shell=True, timeout=8).stdout
    except (OSError, subprocess.SubprocessError):
        return ""
    for enc in ("utf-8", "gbk", "latin-1"):
        try:
            return out.decode(enc)
        except UnicodeDecodeError:
            continue
    return ""


def wifi_local_prefixes():
    ips = []

    def add(ip):
        if ip and not ip.startswith("127.") and ip not in ips:
            try:
                if int(ip.split(".")[0]) < 224:
                    ips.append(ip)
            except ValueError:
                pass

    if sys.platform == "win32":
        for line in _run_cmd_text("ipconfig").splitlines():
            low = line.lower()
            if ":" in low and ("ipv4" in low or "ip address" in low):
                m = re.search(r"(\d{1,3}(?:\.\d{1,3}){3})", line)
                if m:
                    add(m.group(1))
    else:
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                add(info[4][0])
        except OSError:
            pass

    prefixes = []
    for ip in ips:
        # 跳过虚拟 TUN/代理保留段（198.18.0.0/15）
        if ip.startswith("198.18.") or ip.startswith("198.19."):
            continue
        pre = ip.rsplit(".", 1)[0] + "."
        if pre.startswith(WIFI_PC_AP_SUBNET + ".") and pre not in prefixes:
            prefixes.insert(0, pre)
    for ip in ips:
        if ip.startswith("198.18.") or ip.startswith("198.19."):
            continue
        pre = ip.rsplit(".", 1)[0] + "."
        if pre not in prefixes:
            prefixes.append(pre)
    return prefixes


def _wifi_verify_ota_peer(ip: str, port: int = WIFI_TCP_PORT, timeout: float = 1.2):
    """连接 TCP:port 并发送只读探针 bl?，过滤代理/TUN 假阳性，返回 (ok, tag)"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((ip, port))
        s.sendall(b"bl?\r\n")
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            s.settimeout(max(0.05, end - time.time()))
            try:
                chunk = s.recv(512)
            except socket.timeout:
                break
            if not chunk:
                break
            buf += chunk
            m_hb = _HB_RE.search(buf)
            if m_hb:
                return True, "BL %s (wifi)" % m_hb.group(2).decode("ascii", errors="ignore")
            m_id = re.search(rb"\b(BL|APP)\s+([0-9A-Fa-f]{4})\b", buf)
            if m_id:
                return True, "%s %s" % (m_id.group(1).decode("ascii"), m_id.group(2).decode("ascii"))
            if b"[1]Serial" in buf:
                return True, "BL (legacy)"
        return False, ""
    except OSError:
        return False, ""
    finally:
        try:
            s.close()
        except OSError:
            pass


def _wifi_arp_candidates(prefixes):
    """从系统 ARP 表提取候选单播 IP（乐鑫 OUI 优先，热点网段优先）"""
    esp_ips, hot_ips, other_ips = [], [], []
    pat = re.compile(r"(\d{1,3}(?:\.\d{1,3}){3})\s+([0-9a-fA-F]{2}(?:-[0-9a-fA-F]{2}){5})")
    hot_pre = WIFI_PC_AP_SUBNET + "."
    for m in pat.finditer(_run_cmd_text("arp -a")):
        ip, mac = m.group(1), m.group(2).lower().replace("-", ":")
        if ip.endswith(".1") or ip.endswith(".255") or ip.startswith("224.") or ip.startswith("239."):
            continue
        if mac == "ff:ff:ff:ff:ff:ff":
            continue
        if mac[:8] in ESPRESSIF_OUI:
            if ip not in esp_ips:
                esp_ips.append(ip)
        elif ip.startswith(hot_pre):
            if ip not in hot_ips:
                hot_ips.append(ip)
        elif any(ip.startswith(p) for p in prefixes):
            if ip not in other_ips:
                other_ips.append(ip)
    return esp_ips + hot_ips + other_ips


def wifi_find_board(port: int = WIFI_TCP_PORT, verbose: bool = True, stop_event=None):
    """快速定位板子 IP：ARP 现有表 -> mDNS -> 热点 UDP 刷新 ARP -> 并发扫描，全程 bl? 验真防代理假阳性"""
    check_cancelled(stop_event)
    prefixes = wifi_local_prefixes()

    # 1) 零延迟先查当前 ARP 表（乐鑫 OUI + 热点网段设备），直连 bl? 验真
    tried = set()
    for ip in _wifi_arp_candidates(prefixes):
        check_cancelled(stop_event)
        tried.add(ip)
        ok, tag = _wifi_verify_ota_peer(ip, port, timeout=1.0)
        if ok:
            if verbose:
                print("[OK] 通过 ARP 发现板子: %s:%d (%s)" % (ip, port, tag))
            return ip

    # 2) 尝试 mDNS f407ota.local（需通过 bl? 验真）
    try:
        mdns_ip = socket.gethostbyname(WIFI_MDNS_HOST)
        if mdns_ip and not mdns_ip.startswith("127.") and mdns_ip not in tried:
            tried.add(mdns_ip)
            ok, tag = _wifi_verify_ota_peer(mdns_ip, port, timeout=1.0)
            if ok:
                if verbose:
                    print("[OK] 通过 mDNS (%s) 找到板子: %s:%d (%s)" % (WIFI_MDNS_HOST, mdns_ip, port, tag))
                return mdns_ip
    except OSError:
        pass

    if verbose:
        print("[INFO] 扫描网段: %s（热点 \"%s\" 优先）" % (", ".join(p + "0/24" for p in prefixes), WIFI_PC_AP_SSID))

    # 3) UDP 触发热点网段 ARP 刷新，再次检查新出现的设备
    scan_prefixes = [p for p in prefixes if p.startswith(WIFI_PC_AP_SUBNET + ".")] or prefixes[:2]
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for pre in scan_prefixes:
            for i in range(2, 255):
                try:
                    udp.sendto(b"", (pre + str(i), 9))
                except OSError:
                    pass
    finally:
        udp.close()
    time.sleep(0.45)
    check_cancelled(stop_event)

    for ip in _wifi_arp_candidates(prefixes):
        if ip in tried:
            continue
        check_cancelled(stop_event)
        tried.add(ip)
        ok, tag = _wifi_verify_ota_peer(ip, port, timeout=1.0)
        if ok:
            if verbose:
                print("[OK] 通过 ARP 刷新发现板子: %s:%d (%s)" % (ip, port, tag))
            return ip

    # 4) 兜底：并发扫描端口并逐一 bl? 验真
    ips = [pre + str(i) for pre in scan_prefixes for i in range(2, 255) if (pre + str(i)) not in tried]

    def probe(ip):
        if stop_event is not None and stop_event.is_set():
            return None
        ok, tag = _wifi_verify_ota_peer(ip, port, timeout=0.6)
        return (ip, tag) if ok else None

    hits = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=64) as ex:
        for r in ex.map(probe, ips):
            if r:
                hits.append(r)
    if hits:
        hits.sort(key=lambda x: tuple(int(v) for v in x[0].split(".")))
        ip, tag = hits[0]
        if verbose:
            print("[OK] 扫描发现板子: %s:%d (%s)" % (ip, port, tag))
        return ip
    return None


class WifiLink:
    def __init__(self, host: str, port: int = WIFI_TCP_PORT, timeout: float = 5.0):
        self.host = host
        self.port = int(port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(float(timeout))
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self.sock.connect((host, self.port))
        self.buf = b""
        self.bl_ver = PROTO.BL_VERSION
        self._hb_pend = b""

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    def send_raw(self, data: bytes):
        self.sock.sendall(data)

    def send_line(self, text: str):
        self.sock.sendall((text + "\r\n").encode("ascii", errors="replace"))

    def fill(self, timeout: float = 0.4) -> int:
        self.sock.settimeout(timeout)
        try:
            data = self.sock.recv(4096)
        except socket.timeout:
            return 0
        if not data:
            raise ConnectionError("板端已关闭 TCP 连接")
        self.buf += data
        return len(data)

    def out_clean(self, data: bytes):
        s = self._hb_pend + data
        self._hb_pend = b""
        out = bytearray()
        while True:
            i = s.find(b"[BL] alive")
            if i < 0:
                out += s
                break
            out += s[:i]
            j = s.find(b"\n", i)
            if j < 0:
                self._hb_pend = s[i:]
                break
            s = s[j + 1:]
        if out:
            sys.stdout.write(bytes(out).decode("utf-8", errors="replace"))
            sys.stdout.flush()

    def state(self, wait: float = 0.0) -> str:
        """零发包判活：返回 'alive' / 'dead'"""
        if not _LINK_LOCK.acquire(blocking=False):
            return "alive"
        try:
            for _ in range(6):
                try:
                    r, _, _ = select.select([self.sock], [], [], wait)
                except (OSError, ValueError):
                    return "dead"
                wait = 0.0
                if not r:
                    return "alive"
                try:
                    data = self.sock.recv(4096)
                except (BlockingIOError, TimeoutError):
                    return "alive"
                except (ConnectionError, OSError):
                    return "dead"
                if not data:
                    return "dead"
                self.buf += data
                if len(self.buf) > 8192:
                    self.buf = self.buf[-2048:]
            return "alive"
        finally:
            _LINK_LOCK.release()

    def probe_bl(self, timeout: float = WIFI_HB_WAIT) -> str:
        """轻推空行 + 听心跳，返回 'hb' / 'old_fw' / 'none' / 'dead'"""
        try:
            self.send_raw(b"\r\n")
        except OSError:
            return "dead"
        end = time.time() + timeout
        while time.time() < end:
            m = _HB_RE.search(self.buf)
            if m:
                try:
                    self.bl_ver = int(m.group(2), 16)
                except ValueError:
                    self.bl_ver = PROTO.BL_VERSION
                return "hb"
            try:
                self.fill(0.2)
            except (ConnectionError, OSError):
                return "dead"
        if b"[1]Serial" in self.buf:
            return "old_fw"
        return "none"

    def wait_any(self, needles, timeout: float = 20.0, stop_event=None):
        end = time.time() + timeout
        while True:
            check_cancelled(stop_event)
            hits = [(self.buf.find(n), n) for n in needles]
            hits = [(i, n) for i, n in hits if i >= 0]
            if hits:
                i, n = min(hits, key=lambda x: x[0])
                cut = i + len(n)
                out, self.buf = self.buf[:cut], self.buf[cut:]
                self.out_clean(out)
                return n
            if time.time() >= end:
                if self.buf:
                    self.out_clean(self.buf)
                    self.buf = b""
                return None
            try:
                self.fill(0.3)
            except (ConnectionError, OSError):
                return None

    def wait_start_c(self, timeout: float = 120.0, stop_event=None) -> bool:
        end = time.time() + timeout
        text = b""
        prev = b"\n"
        armed = False
        while time.time() < end:
            check_cancelled(stop_event)
            if not self.buf:
                self.fill(0.3)
                continue
            b = self.buf[:1]
            self.buf = self.buf[1:]
            if b == bytes([PROTO.XM_POLL_CHAR]) and armed and prev in (b"\n", b"C"):
                return True
            text += b
            prev = b
            if (not armed) and (b"ready" in text):
                armed = True
                self.out_clean(text)
                text = b""
            elif armed and (b"\n" in text):
                self.out_clean(text)
                text = b""
        if text:
            self.out_clean(text)
        return False

    def wait_xm_resp(self, timeout: float = WIFI_PKT_TIMEOUT, stop_event=None):
        end = time.time() + timeout
        while time.time() < end:
            check_cancelled(stop_event)
            if not self.buf:
                self.fill(min(0.25, max(0.02, end - time.time())))
                continue
            b = self.buf[0]
            self.buf = self.buf[1:]
            if b in (PROTO.XM_ACK, PROTO.XM_NAK):
                return b
        return None


def wifi_wait_bl_heartbeat(ip: str, port: int = WIFI_TCP_PORT, wait_s: float = 90.0, stop_event=None):
    print("[INFO] 等待板子重启进入 WiFi BootLoader（最多 %ds）..." % int(wait_s))
    deadline = time.time() + wait_s
    cur_ip = ip
    last_rediscover = time.time()
    link = None
    while time.time() < deadline:
        check_cancelled(stop_event)
        if link is None:
            try:
                link = WifiLink(cur_ip, port, timeout=2.0)
            except OSError:
                if time.time() - last_rediscover >= 12.0:
                    last_rediscover = time.time()
                    found = wifi_find_board(port, verbose=False, stop_event=stop_event)
                    if found and found != cur_ip:
                        print("[INFO] 板子重启后 DHCP IP 变为 %s" % found)
                        cur_ip = found
                else:
                    time.sleep(0.5)
                continue
        st = link.probe_bl(3.0)
        if st == "hb":
            print("[OK] 收到 WiFi BL 心跳 (ver 0x%04X)" % link.bl_ver)
            return link
        if st == "old_fw":
            link.close()
            raise RuntimeError("板端 BootLoader 为旧固件（WiFi 心跳未输出至 TCP），请重烧新版 BL")
        if st == "dead":
            link.close()
            link = None
    if link is not None:
        link.close()
    return None


def wifi_xmodem_send(link: WifiLink, fw: bytes, on_progress=None, stop_event=None) -> bool:
    pkt_sz = PROTO.XM_PACKET_SIZE
    n_pkts = (len(fw) + pkt_sz - 1) // pkt_sz
    print("\n[4/4] WiFi Xmodem-1K 传输中: 共 %d 包 (%d 字节)" % (n_pkts, len(fw)))
    t0 = time.time()
    pkt_no = 1
    offset = 0

    for idx in range(n_pkts):
        check_cancelled(stop_event)
        chunk = fw[offset:offset + pkt_sz]
        offset += pkt_sz
        if len(chunk) < pkt_sz:
            chunk += bytes([XM_PAD]) * (pkt_sz - len(chunk))
        seq = pkt_no & 0xFF
        crc = crc16_xmodem(chunk)
        frame = bytes([PROTO.XM_STX, seq, 0xFF - seq]) + chunk + bytes([(crc >> 8) & 0xFF, crc & 0xFF])

        acked = False
        for _ in range(WIFI_MAX_RETRIES):
            check_cancelled(stop_event)
            link.send_raw(frame)
            if link.wait_xm_resp(WIFI_PKT_TIMEOUT, stop_event) == PROTO.XM_ACK:
                acked = True
                break
        if not acked:
            raise RuntimeError("WiFi Xmodem 包 %d 重试 %d 次无 ACK" % (idx + 1, WIFI_MAX_RETRIES))

        if on_progress:
            dt = max(time.time() - t0, 1e-3)
            on_progress(idx + 1, n_pkts, min(offset, len(fw)) / dt / 1024.0)

        pkt_no = (pkt_no + 1) & 0xFF
        if pkt_no == 0:
            pkt_no = 1

    for attempt in range(3):
        check_cancelled(stop_event)
        link.send_raw(bytes([PROTO.XM_EOT]))
        if link.wait_xm_resp(WIFI_EOT_TIMEOUT, stop_event) == PROTO.XM_ACK:
            print("\n[OK] WiFi EOT 已确认，等待板端 CRC32 校验 ...")
            return True
        print("[WARN] WiFi EOT 第 %d 次未获确认，重试 ..." % (attempt + 1))
    return False


def wifi_transfer(link: WifiLink, wifi_state: str, op: str, block: int, fw: bytes = b"",
                  on_progress=None, stop_event=None):
    """返回 (result_msg, new_link_or_None)"""
    t_start = time.time()
    ip, port = link.host, link.port
    if wifi_state != "bl":
        print("[1/4] 板子在 APP，发送 \"%s\" 触发复位进 WiFi BL ..." % PROTO.MAGIC)
        try:
            link.send_line(PROTO.MAGIC)
            hit = link.wait_any([PROTO.ACK.encode("ascii"), b"[BL] alive wifi", b"[1]Serial"], 3.0, stop_event)
        except OSError:
            hit = None
        if hit == b"[1]Serial":
            raise RuntimeError("板端为旧版 BL，请更新 BootLoader")
        if hit != b"[BL] alive wifi":
            link.close()
            link = wifi_wait_bl_heartbeat(ip, port, wait_s=90.0, stop_event=stop_event)
            if link is None:
                raise RuntimeError("未等到板子进入 WiFi BootLoader 心跳（请检查热点连接）")

    # 进控制台菜单
    if b"[3]" not in link.buf:
        print("[2/4] 发送 \"%s\" 进入 WiFi 控制台 ..." % PROTO.MAGIC)
        link.send_line(PROTO.MAGIC)
        if link.wait_any([b"[3]"], 20.0, stop_event) is None:
            raise RuntimeError("未等到 BootLoader 菜单")
    else:
        link.wait_any([b"[3]"], 2.0, stop_event)

    if op == "copy":
        if not (1 <= block <= 8):
            raise RuntimeError("拷贝块号只能 1~8")
        print("[3/4] 发送 '3' 拷贝外部备份块 %d -> A 区 ..." % block)
        link.send_line("3")
        if link.wait_any([b"1~8"], 10.0, stop_event) is None:
            raise RuntimeError("板端未提示选块")
        link.send_line(str(block))
        hit = link.wait_any([b"Restart", b"apply failed", b"CRC32 mismatch", b"Invalid block"], 180.0, stop_event)
        if hit == b"Restart":
            return "WiFi 拷贝块 %d → A 区完成（%.1fs）" % (block, time.time() - t_start), link
        raise RuntimeError("WiFi 拷贝失败，A 区未被改动")

    # Download
    if block == 0:
        print("[3/4] 发送 '1' 选择内部 A 区（暂存提交）")
        link.send_line("1")
    else:
        print("[3/4] 发送 '2' 选择外部备份块 %d" % block)
        link.send_line("2")
        if link.wait_any([b"1~8"], 10.0, stop_event) is None:
            raise RuntimeError("板端未提示选块")
        link.send_line(str(block))

    if link.wait_any([b"hex"], 10.0, stop_event) is None:
        raise RuntimeError("板端未提示输入固件大小")

    size_line = "%X,%08X" % (len(fw), zlib.crc32(fw) & 0xFFFFFFFF)
    print("      发送大小与 CRC32: %s (%d 字节)" % (size_line, len(fw)))
    link.send_line(size_line)
    if not link.wait_start_c(120.0, stop_event):
        raise RuntimeError("等待 WiFi Xmodem 'C' 超时")

    if not wifi_xmodem_send(link, fw, on_progress=on_progress, stop_event=stop_event):
        raise RuntimeError("WiFi Xmodem 未完成")

    # 等待整片 CRC32 校验与复位结果
    text = b""
    end = time.time() + 60.0
    while time.time() < end:
        check_cancelled(stop_event)
        if link.buf:
            chunk, link.buf = link.buf, b""
            link.out_clean(chunk)
            text += chunk
            if b"CRC32 check FAILED" in text:
                raise RuntimeError("板端整片 CRC32 校验失败，A 区未应用")
            if b"flash finish failed" in text or b"stage commit failed" in text:
                raise RuntimeError("板端 Flash 写入或提交失败")
            if (b"Restart" in text) or (b"ota flag cleared" in text) or (b"Wrote data of size" in text):
                dt = time.time() - t_start
                return "WiFi 下载块 %d 完成（%d B，%.1fs，%.1f KB/s）" % (
                    block, len(fw), dt, len(fw) / max(dt, 0.1) / 1024.0
                ), link
        try:
            link.fill(0.4)
        except (ConnectionError, OSError):
            break
    if (b"Restart" in text) or (b"ota flag cleared" in text):
        dt = time.time() - t_start
        return "WiFi 下载块 %d 完成（%d B，%.1fs）" % (block, len(fw), dt), link
    raise RuntimeError("未收到板端校验结果")


def wifi_run_ota(host: str, op: str, block: int, fw: bytes = b"",
                 on_ip=None, on_progress=None, stop_event=None) -> str:
    """一次性 WiFi OTA：空 host 自动发现 -> 连接 -> 探测 BL/APP -> 传输 -> 干净关闭"""
    target = (host or "").strip()
    if not target:
        target = wifi_find_board(WIFI_TCP_PORT, verbose=True, stop_event=stop_event)
        if not target:
            raise RuntimeError(
                "未发现开放 %d 端口的板子（请确认热点 \"%s\" 已开启或手动输入 IP）"
                % (WIFI_TCP_PORT, WIFI_PC_AP_SSID)
            )
    if on_ip:
        on_ip(target)
    print("[INFO] 连接 WiFi 目标 %s:%d ..." % (target, WIFI_TCP_PORT))
    lk = WifiLink(target, WIFI_TCP_PORT, timeout=3.0)
    try:
        st = lk.probe_bl(WIFI_HB_WAIT)
        if st == "old_fw":
            raise RuntimeError("板端 BootLoader 为旧固件（无 WiFi TCP 心跳），请重烧新版 BL")
        if st == "dead":
            raise RuntimeError("TCP 连接建立后即断开，请重试")
        role = "bl" if st == "hb" else "app"
        print("[OK] 已连通 %s:%d（当前位于 %s）" % (target, WIFI_TCP_PORT, "BootLoader" if role == "bl" else "APP"))
        msg, lk = wifi_transfer(lk, role, op, block, fw, on_progress=on_progress, stop_event=stop_event)
        return msg
    finally:
        if lk is not None:
            lk.close()


def wifi_probe_once(host: str, force_scan: bool = False, stop_event=None):
    """一次性 WiFi 扫描/探测（不保留常驻 socket），返回 (ip, role_desc)"""
    target = "" if force_scan else (host or "").strip()
    if not target:
        target = wifi_find_board(WIFI_TCP_PORT, verbose=True, stop_event=stop_event)
        if not target:
            raise RuntimeError(
                "未发现开放 %d 端口的板子（请确认热点 \"%s\" 已开启且板子已连网）"
                % (WIFI_TCP_PORT, WIFI_PC_AP_SSID)
            )
    lk = WifiLink(target, WIFI_TCP_PORT, timeout=3.0)
    try:
        st = lk.probe_bl(WIFI_HB_WAIT)
        if st == "old_fw":
            raise RuntimeError("板端为旧版 BootLoader（无 WiFi TCP 心跳）")
        if st == "dead":
            raise RuntimeError("连接建立后即断开，请重试")
        if st == "hb":
            return target, "BL %04X" % lk.bl_ver
        ok, tag = _wifi_verify_ota_peer(target, WIFI_TCP_PORT, timeout=1.2)
        return target, (tag if ok else "APP")
    finally:
        lk.close()


# =============================================================================
#  5. 通道 3：CAN OTA 引擎（ISO-TP + 周立功/致远 usbcan_x64.dll + 自检）
# =============================================================================
VCI_USBCAN2 = 4
DEFAULT_CAN_DLL = r"D:\yingyong\CANalyst\ZHIYUAN USBCAN Driver\xp_win7_win8\x64\usbcan_x64.dll"
DLL_SEARCH_GLOBS = [
    r"D:\yingyong\CANalyst\*\*\x64\usbcan_x64.dll",
    r"D:\yingyong\CANalyst\*x64\usbcan_x64.dll",
    r"C:\Program Files (x86)\ZLG\*\*\x64\usbcan_x64.dll",
    r"C:\Program Files\ZLG\*\*\x64\usbcan_x64.dll",
    r"D:\*\CANalyst\*\*\x64\usbcan_x64.dll",
]
CAN_BITRATE_TIMING = {
    1000000: (0x00, 0x14),
    800000: (0x00, 0x16),
    500000: (0x00, 0x1C),
    250000: (0x01, 0x1C),
    125000: (0x03, 0x1C),
    100000: (0x04, 0x1C),
    50000: (0x09, 0x1C),
}
PCI_SF, PCI_FF, PCI_CF, PCI_FC = 0x00, 0x10, 0x20, 0x30


class VCI_INIT_CONFIG(ctypes.Structure):
    _fields_ = [
        ("AccCode", wintypes.DWORD),
        ("AccMask", wintypes.DWORD),
        ("Reserved", wintypes.DWORD),
        ("Filter", ctypes.c_ubyte),
        ("Timing0", ctypes.c_ubyte),
        ("Timing1", ctypes.c_ubyte),
        ("Mode", ctypes.c_ubyte),
    ]


class VCI_CAN_OBJ(ctypes.Structure):
    _fields_ = [
        ("ID", wintypes.UINT),
        ("TimeStamp", wintypes.UINT),
        ("TimeFlag", ctypes.c_ubyte),
        ("SendType", ctypes.c_ubyte),
        ("RemoteFlag", ctypes.c_ubyte),
        ("ExternFlag", ctypes.c_ubyte),
        ("DataLen", ctypes.c_ubyte),
        ("Data", ctypes.c_ubyte * 8),
        ("Reserved", ctypes.c_ubyte * 3),
    ]


class IsotpError(RuntimeError):
    pass


def find_can_dll(explicit=None):
    cands = [
        explicit,
        os.environ.get("USBCAN_DLL"),
        DEFAULT_CAN_DLL,
        os.path.join(HERE, "usbcan_x64.dll"),
        os.path.join(HERE, "dll", "usbcan_x64.dll"),
    ]
    for p in cands:
        if p and os.path.isfile(p):
            return os.path.abspath(p)
    for pat in DLL_SEARCH_GLOBS:
        for hit in glob.glob(pat):
            if os.path.isfile(hit):
                return os.path.abspath(hit)
    return None


def probe_usbcan(dll_path=None) -> str:
    """内置 USB-CAN 自检（替代独立 _can_probe.py）"""
    print("=" * 56)
    print(" USB-CAN 驱动 / 设备 / 占用自检")
    print("=" * 56)
    arch = platform.architecture()[0]
    print("Python : %s (%s)" % (sys.version.split()[0], arch))
    dll = find_can_dll(dll_path)
    print("DLL    : %s" % (dll or "(未找到)"))
    if not dll:
        raise RuntimeError("未找到 usbcan_x64.dll，可设环境变量 USBCAN_DLL 指定路径")
    try:
        d = ctypes.WinDLL(dll)
    except OSError as e:
        raise RuntimeError("加载 DLL 失败: %s（64位 Python 须配 usbcan_x64.dll）" % e)
    print("加载   : OK")

    d.VCI_OpenDevice.argtypes = [ctypes.c_ulong, ctypes.c_ulong, ctypes.c_ulong]
    d.VCI_OpenDevice.restype = ctypes.c_ulong
    d.VCI_CloseDevice.argtypes = [ctypes.c_ulong, ctypes.c_ulong]
    d.VCI_CloseDevice.restype = ctypes.c_ulong

    ok_devs = []
    for dev in (4, 3, 0, 1, 20):
        r = d.VCI_OpenDevice(dev, 0, 0)
        print("  devType %-2d -> %s" % (dev, "OK (可用)" if r == 1 else "失败"))
        if r == 1:
            ok_devs.append(dev)
            d.VCI_CloseDevice(dev, 0)

    if 4 in ok_devs:
        return "USB-CAN 自检通过 (devType=4 可用)"
    if ok_devs:
        return "USB-CAN 打开成功，但可用 devType=%s（非 4）" % ok_devs
    raise RuntimeError("所有 devType 均无法打开：请检查 USB-CAN 插入状态或是否被 foc_monitor.py 占用")


class IsotpCodec:
    """纯 ISO-TP 编解码状态机（底层收发抽象出来，既驱动真实 VCI 也支持本地环回自测）"""

    def __init__(self, send_frame, recv_frame, flush_rx=None):
        self._send_frame = send_frame
        self._recv_frame = recv_frame
        self._flush_rx = flush_rx or (lambda: None)

    def send(self, payload: bytes, stop_event=None):
        n = len(payload)
        if n == 0 or n > 0xFFF:
            raise IsotpError("ISO-TP 长度非法: %d" % n)
        if n <= 7:
            self._send_frame(bytes([PCI_SF | n]) + payload)
            return

        self._send_frame(bytes([PCI_FF | ((n >> 8) & 0x0F), n & 0xFF]) + payload[:6])
        fc = self._recv_frame(1.0, stop_event)
        if fc is None or (fc[0] & 0xF0) != PCI_FC:
            raise IsotpError("未收到流控帧 FC, 实际: %r" % (fc,))
        fs = fc[0] & 0x0F
        if fs != 0x00:
            raise IsotpError("板端 FC 异常, fs=0x%02X" % fs)
        stmin = fc[2] if len(fc) >= 3 else 0
        if stmin > 0x7F:
            stmin = 1

        offset = 6
        sn = 1
        while offset < n:
            check_cancelled(stop_event)
            chunk = payload[offset:offset + 7]
            self._send_frame(bytes([PCI_CF | sn]) + chunk)
            offset += len(chunk)
            sn = (sn + 1) & 0x0F
            if stmin:
                time.sleep(stmin / 1000.0)

    def recv(self, timeout: float, stop_event=None) -> bytes:
        end = time.time() + timeout
        while True:
            check_cancelled(stop_event)
            rem = max(0.0, end - time.time())
            first = self._recv_frame(rem, stop_event)
            if first is None:
                raise IsotpError("接收超时，未收到板端回复")
            pci = first[0] & 0xF0
            if pci == PCI_SF:
                n = first[0] & 0x0F
                return first[1:1 + n]
            if pci == PCI_FF:
                break

        total = ((first[0] & 0x0F) << 8) | first[1]
        buf = bytearray(first[2:8])
        self._send_frame(bytes([PCI_FC, 0x00, 0x00]))
        sn = 1
        while len(buf) < total:
            check_cancelled(stop_event)
            rem = max(0.0, end - time.time())
            if rem <= 0:
                raise IsotpError("ISO-TP 多帧接收超时")
            cf = self._recv_frame(rem, stop_event)
            if cf is None or (cf[0] & 0xF0) != PCI_CF:
                raise IsotpError("期望 CF，收到: %r" % (cf,))
            if (cf[0] & 0x0F) != sn:
                raise IsotpError("CF 序号错: 期望 %d, 实际 %d" % (sn, cf[0] & 0x0F))
            take = min(7, total - len(buf))
            buf.extend(cf[1:1 + take])
            sn = (sn + 1) & 0x0F
        return bytes(buf[:total])

    def request(self, payload: bytes, timeout: float = 5.0, stop_event=None) -> bytes:
        self._flush_rx()
        self.send(payload, stop_event)
        return self.recv(timeout, stop_event)


class CanOtaLink:
    def __init__(self, channel: int = 0, bitrate: int = None, dll_path: str = None,
                 rx_id: int = None, tx_id: int = None, extended: bool = None):
        self.channel = int(channel)
        self.bitrate = int(bitrate or PROTO.CAN_BAUD)
        self.rx_id = PROTO.CAN_RX_ID if rx_id is None else rx_id
        self.tx_id = PROTO.CAN_TX_ID if tx_id is None else tx_id
        self.extended = PROTO.CAN_IDE_EXT if extended is None else bool(extended)
        self._opened = False

        dll_file = find_can_dll(dll_path)
        if not dll_file:
            raise RuntimeError("找不到 usbcan_x64.dll（可设环境变量 USBCAN_DLL）")
        if self.bitrate not in CAN_BITRATE_TIMING:
            raise RuntimeError("不支持的 CAN 波特率: %d" % self.bitrate)

        try:
            self.dll = ctypes.WinDLL(dll_file)
        except OSError as e:
            raise RuntimeError("加载 %s 失败: %s（须使用 64 位 Python）" % (dll_file, e))

        self.dll.VCI_OpenDevice.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD]
        self.dll.VCI_OpenDevice.restype = wintypes.DWORD
        self.dll.VCI_InitCAN.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.POINTER(VCI_INIT_CONFIG)]
        self.dll.VCI_InitCAN.restype = wintypes.DWORD
        self.dll.VCI_StartCAN.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD]
        self.dll.VCI_StartCAN.restype = wintypes.DWORD
        self.dll.VCI_ResetCAN.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD]
        self.dll.VCI_ResetCAN.restype = wintypes.DWORD
        self.dll.VCI_CloseDevice.argtypes = [wintypes.DWORD, wintypes.DWORD]
        self.dll.VCI_CloseDevice.restype = wintypes.DWORD
        self.dll.VCI_Transmit.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.POINTER(VCI_CAN_OBJ), wintypes.DWORD]
        self.dll.VCI_Transmit.restype = wintypes.DWORD
        self.dll.VCI_Receive.argtypes = [wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.POINTER(VCI_CAN_OBJ), wintypes.DWORD, wintypes.DWORD]
        self.dll.VCI_Receive.restype = wintypes.DWORD

        if self.dll.VCI_OpenDevice(VCI_USBCAN2, 0, 0) != 1:
            raise RuntimeError("VCI_OpenDevice 失败：请检查 USB-CAN 插入状态，并确认 foc_monitor.py 等程序未占用设备")
        self._opened = True

        t0, t1 = CAN_BITRATE_TIMING[self.bitrate]
        cfg = VCI_INIT_CONFIG(0, 0xFFFFFFFF, 0, 1, t0, t1, 0)
        if self.dll.VCI_InitCAN(VCI_USBCAN2, 0, self.channel, ctypes.byref(cfg)) != 1:
            self.close()
            raise RuntimeError("VCI_InitCAN(ch=%d) 失败" % self.channel)
        if self.dll.VCI_StartCAN(VCI_USBCAN2, 0, self.channel) != 1:
            self.close()
            raise RuntimeError("VCI_StartCAN(ch=%d) 失败" % self.channel)

        self.isotp = IsotpCodec(self._send_raw, self._recv_raw, self._flush_rx)
        self._flush_rx()

    def _flush_rx(self):
        buf = (VCI_CAN_OBJ * 64)()
        for _ in range(4):
            n = self.dll.VCI_Receive(VCI_USBCAN2, 0, self.channel, buf, 64, 5)
            if n <= 0:
                break

    def _send_raw(self, data: bytes):
        frm = VCI_CAN_OBJ()
        frm.ID = self.rx_id
        frm.ExternFlag = 1 if self.extended else 0
        frm.RemoteFlag = 0
        frm.SendType = 0
        frm.DataLen = len(data)
        for i in range(min(8, len(data))):
            frm.Data[i] = data[i]
        n = self.dll.VCI_Transmit(VCI_USBCAN2, 0, self.channel, ctypes.byref(frm), 1)
        if n != 1:
            raise IsotpError("CAN 发送失败 (VCI_Transmit=%d)" % n)

    def _recv_raw(self, timeout: float, stop_event=None):
        buf = (VCI_CAN_OBJ * 64)()
        end = time.time() + timeout
        while time.time() < end:
            check_cancelled(stop_event)
            wait_ms = max(1, min(50, int((end - time.time()) * 1000)))
            n = self.dll.VCI_Receive(VCI_USBCAN2, 0, self.channel, buf, 64, wait_ms)
            if n > 0:
                for i in range(n):
                    f = buf[i]
                    if bool(f.ExternFlag) == self.extended and f.ID == self.tx_id and f.DataLen > 0:
                        return bytes(f.Data[:f.DataLen])
        return None

    def close(self):
        if self._opened:
            self._opened = False
            try:
                self.dll.VCI_ResetCAN(VCI_USBCAN2, 0, self.channel)
                self.dll.VCI_CloseDevice(VCI_USBCAN2, 0)
            except Exception:
                pass


def can_probe_ident(isotp: IsotpCodec, timeout: float = 1.5, stop_event=None):
    """零副作用 CAN 身份探测：发送 IDENT (0x06)，返回 (role, ver) 或 (None, None)"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        check_cancelled(stop_event)
        try:
            resp = isotp.request(bytes([PROTO.CMD_IDENT]), timeout=0.3, stop_event=stop_event)
        except IsotpError:
            resp = None
        if resp and len(resp) >= 4 and resp[0] == PROTO.ACK_IDENT:
            ver = resp[1] | (resp[2] << 8)
            role_code = resp[3]
            if role_code == 0x00:
                role = "BL"
            elif role_code == 0x01:
                role = "APP"
            else:
                role = "DEV(0x%02X)" % role_code
            return role, ver
    return None, None


def can_ping_bl(isotp: IsotpCodec, timeout: float = 20.0, stop_event=None) -> int:
    """持续发送 CAN PING，返回 BootLoader 版本号；超时抛出 RuntimeError"""
    deadline = time.time() + timeout
    attempt = 0
    last_log = 0.0
    while time.time() < deadline:
        check_cancelled(stop_event)
        attempt += 1
        try:
            resp = isotp.request(bytes([PROTO.CMD_PING]), timeout=0.25, stop_event=stop_event)
        except IsotpError:
            resp = None
        if resp and len(resp) >= 4 and resp[0] == PROTO.ACK_PING:
            ver = resp[1] | (resp[2] << 8)
            print("[OK] CAN PING 命中 BootLoader: ver=0x%04X (%s)" % (ver, PROTO.res_str(resp[3])))
            return ver
        now = time.time()
        if now - last_log >= 2.0:
            print("[INFO] CAN PING 等待中... 第 %d 次，剩余 %.0fs（请确认接线/120R 或按板子复位）"
                  % (attempt, max(0.0, deadline - now)))
            last_log = now
    raise RuntimeError("CAN PING 超时(%.0fs)：未收到板端 0x%03X 回复（请检查 CANH/CANL 接线、120R 终端电阻、通道号 ch0/1）"
                       % (timeout, PROTO.CAN_TX_ID))


def can_run_ota_isotp(isotp: IsotpCodec, op: str, block: int, fw: bytes = b"",
                      ping_timeout: float = 20.0, on_progress=None, stop_event=None) -> str:
    """纯协议层 CAN OTA 执行（供真实 CanOtaLink 与环回自测共用）"""
    t_start = time.time()
    print("[1/4] CAN PING 探测 BootLoader (TX=0x%03X RX=0x%03X %s) ..."
          % (PROTO.CAN_RX_ID, PROTO.CAN_TX_ID, "扩展帧" if PROTO.CAN_IDE_EXT else "标准帧"))
    can_ping_bl(isotp, timeout=ping_timeout, stop_event=stop_event)

    if op == "copy":
        if not (1 <= block <= 8):
            raise RuntimeError("拷贝块号只能 1~8")
        print("[2/2] 发送 CAN COPY: 外部备份块 %d -> A 区 ..." % block)
        resp = isotp.request(bytes([PROTO.CMD_COPY, block]), timeout=240.0, stop_event=stop_event)
        if len(resp) < 2 or resp[0] != PROTO.ACK_COPY:
            raise RuntimeError("COPY 响应异常: %s" % resp.hex(" "))
        if resp[1] != PROTO.RES_OK:
            raise RuntimeError("COPY 失败: %s" % PROTO.res_str(resp[1]))
        return "CAN 拷贝块 %d → A 区完成（%.1fs）" % (block, time.time() - t_start)

    size = len(fw)
    crc = zlib.crc32(fw) & 0xFFFFFFFF
    print("[2/4] CAN START (block=%d size=%d crc=0x%08X) ..." % (block, size, crc))
    start_pkt = bytes([PROTO.CMD_START]) + struct.pack("<IIB", size, crc, block)
    resp = isotp.request(start_pkt, timeout=60.0, stop_event=stop_event)
    if len(resp) < 2 or resp[0] != PROTO.ACK_START or resp[1] != PROTO.RES_OK:
        code = resp[1] if len(resp) >= 2 else 0xFF
        raise RuntimeError("START 失败: %s" % PROTO.res_str(code))

    blk_sz = 1024
    n_blks = (size + blk_sz - 1) // blk_sz
    print("[3/4] CAN DATA 传输 %d 个 1KB 数据块 ..." % n_blks)
    t_data = time.time()
    for seq in range(n_blks):
        check_cancelled(stop_event)
        chunk = fw[seq * blk_sz:(seq + 1) * blk_sz]
        pkt = bytes([PROTO.CMD_DATA]) + struct.pack("<H", seq) + chunk
        ok = False
        last = ""
        for _ in range(4):
            check_cancelled(stop_event)
            try:
                r = isotp.request(pkt, timeout=5.0, stop_event=stop_event)
            except IsotpError as e:
                last = str(e)
                continue
            if len(r) >= 4 and r[0] == PROTO.ACK_DATA and r[1] == (seq & 0xFF) and r[2] == ((seq >> 8) & 0xFF) and r[3] == 0:
                ok = True
                break
            last = r.hex(" ")
        if not ok:
            raise RuntimeError("CAN 块 %d 重试 4 次失败 (%s)" % (seq, last))
        if on_progress:
            dt = max(time.time() - t_data, 1e-3)
            on_progress(seq + 1, n_blks, min((seq + 1) * blk_sz, size) / dt / 1024.0)

    print("\n[4/4] CAN END (整片 CRC32 校验与提交) ...")
    end_pkt = bytes([PROTO.CMD_END]) + struct.pack("<II", size, crc)
    resp = isotp.request(end_pkt, timeout=60.0, stop_event=stop_event)
    if len(resp) < 2 or resp[0] != PROTO.ACK_END:
        raise RuntimeError("END 响应异常: %s" % resp.hex(" "))
    if resp[1] != PROTO.RES_OK:
        raise RuntimeError("END 校验失败: %s（旧固件未受损）" % PROTO.res_str(resp[1]))

    dt = time.time() - t_start
    return "CAN 下载块 %d 完成（%d B，%.1fs，%.1f KB/s）" % (
        block, size, dt, size / max(dt, 0.1) / 1024.0
    )


def can_run_ota(can_ch: int, bitrate: int, op: str, block: int, fw: bytes = b"",
                reset_serial_port: str = "", ping_timeout: float = 20.0,
                on_progress=None, stop_event=None) -> str:
    link = CanOtaLink(channel=can_ch, bitrate=bitrate)
    try:
        if reset_serial_port:
            print("[INFO] 通过串口 %s 触发复位，随即立刻发起 CAN PING 抢占 2s 窗口 ..." % reset_serial_port)
            ser = open_serial_no_reset(reset_serial_port, timeout=0.05)
            try:
                ser_pulse_reset(ser)
            finally:
                ser.close()
        return can_run_ota_isotp(
            link.isotp, op=op, block=block, fw=fw,
            ping_timeout=ping_timeout, on_progress=on_progress, stop_event=stop_event
        )
    finally:
        link.close()


# =============================================================================
#  6. 协议层本地环回自测（不依赖外部硬件，验证 Xmodem + WiFi TCP + CAN ISO-TP）
# =============================================================================
def run_protocol_self_test() -> bool:
    print("=" * 60)
    print(" 三通道协议层环回自测 (Proto / CAN ISO-TP / WiFi TCP)")
    print("=" * 60)
    print("[协议]", PROTO.summary())

    # 造一份合法向量表的 3500 B 测试镜像（覆盖多帧 + 非对齐尾块）
    test_fw = struct.pack("<II", 0x20020000, 0x08008101) + bytes((i * 37 + 13) & 0xFF for i in range(3492))
    info = inspect_firmware(test_fw)
    assert info["vec_ok"], info["vec_msg"]
    print("[PASS] 固件向量表预校验: %s, CRC32=0x%08X" % (info["vec_msg"], info["crc"]))

    # --- A. CAN ISO-TP 环回模拟板端 BootLoader ---
    pc_to_mcu = queue.Queue()
    mcu_to_pc = queue.Queue()
    mcu_mem = bytearray()
    mcu_meta = {}
    stop_mcu = threading.Event()

    def mcu_can_worker():
        rx_buf = bytearray()
        rx_total = 0
        rx_sn = 1
        while not stop_mcu.is_set():
            try:
                frm = pc_to_mcu.get(timeout=0.05)
            except queue.Empty:
                continue
            pci = frm[0] & 0xF0
            if pci == PCI_SF:
                msg = frm[1:1 + (frm[0] & 0x0F)]
            elif pci == PCI_FF:
                rx_total = ((frm[0] & 0x0F) << 8) | frm[1]
                rx_buf = bytearray(frm[2:8])
                rx_sn = 1
                mcu_to_pc.put(bytes([PCI_FC, 0x00, 0x00]))
                continue
            elif pci == PCI_CF:
                assert (frm[0] & 0x0F) == rx_sn
                rx_sn = (rx_sn + 1) & 0x0F
                take = min(7, rx_total - len(rx_buf))
                rx_buf.extend(frm[1:1 + take])
                if len(rx_buf) < rx_total:
                    continue
                msg = bytes(rx_buf[:rx_total])
            else:
                continue

            cmd = msg[0]
            if cmd == PROTO.CMD_PING:
                rsp = bytes([PROTO.ACK_PING, PROTO.BL_VERSION & 0xFF, PROTO.BL_VERSION >> 8, 0x00])
            elif cmd == PROTO.CMD_START:
                sz, crc, blk = struct.unpack_from("<IIB", msg, 1)
                mcu_meta.update({"size": sz, "crc": crc, "block": blk})
                mcu_mem[:] = bytearray(sz)
                rsp = bytes([PROTO.ACK_START, PROTO.RES_OK])
            elif cmd == PROTO.CMD_DATA:
                seq = struct.unpack_from("<H", msg, 1)[0]
                payload = msg[3:]
                mcu_mem[seq * 1024:seq * 1024 + len(payload)] = payload
                rsp = bytes([PROTO.ACK_DATA, seq & 0xFF, seq >> 8, PROTO.RES_OK])
            elif cmd == PROTO.CMD_END:
                sz, crc = struct.unpack_from("<II", msg, 1)
                calc = zlib.crc32(bytes(mcu_mem[:sz])) & 0xFFFFFFFF
                res = PROTO.RES_OK if (sz == mcu_meta["size"] and calc == crc) else PROTO.RES_CRC_ERR
                rsp = bytes([PROTO.ACK_END, res])
            elif cmd == PROTO.CMD_COPY:
                rsp = bytes([PROTO.ACK_COPY, PROTO.RES_OK if 1 <= msg[1] <= 8 else PROTO.RES_PARAM_ERR])
            elif cmd == PROTO.CMD_IDENT:
                rsp = bytes([PROTO.ACK_IDENT, PROTO.BL_VERSION & 0xFF, PROTO.BL_VERSION >> 8, 0x00])
            else:
                rsp = bytes([0xFF, PROTO.RES_PARAM_ERR])
            mcu_to_pc.put(bytes([PCI_SF | len(rsp)]) + rsp)

    t_can = threading.Thread(target=mcu_can_worker, daemon=True)
    t_can.start()
    try:
        def _recv(timeout, _stop=None):
            try:
                return mcu_to_pc.get(timeout=max(0.01, timeout))
            except queue.Empty:
                return None

        codec = IsotpCodec(lambda d: pc_to_mcu.put(d), _recv)
        role, ver = can_probe_ident(codec, timeout=1.0)
        assert role == "BL" and ver == PROTO.BL_VERSION
        msg_dl = can_run_ota_isotp(codec, "download", 0, test_fw, ping_timeout=3.0)
        assert bytes(mcu_mem) == test_fw
        msg_cp = can_run_ota_isotp(codec, "copy", 1, ping_timeout=3.0)
        print("[PASS] CAN ISO-TP 环回: IDENT=%s %04X | %s | %s" % (role, ver, msg_dl, msg_cp))
    finally:
        stop_mcu.set()
        t_can.join(timeout=1.0)

    # --- B. WiFi TCP Xmodem-1K 环回模拟板端 BootLoader ---
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]
    wifi_got = bytearray()

    def mcu_wifi_worker():
        conn, _ = srv.accept()
        try:
            conn.settimeout(5.0)
            rx_stream = b""

            def recv_until(needle: bytes) -> bytes:
                nonlocal rx_stream
                while needle not in rx_stream:
                    chunk = conn.recv(4096)
                    if not chunk:
                        raise EOFError("client closed")
                    rx_stream += chunk
                i = rx_stream.index(needle) + len(needle)
                part, rx_stream = rx_stream[:i], rx_stream[i:]
                return part

            conn.sendall(b"[BL] alive wifi 0101\r\n")
            recv_until(PROTO.MAGIC.encode("ascii"))
            conn.sendall(b"[1]Serial\r\n[2]Ext\r\n[3]Copy\r\n[4]Boot\r\n")
            recv_until(b"1\r\n")
            conn.sendall(b"Send firmware size in hex (e.g. 1A8000[,CRC32]), end with Enter:\r\n")
            sz_line = recv_until(b"\r\n").decode().strip()
            sz_hex, crc_hex = sz_line.split(",")
            expect_sz = int(sz_hex, 16)
            expect_crc = int(crc_hex, 16)
            conn.sendall(b"Erased, ready. Send Xmodem-1K frames.\r\nC")
            buf = rx_stream
            while True:
                if not buf:
                    buf += conn.recv(4096)
                if buf[0] == PROTO.XM_EOT:
                    conn.sendall(bytes([PROTO.XM_ACK]))
                    break
                while len(buf) < 1029:
                    buf += conn.recv(4096)
                frm, buf = buf[:1029], buf[1029:]
                payload = frm[3:1027]
                rx_crc = (frm[1027] << 8) | frm[1028]
                assert frm[0] == PROTO.XM_STX and ((frm[1] + frm[2]) & 0xFF) == 0xFF
                assert rx_crc == crc16_xmodem(payload)
                wifi_got.extend(payload)
                conn.sendall(bytes([PROTO.XM_ACK]))
            actual = bytes(wifi_got[:expect_sz])
            calc = zlib.crc32(actual) & 0xFFFFFFFF
            assert calc == expect_crc
            conn.sendall(b"CRC32 OK\r\nRestart STM32\r\n")
        finally:
            conn.close()
            srv.close()

    t_wifi = threading.Thread(target=mcu_wifi_worker, daemon=True)
    t_wifi.start()
    wlink = WifiLink("127.0.0.1", port, timeout=3.0)
    try:
        assert wlink.probe_bl(2.0) == "hb"
        msg_w, _ = wifi_transfer(wlink, "bl", "download", 0, test_fw)
        assert bytes(wifi_got[:len(test_fw)]) == test_fw
        print("[PASS] WiFi TCP Xmodem-1K 环回: %s" % msg_w)
    finally:
        wlink.close()
        t_wifi.join(timeout=2.0)

    print("[PASS] 全部协议层环回自测通过！")
    return True


# =============================================================================
#  7. 桌面图形界面（原生风格工程工具，无冗余状态机）
# =============================================================================
FONT_UI = "Microsoft YaHei UI" if sys.platform == "win32" else "Segoe UI"
FONT_MONO = "Consolas"

CLR_OK = "#0B7A3B"
CLR_WARN = "#B45309"
CLR_ERR = "#C62828"
CLR_INFO = "#1D4ED8"
CLR_MUTED = "#59636E"
CLR_TEXT = "#1F2328"

DL_BLOCK_LABELS = [
    "块 0 — 内部 A 区 (最大 992 KB，暂存校验后提交)",
    "块 1 — 外部备份块 1 (最大 896 KB，看门狗默认回滚块)",
] + ["块 %d — 外部备份块 %d (最大 896 KB)" % (i, i) for i in range(2, 9)]

COPY_BLOCK_LABELS = [
    "备份块 1 → 内部 A 区 (看门狗默认回滚块)",
] + ["备份块 %d → 内部 A 区" % i for i in range(2, 9)]


class _LogCapture(io.TextIOBase):
    def __init__(self, q):
        self.q = q

    def write(self, s):
        if not s:
            return 0
        if s.startswith("\r") and "\n" not in s:
            return len(s)
        self.q.put(("log", s))
        return len(s)

    def flush(self):
        pass


class OtaWorkbenchApp:
    _CH_ORDER = ("serial", "wifi", "can")

    def __init__(self, root):
        self.root = root
        self.q = queue.Queue()
        self._busy = False
        self._stop_ev = threading.Event()
        self._job_t0 = 0.0
        self._job_is_transfer = False

        # 通道与任务状态
        self.op = tk.StringVar(value="download")
        self.dl_block_idx = 0
        self.copy_block_idx = 0  # 对应备份块 1..8 的 0..7 下标
        self.block_var = tk.StringVar(value=DL_BLOCK_LABELS[0])

        self.port_display = tk.StringVar(value="")
        self._port_map = {}  # display_label -> COMx
        self.serial_auto_reset = tk.BooleanVar(value=True)

        self.wifi_ip_var = tk.StringVar(value="")
        self.wifi_hint_var = tk.StringVar(value="留空将自动检索 %s 与热点网段" % WIFI_MDNS_HOST)

        self.can_ch = tk.IntVar(value=0)
        self.can_auto_reset = tk.BooleanVar(value=False)

        self.fw_path = ""
        self.fw_bytes = b""
        self.fw_info = None
        self.fw_quick_var = tk.StringVar(value="")
        self._quick_bins = {}

        self.auto_scroll = tk.BooleanVar(value=True)
        self._last_result = "就绪"
        self._interactive_widgets = []

        self._configure_styles()
        self._build_ui()
        self._refresh_ports()
        self._scan_quick_bins()
        self._sync_ui()

        self._log_line("[INFO] 协议已加载: %s\n" % PROTO.summary())
        if PROTO.header_path:
            self._log_line("[INFO] 协议头文件: %s\n" % PROTO.header_path)

        self.root.bind("<Control-l>", lambda _e: self._clear_log())
        self.root.bind("<F5>", lambda _e: self._refresh_all() if not self._busy else None)
        self.root.after(50, self._pump)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------------- 样式与布局 ----------------
    def _configure_styles(self):
        st = ttk.Style(self.root)
        for name in ("vista", "winnative", "clam"):
            if name in st.theme_names():
                try:
                    st.theme_use(name)
                    break
                except tk.TclError:
                    pass
        st.configure(".", font=(FONT_UI, 9))
        st.configure("TLabelframe.Label", font=(FONT_UI, 9, "bold"), foreground=CLR_TEXT)
        st.configure("TNotebook.Tab", padding=(12, 4))
        st.configure("Action.TButton", font=(FONT_UI, 9, "bold"), padding=(10, 6))
        st.configure("Tool.TButton", padding=(8, 3))
        st.configure("Muted.TLabel", foreground=CLR_MUTED, font=(FONT_UI, 8))
        st.configure("MonoMuted.TLabel", foreground=CLR_MUTED, font=(FONT_MONO, 8))
        st.configure("Status.TLabel", font=(FONT_UI, 8), padding=(6, 3))

    def _build_ui(self):
        r = self.root
        r.title("STM32F407 OTA 工具")
        r.geometry("1000x600")
        r.minsize(880, 560)

        r.grid_rowconfigure(0, weight=1)
        r.grid_columnconfigure(0, weight=1)

        paned = ttk.PanedWindow(r, orient="horizontal")
        paned.grid(row=0, column=0, sticky="nsew", padx=8, pady=(8, 4))

        left = ttk.Frame(paned, padding=(0, 0, 6, 0))
        right = ttk.Frame(paned, padding=(4, 0, 0, 0))
        paned.add(left, weight=0)
        paned.add(right, weight=1)

        self._build_left(left)
        self._build_right(right)

        # 底部原生状态栏
        bar = ttk.Frame(r, relief="sunken", borderwidth=1)
        bar.grid(row=1, column=0, sticky="ew")
        bar.grid_columnconfigure(0, weight=1)

        self.status_bar_left = ttk.Label(bar, text="就绪", style="Status.TLabel", anchor="w")
        self.status_bar_left.grid(row=0, column=0, sticky="ew")
        ttk.Separator(bar, orient="vertical").grid(row=0, column=1, sticky="ns", pady=2)
        ttk.Label(
            bar, text=PROTO.summary(), font=(FONT_MONO, 8),
            foreground=CLR_MUTED, padding=(8, 3), anchor="e"
        ).grid(row=0, column=2, sticky="e")

    def _build_left(self, parent):
        parent.configure(width=420)

        # 1. 通信通道（Notebook 三标签页，切换不重建控件、不跳高度）
        ch_box = ttk.LabelFrame(parent, text="通信通道", padding=8)
        ch_box.pack(fill="x", pady=(0, 8))

        self.ch_nb = ttk.Notebook(ch_box)
        self.ch_nb.pack(fill="x")
        self.ch_nb.bind("<<NotebookTabChanged>>", lambda _e: self._sync_ui())

        tab_serial = ttk.Frame(self.ch_nb, padding=(8, 10, 8, 8))
        tab_wifi = ttk.Frame(self.ch_nb, padding=(8, 10, 8, 8))
        tab_can = ttk.Frame(self.ch_nb, padding=(8, 10, 8, 8))
        self.ch_nb.add(tab_serial, text="串口 USART1")
        self.ch_nb.add(tab_wifi, text="WiFi TCP")
        self.ch_nb.add(tab_can, text="CAN ISO-TP")

        # --- Tab 1: 串口 ---
        tab_serial.grid_columnconfigure(1, weight=1)
        ttk.Label(tab_serial, text="端口:").grid(row=0, column=0, sticky="w", padx=(0, 6))
        self.port_cbo = ttk.Combobox(tab_serial, textvariable=self.port_display, state="readonly")
        self.port_cbo.grid(row=0, column=1, sticky="ew")
        self.port_cbo.bind("<<ComboboxSelected>>", lambda _e: self._sync_ui())
        self.btn_ser_refresh = ttk.Button(tab_serial, text="刷新", width=6, style="Tool.TButton",
                                          command=self._refresh_ports)
        self.btn_ser_refresh.grid(row=0, column=2, padx=(6, 0))

        self.chk_ser_reset = ttk.Checkbutton(
            tab_serial, text="开始前硬件复位进入 BL 2s 窗口 (DTR+RTS)",
            variable=self.serial_auto_reset
        )
        self.chk_ser_reset.grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 8))

        ser_tools = ttk.Frame(tab_serial)
        ser_tools.grid(row=2, column=0, columnspan=3, sticky="ew")
        self.btn_ser_probe = ttk.Button(ser_tools, text="探活 (bl?)", style="Tool.TButton",
                                        command=self._probe_serial)
        self.btn_ser_probe.pack(side="left")
        self.btn_ser_reset = ttk.Button(ser_tools, text="硬件复位", style="Tool.TButton",
                                        command=self._reset_serial)
        self.btn_ser_reset.pack(side="left", padx=(6, 0))
        ttk.Label(ser_tools, text="115200 8N1", style="MonoMuted.TLabel").pack(side="right")

        # --- Tab 2: WiFi ---
        tab_wifi.grid_columnconfigure(1, weight=1)
        ttk.Label(tab_wifi, text="目标 IP:").grid(row=0, column=0, sticky="w", padx=(0, 6))
        self.ent_wifi_ip = ttk.Entry(tab_wifi, textvariable=self.wifi_ip_var, font=(FONT_MONO, 9))
        self.ent_wifi_ip.grid(row=0, column=1, sticky="ew")
        ttk.Label(tab_wifi, text=":%d" % WIFI_TCP_PORT, style="MonoMuted.TLabel").grid(row=0, column=2, padx=(4, 0))

        self.lbl_wifi_hint = ttk.Label(tab_wifi, textvariable=self.wifi_hint_var, style="Muted.TLabel")
        self.lbl_wifi_hint.grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 8))

        wifi_tools = ttk.Frame(tab_wifi)
        wifi_tools.grid(row=2, column=0, columnspan=3, sticky="ew")
        self.btn_wifi_scan = ttk.Button(wifi_tools, text="自动扫描", style="Tool.TButton",
                                        command=lambda: self._probe_wifi(force_scan=True))
        self.btn_wifi_scan.pack(side="left")
        self.btn_wifi_probe = ttk.Button(wifi_tools, text="在线探测", style="Tool.TButton",
                                         command=lambda: self._probe_wifi(force_scan=False))
        self.btn_wifi_probe.pack(side="left", padx=(6, 0))
        ttk.Label(wifi_tools, text="直接点开始可自动建链", style="Muted.TLabel").pack(side="right")

        # --- Tab 3: CAN ---
        tab_can.grid_columnconfigure(1, weight=1)
        can_r0 = ttk.Frame(tab_can)
        can_r0.grid(row=0, column=0, columnspan=3, sticky="ew")
        ttk.Label(can_r0, text="通道:").pack(side="left", padx=(0, 6))
        self.rb_can0 = ttk.Radiobutton(can_r0, text="ch0", variable=self.can_ch, value=0)
        self.rb_can0.pack(side="left")
        self.rb_can1 = ttk.Radiobutton(can_r0, text="ch1", variable=self.can_ch, value=1)
        self.rb_can1.pack(side="left", padx=(8, 0))
        ttk.Label(
            can_r0,
            text="%dK · 0x%03X/0x%03X (%s)" % (
                PROTO.CAN_BAUD // 1000, PROTO.CAN_RX_ID, PROTO.CAN_TX_ID,
                "扩展" if PROTO.CAN_IDE_EXT else "标准"
            ),
            style="MonoMuted.TLabel"
        ).pack(side="right")

        can_r1 = ttk.Frame(tab_can)
        can_r1.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(8, 8))
        self.chk_can_reset = ttk.Checkbutton(
            can_r1, text="串口复位:", variable=self.can_auto_reset, command=self._sync_ui
        )
        self.chk_can_reset.pack(side="left")
        self.can_port_cbo = ttk.Combobox(can_r1, textvariable=self.port_display, state="readonly", width=24)
        self.can_port_cbo.pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.can_port_cbo.bind("<<ComboboxSelected>>", lambda _e: self._sync_ui())
        self.btn_can_refresh = ttk.Button(can_r1, text="刷新", width=5, style="Tool.TButton",
                                          command=self._refresh_ports)
        self.btn_can_refresh.pack(side="left", padx=(4, 0))

        can_tools = ttk.Frame(tab_can)
        can_tools.grid(row=2, column=0, columnspan=3, sticky="ew")
        self.btn_can_hw = ttk.Button(can_tools, text="驱动自检", style="Tool.TButton",
                                     command=self._probe_can_hw)
        self.btn_can_hw.pack(side="left")
        self.btn_can_ident = ttk.Button(can_tools, text="只读探测", style="Tool.TButton",
                                        command=self._probe_can_ident)
        self.btn_can_ident.pack(side="left", padx=(6, 0))
        self.btn_can_ping = ttk.Button(can_tools, text="PING 进 BL", style="Tool.TButton",
                                       command=self._probe_can_ping)
        self.btn_can_ping.pack(side="left", padx=(6, 0))

        # 2. 任务设置（模式 + 分区 + 固件）
        task_box = ttk.LabelFrame(parent, text="任务设置", padding=10)
        task_box.pack(fill="x", pady=(0, 8))
        task_box.grid_columnconfigure(1, weight=1)

        ttk.Label(task_box, text="操作:").grid(row=0, column=0, sticky="w", padx=(0, 6))
        op_frame = ttk.Frame(task_box)
        op_frame.grid(row=0, column=1, columnspan=2, sticky="ew")
        self.rb_op_dl = ttk.Radiobutton(op_frame, text="下载固件 (.bin)", variable=self.op,
                                        value="download", command=self._on_op_change)
        self.rb_op_dl.pack(side="left")
        self.rb_op_cp = ttk.Radiobutton(op_frame, text="从外部备份块恢复到 A 区", variable=self.op,
                                        value="copy", command=self._on_op_change)
        self.rb_op_cp.pack(side="left", padx=(14, 0))

        self.lbl_blk_title = ttk.Label(task_box, text="目标:")
        self.lbl_blk_title.grid(row=1, column=0, sticky="w", padx=(0, 6), pady=(8, 0))
        self.blk_cbo = ttk.Combobox(task_box, textvariable=self.block_var, state="readonly",
                                    values=DL_BLOCK_LABELS)
        self.blk_cbo.grid(row=1, column=1, columnspan=2, sticky="ew", pady=(8, 0))
        self.blk_cbo.bind("<<ComboboxSelected>>", self._on_block_pick)

        ttk.Separator(task_box, orient="horizontal").grid(row=2, column=0, columnspan=3, sticky="ew", pady=10)

        ttk.Label(task_box, text="固件:").grid(row=3, column=0, sticky="w", padx=(0, 6))
        self.fw_cbo = ttk.Combobox(task_box, textvariable=self.fw_quick_var, state="readonly")
        self.fw_cbo.grid(row=3, column=1, sticky="ew")
        self.fw_cbo.bind("<<ComboboxSelected>>", self._on_quick_bin_pick)
        fw_btns = ttk.Frame(task_box)
        fw_btns.grid(row=3, column=2, padx=(6, 0))
        self.btn_fw_browse = ttk.Button(fw_btns, text="浏览...", width=7, style="Tool.TButton",
                                        command=self._pick_fw_dialog)
        self.btn_fw_browse.pack(side="left")
        self.btn_fw_refresh = ttk.Button(fw_btns, text="刷新", width=5, style="Tool.TButton",
                                         command=self._scan_quick_bins)
        self.btn_fw_refresh.pack(side="left", padx=(4, 0))

        meta_box = tk.Frame(task_box, bg="#F6F8FA", highlightbackground="#D0D7DE", highlightthickness=1)
        meta_box.grid(row=4, column=0, columnspan=3, sticky="ew", pady=(8, 0))
        self.fw_meta_l1 = tk.Label(meta_box, text="未选择固件", font=(FONT_MONO, 8),
                                   bg="#F6F8FA", fg=CLR_MUTED, anchor="w")
        self.fw_meta_l1.pack(fill="x", padx=8, pady=(5, 1))
        self.fw_meta_l2 = tk.Label(meta_box, text=" ", font=(FONT_MONO, 8),
                                   bg="#F6F8FA", fg=CLR_MUTED, anchor="w")
        self.fw_meta_l2.pack(fill="x", padx=8, pady=(1, 5))

        # 3. 执行与进度
        run_box = ttk.LabelFrame(parent, text="执行", padding=10)
        run_box.pack(fill="x")

        btn_row = ttk.Frame(run_box)
        btn_row.pack(fill="x")
        self.btn_start = ttk.Button(btn_row, text="开始下载", style="Action.TButton", command=self._start)
        self.btn_start.pack(side="left", fill="x", expand=True)
        self.btn_stop = ttk.Button(btn_row, text="停止", width=9, style="Action.TButton",
                                   command=self._cancel, state="disabled")
        self.btn_stop.pack(side="right", padx=(8, 0))

        self.prog = ttk.Progressbar(run_box, orient="horizontal", mode="determinate", maximum=100.0)
        self.prog.pack(fill="x", pady=(10, 6))

        st_row = ttk.Frame(run_box)
        st_row.pack(fill="x")
        self.lbl_ready = tk.Label(st_row, text="就绪", font=(FONT_UI, 9), fg=CLR_MUTED, anchor="w")
        self.lbl_ready.pack(side="left", fill="x", expand=True)
        self.lbl_metric = ttk.Label(st_row, text="", style="MonoMuted.TLabel", anchor="e")
        self.lbl_metric.pack(side="right")

        self._interactive_widgets = [
            self.port_cbo, self.btn_ser_refresh, self.chk_ser_reset,
            self.btn_ser_probe, self.btn_ser_reset,
            self.ent_wifi_ip, self.btn_wifi_scan, self.btn_wifi_probe,
            self.rb_can0, self.rb_can1, self.chk_can_reset,
            self.can_port_cbo, self.btn_can_refresh,
            self.btn_can_hw, self.btn_can_ident, self.btn_can_ping,
            self.rb_op_dl, self.rb_op_cp, self.blk_cbo,
            self.fw_cbo, self.btn_fw_browse, self.btn_fw_refresh,
        ]

    def _build_right(self, parent):
        box = ttk.LabelFrame(parent, text="运行日志与板端输出", padding=6)
        box.pack(fill="both", expand=True)
        box.grid_rowconfigure(1, weight=1)
        box.grid_columnconfigure(0, weight=1)

        bar = ttk.Frame(box)
        bar.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        ttk.Checkbutton(bar, text="自动滚动", variable=self.auto_scroll).pack(side="left")
        ttk.Button(bar, text="清空", width=6, style="Tool.TButton", command=self._clear_log).pack(side="right")
        ttk.Button(bar, text="复制", width=6, style="Tool.TButton", command=self._copy_log).pack(side="right", padx=(0, 4))
        ttk.Button(bar, text="保存...", width=7, style="Tool.TButton", command=self._save_log).pack(side="right", padx=(0, 4))

        wrap = tk.Frame(box, bg="#FFFFFF", highlightbackground="#C8CDD3", highlightthickness=1)
        wrap.grid(row=1, column=0, sticky="nsew")
        wrap.grid_rowconfigure(0, weight=1)
        wrap.grid_columnconfigure(0, weight=1)

        self.log = tk.Text(
            wrap, font=(FONT_MONO, 9), bg="#FFFFFF", fg=CLR_TEXT, bd=0,
            padx=8, pady=6, highlightthickness=0, wrap="word", state="disabled",
            selectbackground="#D0E3FF", selectforeground="#000000"
        )
        sb = ttk.Scrollbar(wrap, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")

        self.log.tag_configure("ok", foreground=CLR_OK)
        self.log.tag_configure("err", foreground=CLR_ERR)
        self.log.tag_configure("warn", foreground=CLR_WARN)
        self.log.tag_configure("info", foreground=CLR_INFO)
        self.log.tag_configure("dim", foreground=CLR_MUTED)

    # ---------------- 状态辅助 ----------------
    def _current_channel(self) -> str:
        try:
            idx = self.ch_nb.index(self.ch_nb.select())
        except tk.TclError:
            idx = 0
        return self._CH_ORDER[idx] if 0 <= idx < len(self._CH_ORDER) else "serial"

    def _current_block(self) -> int:
        if self.op.get() == "copy":
            return self.copy_block_idx + 1
        return self.dl_block_idx

    def _selected_port(self) -> str:
        disp = self.port_display.get().strip()
        if disp in self._port_map:
            return self._port_map[disp]
        m = re.match(r"^(COM\d+)", disp, re.I)
        return m.group(1).upper() if m else ""

    def _refresh_all(self):
        self._refresh_ports()
        self._scan_quick_bins()

    def _refresh_ports(self):
        items = list_serial_ports()
        cur_dev = self._selected_port()
        self._port_map = {}
        first_non_bt = ""
        for dev, lbl, is_bt in items:
            self._port_map[lbl] = dev
            if not is_bt and not first_non_bt:
                first_non_bt = lbl

        vals = list(self._port_map.keys())
        self.port_cbo.configure(values=vals)
        self.can_port_cbo.configure(values=vals)

        matched = next((lbl for lbl, dev in self._port_map.items() if dev == cur_dev), None)
        if matched:
            self.port_display.set(matched)
        elif first_non_bt:
            self.port_display.set(first_non_bt)
        elif vals:
            self.port_display.set(vals[0])
        else:
            self.port_display.set("")
        self._sync_ui()

    def _scan_quick_bins(self):
        prev_path = self.fw_path
        self._quick_bins = {}
        bins = sorted(glob.glob(os.path.join(HERE, "*.bin")))
        bins.sort(key=lambda p: (
            0 if os.path.basename(p) == "app模板.bin" else
            1 if "foc" in os.path.basename(p).lower() else 2,
            os.path.basename(p)
        ))
        for p in bins:
            name = "%s (%.1f KB)" % (os.path.basename(p), os.path.getsize(p) / 1024.0)
            self._quick_bins[name] = p
        self.fw_cbo.configure(values=list(self._quick_bins.keys()))

        if prev_path and os.path.isfile(prev_path):
            self._load_fw_file(prev_path)
            matched = next((k for k, v in self._quick_bins.items() if os.path.abspath(v) == os.path.abspath(prev_path)), None)
            if matched:
                self.fw_quick_var.set(matched)
        elif self._quick_bins:
            first_key = next(iter(self._quick_bins))
            self.fw_quick_var.set(first_key)
            self._load_fw_file(self._quick_bins[first_key])

    def _on_quick_bin_pick(self, _e=None):
        k = self.fw_quick_var.get()
        if k in self._quick_bins:
            self._load_fw_file(self._quick_bins[k])

    def _pick_fw_dialog(self):
        p = filedialog.askopenfilename(
            title="选择 STM32F407 .bin 固件",
            initialdir=HERE,
            filetypes=[("BIN 固件", "*.bin"), ("全部文件", "*.*")],
        )
        if p:
            self._load_fw_file(p)
            self.fw_quick_var.set(os.path.basename(p))

    def _load_fw_file(self, path):
        try:
            with open(path, "rb") as fp:
                data = fp.read()
        except OSError as e:
            self._set_status_bar("读取固件失败: %s" % e)
            return
        if not data:
            self._set_status_bar("固件文件为空")
            return
        self.fw_path = path
        self.fw_bytes = data
        self.fw_info = inspect_firmware(data)
        self._sync_ui()

    def _on_op_change(self):
        if self.op.get() == "copy":
            self.lbl_blk_title.configure(text="源块:")
            self.blk_cbo.configure(values=COPY_BLOCK_LABELS)
            self.block_var.set(COPY_BLOCK_LABELS[self.copy_block_idx])
        else:
            self.lbl_blk_title.configure(text="目标:")
            self.blk_cbo.configure(values=DL_BLOCK_LABELS)
            self.block_var.set(DL_BLOCK_LABELS[self.dl_block_idx])
        self._sync_ui()

    def _on_block_pick(self, _e=None):
        idx = self.blk_cbo.current()
        if idx < 0:
            return
        if self.op.get() == "copy":
            self.copy_block_idx = idx
        else:
            self.dl_block_idx = idx
        self._sync_ui()

    def _can_start(self):
        if self._busy:
            return False, "任务执行中..."
        ch = self._current_channel()
        op = self.op.get()
        blk = self._current_block()

        if ch == "serial" and not self._selected_port():
            return False, "请先选择串口"
        if ch == "can" and self.can_auto_reset.get() and not self._selected_port():
            return False, "已勾选串口复位，请先选择串口（或取消勾选）"

        if op == "copy":
            if not (1 <= blk <= 8):
                return False, "恢复源块号须为 1~8"
        else:
            if not self.fw_bytes:
                return False, "请先选择 .bin 固件"
            limit = APP_MAX_SIZE if blk == 0 else BACKUP_MAX_SIZE
            if len(self.fw_bytes) > limit:
                return False, "固件超出容量上限 (%d KB)" % (limit // 1024)
            if self.fw_info and not self.fw_info["vec_ok"]:
                return False, "固件向量表异常，已阻止下载"
        return True, ""

    def _sync_ui(self):
        op = self.op.get()
        blk = self._current_block()

        # 统一控制忙碌/空闲时的控件状态
        if self._busy:
            for w in self._interactive_widgets:
                w.configure(state="disabled")
            for idx in range(3):
                if idx != self.ch_nb.index(self.ch_nb.select()):
                    self.ch_nb.tab(idx, state="disabled")
        else:
            for idx in range(3):
                self.ch_nb.tab(idx, state="normal")
            for w in self._interactive_widgets:
                if isinstance(w, ttk.Combobox):
                    w.configure(state="readonly")
                else:
                    w.configure(state="normal")
            # 按上下文精确灰置无关控件
            if not self.can_auto_reset.get():
                self.can_port_cbo.configure(state="disabled")
                self.btn_can_refresh.configure(state="disabled")
            if op == "copy":
                self.fw_cbo.configure(state="disabled")
                self.btn_fw_browse.configure(state="disabled")
                self.btn_fw_refresh.configure(state="disabled")

        # 固件元数据区
        if op == "copy":
            self.fw_meta_l1.configure(text="恢复模式：直接搬运板端 W25Q128 备份块至 A 区", fg=CLR_MUTED)
            self.fw_meta_l2.configure(text="无需选择本地固件；板端将先校验源块 CRC32", fg=CLR_MUTED)
        elif self.fw_info:
            inf = self.fw_info
            self.fw_meta_l1.configure(
                text="大小: %.2f KB (%d B)   CRC32: 0x%08X" % (inf["size"] / 1024.0, inf["size"], inf["crc"]),
                fg=CLR_TEXT,
            )
            self.fw_meta_l2.configure(
                text=inf["vec_msg"],
                fg=CLR_OK if inf["vec_ok"] else CLR_ERR,
            )
        else:
            self.fw_meta_l1.configure(text="未选择固件", fg=CLR_MUTED)
            self.fw_meta_l2.configure(text="请从下拉列表选择或点击「浏览...」加载 .bin", fg=CLR_MUTED)

        # 主按钮文案
        if op == "copy":
            self.btn_start.configure(text="开始恢复 (备份块 %d → A 区)" % blk)
        elif blk == 0:
            self.btn_start.configure(text="开始下载 (写入 A 区)")
        else:
            self.btn_start.configure(text="开始下载 (存入备份块 %d)" % blk)

        ok, why = self._can_start()
        self.btn_start.configure(state="normal" if ok else "disabled")
        self.btn_stop.configure(state="normal" if self._busy else "disabled")
        if not self._busy:
            if ok:
                self.lbl_ready.configure(text="就绪", fg=CLR_MUTED)
            else:
                self.lbl_ready.configure(text=why, fg=CLR_WARN)

    # ---------------- 诊断辅助操作 ----------------
    def _probe_serial(self):
        port = self._selected_port()
        if not port:
            self._set_status_bar("请先选择串口")
            return

        def job():
            print("[INFO] 串口 %s 发送只读探活 \"%s\" ..." % (port, PROTO.IDENT_TEXT))
            kind, ver, raw = serial_probe_identity(port)
            if kind:
                print("[OK] 板端应答: %s %04X" % (kind, ver))
                return "串口 %s 在线: %s %04X" % (port, kind, ver)
            if raw:
                print(raw.decode("utf-8", errors="replace"))
            raise RuntimeError("未收到 bl? 应答（请检查上电、串口号或固件版本）")

        self._run_bg(job, "串口探活 (%s)" % port, is_transfer=False)

    def _reset_serial(self):
        port = self._selected_port()
        if not port:
            self._set_status_bar("请先选择串口")
            return
        self._run_bg(
            lambda: serial_reset_and_listen(port, self._stop_ev),
            "串口硬件复位 (%s)" % port,
            is_transfer=False,
        )

    def _probe_wifi(self, force_scan: bool = False):
        ip_in = self.wifi_ip_var.get().strip()

        def job():
            ip, tag = wifi_probe_once(ip_in, force_scan=force_scan, stop_event=self._stop_ev)
            self.q.put(("wifi_info", ip, "已发现 %s:%d (%s)" % (ip, WIFI_TCP_PORT, tag)))
            return "WiFi 在线: %s:%d (%s)" % (ip, WIFI_TCP_PORT, tag)

        label = "WiFi 自动扫描" if (force_scan or not ip_in) else ("WiFi 探测 (%s)" % ip_in)
        self._run_bg(job, label, is_transfer=False)

    def _probe_can_hw(self):
        self._run_bg(probe_usbcan, "USB-CAN 驱动自检", is_transfer=False)

    def _probe_can_ident(self):
        ch = self.can_ch.get()

        def job():
            print("[INFO] CAN ch%d 发送只读探测 IDENT (0x%02X) ..." % (ch, PROTO.CMD_IDENT))
            link = CanOtaLink(channel=ch)
            try:
                role, ver = can_probe_ident(link.isotp, timeout=2.0, stop_event=self._stop_ev)
                if role is None:
                    raise RuntimeError("2s 内无 IDENT 回复（板端可能未在 BL，或 APP 未开启 APP_USE_CAN=1）")
                hint = "，可直接 CAN 触发升级" if role == "APP" else "，位于 BootLoader"
                print("[OK] CAN IDENT 应答: %s %04X%s" % (role, ver, hint))
                return "CAN ch%d 在线: %s %04X" % (ch, role, ver)
            finally:
                link.close()

        self._run_bg(job, "CAN 只读探测 (ch%d)" % ch, is_transfer=False)

    def _probe_can_ping(self):
        ch = self.can_ch.get()
        rst_port = self._selected_port() if self.can_auto_reset.get() else ""

        def job():
            link = CanOtaLink(channel=ch)
            try:
                if rst_port:
                    print("[INFO] 通过串口 %s 复位后立刻发起 CAN PING ..." % rst_port)
                    ser = open_serial_no_reset(rst_port, timeout=0.05)
                    try:
                        ser_pulse_reset(ser)
                    finally:
                        ser.close()
                ver = can_ping_bl(link.isotp, timeout=8.0, stop_event=self._stop_ev)
                return "CAN ch%d 已进入 BL 0x%04X" % (ch, ver)
            finally:
                link.close()

        self._run_bg(job, "CAN PING 进 BL (ch%d)" % ch, is_transfer=False)

    # ---------------- 主任务执行 ----------------
    def _start(self):
        ok, why = self._can_start()
        if not ok:
            self._set_status_bar(why)
            return

        ch = self._current_channel()
        op = self.op.get()
        blk = self._current_block()
        fw = self.fw_bytes
        op_cn = "恢复" if op == "copy" else "下载"

        if ch == "serial":
            port = self._selected_port()
            rst = self.serial_auto_reset.get()
            job = lambda: serial_run_ota(
                port, op, blk, fw, auto_reset=rst,
                on_progress=self._on_progress, stop_event=self._stop_ev
            )
            title = "串口%s (%s · 块 %d)" % (op_cn, port, blk)
        elif ch == "wifi":
            ip_in = self.wifi_ip_var.get().strip()
            job = lambda: wifi_run_ota(
                ip_in, op, blk, fw,
                on_ip=lambda ip: self.q.put(("wifi_info", ip, "目标 %s:%d" % (ip, WIFI_TCP_PORT))),
                on_progress=self._on_progress, stop_event=self._stop_ev
            )
            title = "WiFi %s (%s · 块 %d)" % (op_cn, ip_in or "自动扫描", blk)
        else:
            can_ch = self.can_ch.get()
            rst_port = self._selected_port() if self.can_auto_reset.get() else ""
            job = lambda: can_run_ota(
                can_ch, PROTO.CAN_BAUD, op, blk, fw,
                reset_serial_port=rst_port, on_progress=self._on_progress, stop_event=self._stop_ev
            )
            title = "CAN %s (ch%d · 块 %d)" % (op_cn, can_ch, blk)

        self._run_bg(job, title, is_transfer=True)

    def _cancel(self):
        if self._busy:
            self._stop_ev.set()
            self.lbl_ready.configure(text="正在停止...", fg=CLR_WARN)
            self._set_status_bar("正在停止当前任务...")

    def _run_bg(self, job, title, is_transfer=False):
        if self._busy:
            return
        self._busy = True
        self._stop_ev.clear()
        self._job_t0 = time.time()
        self._job_is_transfer = is_transfer

        ts = time.strftime("%H:%M:%S")
        self._log_line("\n---- [%s] %s ----\n" % (ts, title), force_tag="dim")

        self.lbl_ready.configure(text="%s..." % title, fg=CLR_INFO)
        self.lbl_metric.configure(text="")
        self._set_status_bar("%s..." % title)

        if is_transfer:
            self.prog.stop()
            self.prog.configure(mode="determinate", value=0.0)
        else:
            self.prog.configure(mode="indeterminate", value=0.0)
            self.prog.start(12)

        self._sync_ui()

        def worker():
            cap = _LogCapture(self.q)
            ok, msg = False, ""
            try:
                with contextlib.redirect_stdout(cap), contextlib.redirect_stderr(cap):
                    msg = job() or "完成"
                ok = True
            except InterruptedError as e:
                msg = str(e)
            except Exception as e:
                msg = str(e) or type(e).__name__
                if not isinstance(e, RuntimeError):
                    traceback.print_exc()
            finally:
                sys.stdout.flush()
                sys.stderr.flush()
            self.q.put(("done", ok, msg))

        threading.Thread(target=worker, daemon=True).start()

    def _on_progress(self, cur, total, kbps):
        pct = 100.0 * cur / max(1, total)
        metric = "%d/%d  %.1f%%  %.1f KB/s" % (cur, total, pct, kbps)
        self.q.put(("progress", pct, metric))

    def _set_status_bar(self, text):
        line = (text or "").splitlines()[0].strip()
        self.status_bar_left.configure(text=line)

    def _pump(self):
        try:
            while True:
                item = self.q.get_nowait()
                kind = item[0]
                if kind == "log":
                    self._log_line(item[1])
                elif kind == "progress":
                    self.prog.configure(value=max(0.0, min(100.0, item[1])))
                    self.lbl_metric.configure(text=item[2])
                elif kind == "wifi_info":
                    ip, hint = item[1], item[2]
                    if ip:
                        self.wifi_ip_var.set(ip)
                    if hint:
                        self.wifi_hint_var.set(hint)
                elif kind == "done":
                    ok, msg = item[1], item[2]
                    self._busy = False
                    dt = time.time() - self._job_t0
                    self.prog.stop()
                    self.prog.configure(mode="determinate", value=100.0 if (ok and self._job_is_transfer) else 0.0)
                    self.lbl_metric.configure(text="%.1fs" % dt)
                    prefix = "完成: " if ok else "失败: "
                    self._set_status_bar(prefix + msg)
                    self._log_line(("\n[OK] %s\n" if ok else "\n[ERR] %s\n") % msg)
                    self._sync_ui()
                    if ok:
                        self.lbl_ready.configure(text="上次操作完成 (%.1fs)" % dt, fg=CLR_OK)
                    else:
                        self.lbl_ready.configure(text="上次操作失败（详见日志）", fg=CLR_ERR)
        except queue.Empty:
            pass
        self.root.after(50, self._pump)

    def _log_line(self, s, force_tag=None):
        s = s.replace("\r\n", "\n")
        self.log.configure(state="normal")
        for part in s.splitlines(True):
            tag = force_tag
            if tag is None:
                if "[ERR]" in part or "FAILED" in part or "mismatch" in part:
                    tag = "err"
                elif "[OK]" in part or "CRC32 OK" in part or "apply OK" in part or "PASS" in part:
                    tag = "ok"
                elif "[WARN]" in part or "[!]" in part:
                    tag = "warn"
                elif "[INFO]" in part or "[BL]" in part or "[APP]" in part or "[FOC]" in part:
                    tag = "info"
            self.log.insert("end", part, tag)
        if self.auto_scroll.get():
            self.log.see("end")
        self.log.configure(state="disabled")

    def _clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _copy_log(self):
        txt = self.log.get("1.0", "end-1c")
        self.root.clipboard_clear()
        self.root.clipboard_append(txt)
        self._set_status_bar("已复制日志到剪贴板")

    def _save_log(self):
        p = filedialog.asksaveasfilename(
            title="保存运行日志",
            initialdir=HERE,
            initialfile="ota_log_%s.txt" % time.strftime("%Y%m%d_%H%M%S"),
            defaultextension=".txt",
            filetypes=[("文本文件", "*.txt"), ("全部文件", "*.*")],
        )
        if not p:
            return
        try:
            with open(p, "w", encoding="utf-8") as fp:
                fp.write(self.log.get("1.0", "end-1c"))
            self._set_status_bar("日志已保存: %s" % os.path.basename(p))
        except OSError as e:
            self._set_status_bar("保存日志失败: %s" % e)

    def _on_close(self):
        self._stop_ev.set()
        self.root.destroy()


# =============================================================================
#  8. 入口（默认启动 GUI；传 --cli 走命令行模式）
# =============================================================================
def run_cli(args) -> int:
    if args.self_test:
        return 0 if run_protocol_self_test() else 1

    if args.probe:
        if args.channel == "serial":
            port = args.port or (list_serial_ports()[0][0] if list_serial_ports() else "")
            kind, ver, _ = serial_probe_identity(port)
            print("Serial %s probe -> %s %s" % (port, kind, ("%04X" % ver) if ver is not None else ""))
            return 0 if kind else 1
        if args.channel == "can":
            print(probe_usbcan(args.dll))
            return 0
        if args.channel == "wifi":
            ip = args.host or wifi_find_board(WIFI_TCP_PORT, verbose=True)
            print("WiFi probe -> %s" % (ip or "NOT FOUND"))
            return 0 if ip else 1

    op = "copy" if args.copy is not None else "download"
    blk = args.copy if op == "copy" else args.block
    fw = b""
    if op == "download":
        if not args.fw or not os.path.isfile(args.fw):
            print("[ERR] 请用 -f 指定存在的 .bin 固件")
            return 1
        with open(args.fw, "rb") as fp:
            fw = fp.read()
        inf = inspect_firmware(fw)
        print("[INFO] 固件: %s (%d B, CRC32=0x%08X, %s)" % (args.fw, inf["size"], inf["crc"], inf["vec_msg"]))

    def cli_prog(cur, total, kbps):
        sys.stdout.write("\r[%3d%%] %d/%d  %.1f KB/s   " % (int(100 * cur / max(1, total)), cur, total, kbps))
        sys.stdout.flush()

    if args.channel == "serial":
        msg = serial_run_ota(args.port, op, blk, fw, auto_reset=args.reset, on_progress=cli_prog)
    elif args.channel == "wifi":
        msg = wifi_run_ota(args.host, op, blk, fw, on_progress=cli_prog)
    else:
        msg = can_run_ota(
            args.can_ch, PROTO.CAN_BAUD, op, blk, fw,
            reset_serial_port=(args.port or "") if args.reset else "",
            on_progress=cli_prog,
        )
    print("\n[OK] %s" % msg)
    return 0


def _enable_dpi_awareness():
    if sys.platform != "win32":
        return
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def main():
    if "--cli" in sys.argv:
        ap = argparse.ArgumentParser(description="STM32F407 三通道 OTA 工具 (CLI 模式)")
        ap.add_argument("--cli", action="store_true", help="命令行模式")
        ap.add_argument("-c", "--channel", choices=("serial", "wifi", "can"), default="serial")
        ap.add_argument("-p", "--port", default="", help="串口号 (如 COM13)")
        ap.add_argument("--host", default="", help="WiFi 板子 IP")
        ap.add_argument("--can-ch", type=int, default=0, help="USB-CAN 通道 (0/1)")
        ap.add_argument("--dll", default=None, help="usbcan_x64.dll 路径")
        ap.add_argument("-f", "--fw", default="", help=".bin 固件路径")
        ap.add_argument("-b", "--block", type=int, default=0, help="目标块 0~8")
        ap.add_argument("--copy", type=int, default=None, help="拷贝外部备份块 1~8 -> A 区")
        ap.add_argument("--reset", action="store_true", help="传输前先串口复位")
        ap.add_argument("--probe", action="store_true", help="只做通道探测/自检")
        ap.add_argument("--self-test", action="store_true", help="运行三通道协议层本地环回自测")
        args = ap.parse_args()
        try:
            return run_cli(args)
        except Exception as e:
            print("\n[ERR] %s" % e)
            return 1

    _enable_dpi_awareness()
    root = tk.Tk()
    OtaWorkbenchApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
