# -*- coding: utf-8 -*-
r"""
FOC 调试台 —— 一个文件、一条链路：PC -> CAN -> F103 -> RS485 -> F407

=============================================================================
怎么跑
=============================================================================
    双击同目录的 启动调试.bat
    或:  <32位 python> foc_debug.py            (真实硬件)
         <32位 python> foc_debug.py --sim      (没有硬件, 只验界面)

浏览器会自己打开 http://127.0.0.1:8770/

=============================================================================
为什么是"一个脚本 + 本地网页"，而不是 tkinter 窗口
=============================================================================
CANalyst-II 只能通过 ControlCAN.dll 访问，而它是 **x86 的**，
64 位解释器加载会直接 WinError 193。所以这个脚本必须跑在 32 位 Python 上
（本机: CAN\_tools\py32\python.exe）。那个发行版**没有 tkinter**
（嵌入式版不带 tcl/tk），装不回来。

于是界面走浏览器：Python 只用标准库起一个本地 HTTP 服务，页面代码内嵌在
本文件里（不依赖 CDN、不依赖第二个 .html 文件）。仍然是"一个脚本"，
断了网也能用，界面还能缩放、能截图、能多开标签页。

=============================================================================
数据通路
=============================================================================
    浏览器 <--HTTP/SSE--> 本脚本 <--ControlCAN.dll--> CANalyst-II
                                                        |
                                                   500k 扩展帧
                                                        |
                                      F103 网关 (0x180/0x181/0x182)
                                                        |
                                                  RS485 115200 8N1
                                                        |
                                      F407 FOC 双电机从站 (地址 1)

    ★ PC 侧只做两件事：把 0x181 请求发出去、把 0x182 的 ISO-TP 帧拼起来。
      不做任何"猜"—— 网关是什么状态，就显示什么状态。

=============================================================================
轮询策略（数字都是从网关固件约束倒推的，不是随手调的）
=============================================================================
  1) 一次只飞一个事务：RTU 半双工，网关内部也只允许一个在飞，多发只会 BUSY。
  2) 单次最多读 16 个寄存器：应答 32 字节数据 = 36 字节包 = 1 首帧 + 5 连续帧。
     再往上没有硬限制，只是"一次读得越多，单笔事务越久"，波形刷新反而变粗。
  3) 快通道只读 0x1010 x16（A+B 全遥测）—— 波形要的就是这一段。
  4) 公共量(0x1000)/保持寄存器(0x0000) 每 20 拍插一次：它们几秒才变一次，
     塞进快循环只会把刷新率砍半。

=============================================================================
掉线诊断：这条链路上有三个会"物理消失"的东西，必须分开显示
=============================================================================
    1) CANalyst-II 被拔  -> VCI 收发失败。本脚本自己重开设备（拔了再插不用
                            重启），面板显示"适配器掉线"。
    2) F103 掉电/没插 CAN/没 ACK -> 0x180 状态帧停发。
       ★ 判据必须是"0x180 的新鲜度"，不能是"曾经收到过一帧"：
         后者在拔掉 F103 之后永远为真，会把故障全赖到 F407 头上。
    3) F407 掉电/485 线松 -> 网关照常回 0x182，但 status=485_TIMEOUT。

    这三种的现场处理方式完全不同（查 USB / 查 CAN 线 / 查 A B 与共地），
    笼统显示"离线"等于让人瞎猜。

=============================================================================
命令（界面上是按钮，也可以直接打字）
=============================================================================
    R A 3         A 轴 3 rad/s（负值 = 反转）
    S A / S       停 A / 全停（撤压，不锁定）
    P A 1.57      A 轴位置模式到 1.57 rad（必须先在停止态）
    Y A B         A 跟随 B（同步）；Y OFF 退出
    W 0x10 1      直接写保持寄存器（调试用）
    ?

    ★ 写命令走队列，且**会过期**（3 秒）。链路断了以后攒下的旧目标
      在恢复瞬间一起涌出去，对电机不是"补做动作"，而是拿过时目标连抽几下。
"""

import argparse
import ctypes
import ctypes.wintypes as wt
import json
import os
import queue
import socket
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# =============================================================================
#  协议常量 —— 与 F103 网关 User/gw/gw_proto.h 一一对应
# =============================================================================
GW_ID_STATUS = 0x180
GW_ID_REQUEST = 0x181
GW_ID_RESPONSE = 0x182

CMD_READ = 1
CMD_WRITE_ONE = 2
CMD_WRITE_MULTI = 3
CMD_PING = 4
CMD_INFO = 5
CMD_READ_INPUT = 6

ST_NAME = {
    0: "OK", 1: "BADCMD", 2: "BADLEN", 3: "485_TIMEOUT",
    4: "485_CRC", 5: "MB_EXCEPTION", 6: "BUSY", 7: "485_ERROR",
}

MAX_REGS_PER_READ = 16          # 16 个寄存器 = 32 字节数据，ISO-TP 约 FF+4CF

# ---- ISO-TP (ISO 15765-2) ----
PCI_SF = 0x00                   # 单帧：高 4 位 0，低 4 位 = 数据长度
PCI_FF = 0x10                   # 首帧：低 4 位 = 总长度高 4 位，下一字节是低 8 位
PCI_CF = 0x20                   # 连续帧：低 4 位 = 序号(1,2,...,0 循环)
PCI_FC = 0x30                   # 流控帧：低 4 位 0=继续 1=等待 2=溢出
MAX_SF_PAYLOAD = 7              # 单帧最多装 7 字节应用数据（首字节被 PCI 占了）

# ★ 老协议（每片 3 字节、片内自带 seq）已经彻底删掉了，GW_FRAG_SIZE 不再存在。
#   留着它只会让后来人以为还有两条协议并存。

# ★★★ 关于"idx=6 恒晚 870ms"（2026-10-21 的旧结论，现已不成立）★★★
#
# 当时的记录：应答按 3 字节分片发出，第 3 片（idx=6）恒定额外延迟约 870ms，
# 于是"一条事务至少要 950ms"，界面只能做到 1Hz，波形也只能走 VOFA+。
#
# 2026-10-30 改用 ISO-TP 后实测，这个现象**没有复现**：
#     板内环回：36 字节应答 FF+3CF，TEC=0 LEC=0，无延迟
#     PC 端  ：12 项测试全过，响应在毫秒级
#
# 回头看，那个延迟更像是【自定义分片把发送环灌满后重试】造成的：
#   gw_frag_poll 之前一次把 3~11 片塞进 16 深的发送环，超了就静默丢弃再重试，
#   表现为某一"片"恒定晚一大截。ISO-TP 每帧装 7 字节，20 字节应答只要 3 帧，
#   压不到环边界，问题自然消失。所以超时从 1.2s 收紧到 0.5s。
TXN_TIMEOUT_S = 0.5
STATUS_STALE_S = 3.5            # 0x180 是 1 秒一帧

# =============================================================================
#  寄存器表 —— 与 f407 双电机独立 / MODBUS_PORT/mb_app.h 一一对应
# =============================================================================
MODE_NAMES = {0: "OFF", 1: "VEL", 2: "POS", 3: "SYNC"}

AXIS_HOLD = {"A": 0x0010, "B": 0x0018}      # 命令槽
AXIS_IN = {"A": 0x1010, "B": 0x1018}        # 遥测块

# 遥测块里的偏移（每轴 8 个寄存器）
IN_MODE, IN_VEL_LO, IN_VEL_HI, IN_POS_LO, IN_POS_HI, IN_UQ, IN_FLAGS, IN_ENC = range(8)

# 轴标志位（含错误位）
AXF_ARMED, AXF_POS_VALID, AXF_ENC_LIVE, AXF_POS_ARRIVED, AXF_TRIP = \
    0x01, 0x02, 0x04, 0x08, 0x10


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def join_i32(lo, hi):
    """低字在前 —— 与 mb_app.c 的 put_i32() 一致。"""
    v = (lo & 0xFFFF) | ((hi & 0xFFFF) << 16)
    return v - 0x100000000 if v & 0x80000000 else v


# =============================================================================
#  ControlCAN.dll —— CANalyst-II
# =============================================================================
DLL_SEARCH = (
    r"D:\yingyong\CANalyst",
    r"D:\yingyong\MDK\配置文件\CANalyst",
    r"D:\yingyong\MDK\配置文件\CAN\_tools",
    os.path.dirname(os.path.abspath(__file__)),
)

DEV = 4                      # VCI_USBCAN2 = CANalyst-II
BAUD_500K = 0x1C


class VciCfg(ctypes.Structure):
    _fields_ = [("AccCode", wt.DWORD), ("AccMask", wt.DWORD),
                ("Reserved", wt.DWORD), ("Filter", ctypes.c_ubyte),
                ("T0", ctypes.c_ubyte), ("T1", ctypes.c_ubyte),
                ("Mode", ctypes.c_ubyte)]


class VciObj(ctypes.Structure):
    _fields_ = [("ID", wt.UINT), ("TS", wt.UINT), ("TF", ctypes.c_ubyte),
                ("ST", ctypes.c_ubyte), ("RF", ctypes.c_ubyte),
                ("EF", ctypes.c_ubyte), ("DL", ctypes.c_ubyte),
                ("D", ctypes.c_ubyte * 8), ("R", ctypes.c_ubyte * 3)]


class CanBus(object):
    """CANalyst-II 最小封装：开 / 发 / 收 / 掉线重开。

    ★ 只做收发，不认识任何应用层协议。
    ★ 必须自带重开：USB 设备消失后 VCI_Receive 不抛异常，只是持续返回错误，
      轮询线程会安静地收 0 帧 —— 和"F103 掉电"长得一模一样。分开发开去。
    """

    RESET_AFTER_FAILS = 20

    def __init__(self):
        path = None
        for d in DLL_SEARCH:
            p = os.path.join(d, "ControlCAN.dll")
            if os.path.isfile(p):
                path = p
                try:
                    os.add_dll_directory(d)
                except (AttributeError, OSError):
                    pass
                break
        if not path:
            raise RuntimeError("找不到 ControlCAN.dll（找过: %s）"
                               % ", ".join(DLL_SEARCH))
        self.dll = ctypes.WinDLL(path)
        self.path = path
        self.chan = 0
        self.opened = False
        self.dev_ok = True
        self.fails = 0
        self.reopen_count = 0
        self.last_error = ""

    def open(self):
        self.close()
        if self.dll.VCI_OpenDevice(DEV, 0, 0) != 1:
            raise RuntimeError("VCI_OpenDevice 失败 —— 适配器没插好或被别的程序占用")
        c = VciCfg()
        c.AccCode, c.AccMask, c.Filter = 0, 0xFFFFFFFF, 1
        c.T0, c.T1, c.Mode = 0x00, BAUD_500K, 0
        if self.dll.VCI_InitCAN(DEV, 0, self.chan, ctypes.byref(c)) != 1:
            self.dll.VCI_CloseDevice(DEV, 0)
            raise RuntimeError("VCI_InitCAN 失败")
        if self.dll.VCI_StartCAN(DEV, 0, self.chan) != 1:
            self.dll.VCI_CloseDevice(DEV, 0)
            raise RuntimeError("VCI_StartCAN 失败")
        time.sleep(0.2)
        self.opened = True
        self.dev_ok = True
        self.fails = 0
        self.last_error = ""

    def close(self):
        if self.opened:
            try:
                self.dll.VCI_CloseDevice(DEV, 0)
            except Exception:
                pass
        self.opened = False

    def reopen(self):
        """失败不抛异常 —— 抛到轮询线程里会让整个监控停掉。"""
        self.close()
        try:
            self.open()
            self.reopen_count += 1
            return True
        except Exception as e:
            self.opened = False
            self.dev_ok = False
            self.last_error = str(e)
            return False

    def send(self, can_id, data, extended=True):
        if not self.opened:
            return False
        o = VciObj()
        o.ID = can_id
        o.EF = 1 if extended else 0
        o.ST = 1                     # 单次发送
        o.DL = min(len(data), 8)
        for i, b in enumerate(data[:8]):
            o.D[i] = b
        try:
            r = self.dll.VCI_Transmit(DEV, 0, self.chan, ctypes.byref(o), 1)
        except Exception as e:
            self.last_error = repr(e)
            r = 0
        if r != 1:
            self.fails += 1
            if self.fails >= self.RESET_AFTER_FAILS:
                self.dev_ok = False
            return False
        self.fails = 0
        return True

    def receive(self, max_frames=2000, wait_ms=0):
        """★ wait_ms 必须是 0。

        VCI_Receive 在总线空闲时是"阻塞满 wait_ms"，不是"最多等这么久"。
        一条 READ16 的应答有 11 片，要跨好几圈才收齐；wait_ms=5 时
        光收帧就 55ms 起，事务率直接掉到个位数 —— 波形会变成方波。
        节奏交给调用方的 sleep。
        """
        if not self.opened:
            return []
        try:
            arr = (VciObj * max_frames)()
            n = self.dll.VCI_Receive(DEV, 0, self.chan, ctypes.byref(arr),
                                     max_frames, wait_ms)
        except Exception as e:
            self.last_error = repr(e)
            n = -1
        if n < 0:
            self.fails += 1
            if self.fails >= self.RESET_AFTER_FAILS:
                self.dev_ok = False
            return []
        self.fails = 0
        out = []
        for i in range(n):
            o = arr[i]
            out.append((o.ID, bytes(o.D[j] for j in range(o.DL))))
        return out


# =============================================================================
#  --sim：没有硬件时假的 F103 + F407
# =============================================================================
class SimBus(object):
    """假装是 CANalyst-II + F103 网关 + F407 从站。

    ★ 为什么值得留 80 行假代码：界面的正确性和"板子在不在"是两件独立的事。
      没有它，硬件一掉线就只剩"等待数据…"，改界面等于盲改。
    ★ 它走的是**同一条** Gateway/Poller 代码路径 —— 请求怎么发、
      分片怎么拼、命令怎么下发，全是真的那一套。
    """

    def __init__(self):
        self.opened = True
        self.dev_ok = True
        self.fails = 0
        self.reopen_count = 0
        self.last_error = ""
        self.t0 = time.time()
        self.q = queue.Queue()
        self.hold = [0] * 0x20
        self.hold[0x00] = 0xF0C0
        self.hold[0x01] = 0x0200
        self.ax = [
            dict(mode=0, tgt=0.0, vel=0.0, pos=0.0, uq=0.0, iq=0.0),
            dict(mode=0, tgt=0.0, vel=0.0, pos=0.0, uq=0.0, iq=0.0),
        ]
        self.last_t = time.time()
        self.status_t = 0.0
        self.cmds = [dict(w=[0] * 6, commit=False) for _ in range(2)]
        self.req = 0
        self.temp = 31
        # ISO-TP 接收状态（模拟网关侧）：首帧+连续帧拼包
        self._rx_active = False
        self._rx_total = 0
        self._rx_buf = bytearray()
        self._rx_sn = 1

    # ---- 物理/控制模型：够画波形，不追求像真的 ----
    def _physics(self):
        now = time.time()
        dt = min(now - self.last_t, 0.1)
        self.last_t = now
        for i, a in enumerate(self.ax):
            # 指令斜坡 20 rad/s^2
            d = self.cmds[i]
            if d["commit"]:
                a["mode"] = d["w"][0]
                if a["mode"] == 1:
                    a["tgt"] = join_i32(d["w"][1], d["w"][2]) / 1000.0
                elif a["mode"] == 2:
                    a["tgt"] = join_i32(d["w"][3], d["w"][4]) / 1000.0
                elif a["mode"] == 3:
                    a["mode"] = 1
                    a["tgt"] = 0.0
                elif a["mode"] == 0:
                    a["tgt"] = 0.0
                d["commit"] = False
            if a["mode"] == 1:
                err = a["tgt"] - a["vel"]
                a["vel"] += max(-20.0 * dt, min(20.0 * dt, err * 3.0))
                a["uq"] = 0.4 * err + 0.30 * (1 if a["vel"] > 0.01 else 0)
            elif a["mode"] == 2:
                err = a["tgt"] - a["pos"]
                a["vel"] = max(-2.0, min(2.0, err * 5.0))
                a["uq"] = max(-4.0, min(4.0, err * 5.0))
                if abs(err) < 0.02:
                    a["vel"] = 0.0
            else:
                a["vel"] *= 0.8
                a["uq"] = 0.0
            a["pos"] += a["vel"] * dt
            a["iq"] = a["uq"] / 7.7

    def _fragment(self, seq, status, cmd, data):
        """把一条完整应答按 ISO-TP 发出去（模拟网关侧）。

        ★ 必须和固件 gw_post_response 的组包方式一致：
             应用层 = [seq][status][cmd][len][data...]
             <=7 字节 -> 单帧；否则首帧(6) + 连续帧(7)
          否则 --sim 能跑通、接真板子就挂，反之亦然。
        """
        pkt = bytes([seq & 0xFF, status & 0xFF, cmd & 0xFF,
                     len(data) & 0xFF]) + bytes(data)
        n = len(pkt)

        if n <= MAX_SF_PAYLOAD:
            self.q.put((GW_ID_RESPONSE, bytes([PCI_SF | n]) + pkt))
            return

        self.q.put((GW_ID_RESPONSE,
                    bytes([PCI_FF | ((n >> 8) & 0x0F), n & 0xFF]) + pkt[:6]))

        off, sn = 6, 1
        while off < n:
            chunk = pkt[off:off + 7]
            self.q.put((GW_ID_RESPONSE, bytes([PCI_CF | (sn & 0x0F)]) + chunk))
            off += len(chunk)
            sn = (sn + 1) & 0x0F


    def _input_bytes(self, base, cnt):
        self._physics()
        out = bytearray()
        for r in range(cnt):
            a = base + r
            if 0x1010 <= a < 0x1018:
                out += self._axis_word(0, a - 0x1010)
            elif 0x1018 <= a < 0x1020:
                out += self._axis_word(1, a - 0x1018)
            elif 0x1000 <= a < 0x1010:
                out += self._common_word(a - 0x1000)
            else:
                out += b"\x00\x00"
        return bytes(out)

    def _axis_word(self, i, off):
        ax = self.ax[i]
        m = ax["mode"]
        flags = (1 if m else 0) | 0x02 | 0x04
        if m == 2 and abs(ax["tgt"] - ax["pos"]) < 0.02:
            flags |= 0x08
        w = [
            m,
            int(ax["vel"] * 1000) & 0xFFFF,
            (int(ax["vel"] * 1000) >> 16) & 0xFFFF,
            int(ax["pos"] * 1000) & 0xFFFF,
            (int(ax["pos"] * 1000) >> 16) & 0xFFFF,
            int(ax["uq"] * 1000) & 0xFFFF,
            flags,
            int((time.time() - self.t0) * 1000) & 0xFFFF,
        ]
        return (w[off] & 0xFFFF).to_bytes(2, "big")

    def _common_word(self, k):
        up = int(time.time() - self.t0) & 0xFFFF
        if k == 0:
            return self.temp.to_bytes(2, "big")
        if k == 1:
            return (0x03).to_bytes(2, "big")
        if k == 2:
            return (int((time.time() - self.t0) * 2) & 0xFFFF).to_bytes(2, "big")
        if k == 3:
            return (142).to_bytes(2, "big")
        return b"\x00\x00"

    def send(self, can_id, data, extended=True):
        """模拟网关侧收到 PC 发到 0x181 的帧，按 ISO-TP 分派。

        ★ 不能像老代码那样直接取 data[0..7]：PC 回给网关的流控帧只有
          3 字节，会直接 IndexError；而且首字节现在是 PCI 不是 seq。
        """
        if can_id != GW_ID_REQUEST or not data:
            return True

        pci = data[0] & 0xF0

        if pci == PCI_FC:
            return True

        if pci == PCI_SF:
            n = data[0] & 0x0F
            if n >= 4 and len(data) >= 1 + n:
                self._handle_request(data[1:1 + n])
            return True

        if pci == PCI_FF:
            if len(data) < 8:
                return True
            self._rx_active = True
            self._rx_total = ((data[0] & 0x0F) << 8) | data[1]
            self._rx_buf = bytearray(data[2:8])
            self._rx_sn = 1
            self.q.put((GW_ID_RESPONSE, bytes([PCI_FC, 0, 0])))
            return True

        if pci == PCI_CF and self._rx_active:
            sn = data[0] & 0x0F
            if sn != self._rx_sn:
                self._rx_active = False
                return True
            self._rx_buf.extend(data[1:8])
            self._rx_sn = (sn + 1) & 0x0F
            if len(self._rx_buf) >= self._rx_total:
                pkt = bytes(self._rx_buf[:self._rx_total])
                self._rx_active = False
                self._handle_request(pkt)
            return True

        return True

    def _handle_request(self, d):
        """处理一条完整应用层请求：seq cmd reg arg slave [数据...]"""
        if len(d) < 7:
            return
        seq, cmd = d[0], d[1]
        reg = d[2] | (d[3] << 8)
        arg = d[4] | (d[5] << 8)
        self.req += 1

        if cmd == CMD_READ_INPUT:
            self._fragment(seq, 0, cmd,
                           self._input_bytes(reg, min(arg, MAX_REGS_PER_READ)))

        elif cmd == CMD_READ:
            self._physics()
            up = int(time.time() - self.t0) & 0xFFFF
            body = b""
            for r in range(min(arg, MAX_REGS_PER_READ)):
                a = reg + r
                if a == 2:
                    v = up
                elif a == 3:
                    v = 0
                elif a == 4:
                    v = self.req & 0xFFFF
                elif a < len(self.hold):
                    v = self.hold[a]
                else:
                    v = 0
                body += (v & 0xFFFF).to_bytes(2, "big")
            self._fragment(seq, 0, cmd, body)

        elif cmd == CMD_WRITE_ONE:
            for i, base in ((0, 0x10), (1, 0x18)):
                if base <= reg < base + 7:
                    off = reg - base
                    if off == 6:
                        if arg:
                            self.cmds[i]["commit"] = True
                    else:
                        self.cmds[i]["w"][off] = arg
            if reg < len(self.hold):
                self.hold[reg] = arg
            self._fragment(seq, 0, cmd, b"")

        elif cmd == CMD_WRITE_MULTI:
            for r in range(min(arg, MAX_REGS_PER_READ)):
                a = reg + r
                if a < len(self.hold):
                    self.hold[a] = 0
            self._fragment(seq, 0, cmd, b"")

        elif cmd == 7:                       # WRITE_BLOCK
            body = d[7:7 + arg * 2]
            for r in range(arg):
                if 2 * r + 1 < len(body):
                    v = (body[2 * r] << 8) | body[2 * r + 1]
                    a = reg + r
                    if a < len(self.hold):
                        self.hold[a] = v
                    for i, base in ((0, 0x10), (1, 0x18)):
                        if base <= a < base + 7 and (a - base) != 6:
                            self.cmds[i]["w"][a - base] = v
            self._fragment(seq, 0, cmd, b"")

        elif cmd == CMD_INFO:
            self._fragment(seq, 0, cmd, b"\x02\x00\x00\x00\x00\x00\x00\x00")

        elif cmd == CMD_PING:
            self._fragment(seq, 0, cmd, b"")


    def receive(self, max_frames=2000, wait_ms=0):
        now = time.time()
        self._physics()
        if now - self.status_t >= 1.0:
            self.status_t = now
            up = int(now - self.t0)
            self.q.put((GW_ID_STATUS, bytes([
                0x03 & 0xFF, up & 0xFF, (up >> 8) & 0xFF,
                0xC0, 0xF0, 0x00, 0x02, 0])))
        out = []
        while len(out) < max_frames:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                break
        return out

    def close(self):
        pass


# =============================================================================
#  网关会话 —— 0x181/0x182 事务 + 遥测解码
# =============================================================================
class Gateway(object):
    """一次只飞一个事务的 Modbus-over-CAN 会话。"""

    # 推给界面的遥测上限。30 Hz 画 20 秒窗口已经过剩；
    # 更低会让波形看起来发涩，更高只会把 stats/log 挤出队列（见 _publish_telemetry）。
    UI_RATE_HZ = 30.0

    def __init__(self, bus, publish):
        self.bus = bus
        self.publish = publish
        self.lock = threading.Lock()
        self.TELE_MIN_INTERVAL_S = 1.0 / self.UI_RATE_HZ
        self._last_tele = 0.0
        self._tele_dropped = 0

        self.seq = 0
        self.inflight = None
        self.txn_ok = 0
        self.txn_fail = 0
        self.last_lat_ms = 0.0
        self.lat_hist = []
        self.consec_fail = 0
        self.slave_online = False
        self.last_fail_name = ""
        self.transient = 0          # 分片不齐/重发成功的次数（不算离线）

        self.holding = [0] * 32
        self.input = [0] * 32

        self.status = None          # 最近一帧 0x180
        self.status_ts = 0.0
        self.status_lost = False
        self.last_uptime = None
        self.gw_reboots = 0

    # ---------------- 事务 ----------------
    def _next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def start(self, cmd, reg=0, cnt=0, aux=0, tries=0, values=None):
        """发起一条事务，请求按 ISO-TP 封装。

        应用层请求头 7 字节：seq cmd reg_lo reg_hi arg_lo arg_hi slave
            arg 一个字段三种含义：读=寄存器数量 / 写单个=写入值 / 其它=数量
        values 给定时走 WRITE_BLOCK：7 字节头 + len(values)*2 字节大端数据。
        """
        if self.inflight is not None:
            return None

        seq = self._next_seq()

        if values is not None:
            n = len(values)
            payload = bytearray([seq, cmd & 0xFF,
                                 reg & 0xFF, (reg >> 8) & 0xFF,
                                 n & 0xFF, (n >> 8) & 0xFF, 0])
            for v in values:
                payload.append((v >> 8) & 0xFF)
                payload.append(v & 0xFF)
            payload = bytes(payload)
            eff_cnt = n
        else:
            arg = aux if cmd == CMD_WRITE_ONE else cnt
            payload = bytes([seq, cmd & 0xFF,
                             reg & 0xFF, (reg >> 8) & 0xFF,
                             arg & 0xFF, (arg >> 8) & 0xFF, 0])
            eff_cnt = cnt

        with self.lock:
            self.inflight = {
                "seq": seq, "cmd": cmd, "total": None, "buf": bytearray(),
                "status": None, "t0": time.time(), "seen": set(),
                "reg": reg, "cnt": eff_cnt, "tries": tries,
                "rx_active": False, "rx_total": None, "rx_sn": 1,
                "tx_payload": payload, "tx_off": 0, "tx_sn": 1,
                "tx_wait_fc": False,
            }

        if not self._tx_iso(payload):
            with self.lock:
                self.inflight = None
            self.publish({"t": "log", "level": "err",
                          "msg": "CAN 发送失败（适配器掉了？）"})
            return None
        return seq

    def _tx_iso(self, payload):
        """按 ISO-TP 发一包：<=7 字节走单帧，否则首帧 + 等流控。"""
        n = len(payload)
        if n <= MAX_SF_PAYLOAD:
            return self.bus.send(GW_ID_REQUEST, bytes([PCI_SF | n]) + payload)

        ok = self.bus.send(GW_ID_REQUEST,
                           bytes([PCI_FF | ((n >> 8) & 0x0F), n & 0xFF])
                           + payload[:6])
        with self.lock:
            if self.inflight is not None:
                self.inflight["tx_off"] = 6
                self.inflight["tx_wait_fc"] = True
                self.inflight["tx_sn"] = 1
        return ok

    def _tx_continue(self):
        """收到网关的流控帧后，把剩余连续帧推出去。"""
        with self.lock:
            p = self.inflight
            if p is None or not p.get("tx_wait_fc"):
                return
            payload = p["tx_payload"]
            total = len(payload)
            off = p["tx_off"]
            sn = p["tx_sn"]
            p["tx_wait_fc"] = False

            frames = []
            while off < total:
                chunk = payload[off:off + 7]
                frames.append(bytes([PCI_CF | (sn & 0x0F)]) + chunk)
                off += len(chunk)
                sn = (sn + 1) & 0x0F
            p["tx_off"] = off
            p["tx_sn"] = sn

        for f in frames:
            self.bus.send(GW_ID_REQUEST, f)

    def on_response(self, d):
        """处理 0x182 上的一帧。按 PCI 分派：流控 / 单帧 / 首帧 / 连续帧。

        应用层应答包 = [seq][status][cmd][len][data...]
        单帧最多 7 字节；超过就首帧 6 字节 + 若干连续帧 7 字节。
        收齐判据只有一个：数据字节数达到 len。
        """
        if not d:
            return

        pci = d[0] & 0xF0

        if pci == PCI_FC:
            self._tx_continue()
            return

        fc_needed = False
        with self.lock:
            p = self.inflight
            if p is None:
                return

            if pci == PCI_SF:
                n = d[0] & 0x0F
                if n < 4 or len(d) < 1 + n:
                    return
                body = d[1:1 + n]
                # 应用层包 = seq status cmd len data
                p["status"] = body[1]
                p["total"] = body[3]
                p["buf"] = bytearray(body[4:4 + body[3]])
                self._finish_locked(p)
                return

            if pci == PCI_FF:
                if len(d) < 8:
                    return
                p["rx_active"] = True
                p["rx_total"] = ((d[0] & 0x0F) << 8) | d[1]
                p["rx_sn"] = 1
                p["buf"] = bytearray(d[2:8])
                fc_needed = True

            elif pci == PCI_CF:
                if not p.get("rx_active"):
                    return
                sn = d[0] & 0x0F
                if sn != p["rx_sn"]:
                    p["rx_active"] = False
                    return
                p["buf"].extend(d[1:8])
                p["rx_sn"] = (sn + 1) & 0x0F

                if len(p["buf"]) >= p["rx_total"]:
                    raw = bytes(p["buf"][:p["rx_total"]])
                    p["status"] = raw[1]
                    p["total"] = raw[3]
                    p["buf"] = bytearray(raw[4:4 + raw[3]])
                    self._finish_locked(p)
                return
            else:
                return

        if fc_needed:
            self.bus.send(GW_ID_REQUEST, bytes([PCI_FC | 0x00, 0, 0]))


    def _finish_locked(self, p):
        self.inflight = None
        dt = (time.time() - p["t0"]) * 1000.0
        self.last_lat_ms = dt
        self.lat_hist.append(dt)
        if len(self.lat_hist) > 200:
            self.lat_hist.pop(0)

        ok = (p["status"] == 0)
        if ok:
            self.txn_ok += 1
            self.consec_fail = 0
            self.last_fail_name = ""
            if not self.slave_online:
                self.slave_online = True
                self.publish({"t": "link", "slave": True})
        else:
            self.txn_fail += 1
            self.consec_fail += 1
            self.last_fail_name = ST_NAME.get(p["status"], "ST%d" % p["status"])
            # 连续 4 次失败才判离线：单次超时可能只是撞上干扰
            if self.consec_fail >= 4 and self.slave_online:
                self.slave_online = False
                self.publish({"t": "link", "slave": False})

        data = bytes(p["buf"][:p["total"] or 0])
        if not ok:
            self.publish({"t": "log", "level": "warn",
                          "msg": "事务失败 %s (reg=0x%04X cnt=%d)"
                                 % (self.last_fail_name, p["reg"], p["cnt"])})
        elif data:
            self._decode(p, data)

    def expire(self):
        """事务超时处理。★ 本机链路的超时语义与"从机掉线"不完全等价。

        改 ISO-TP 之后超时的含义变了：以前是"某一片恒定迟到"，现在真超时
        只可能是【应答根本没来】或【连续帧断在半路】。所以这里仍然【不重发】：
        重发会让总线上同时有两条同 reg 的请求在飞，而网关只有一个应答缓冲，
        第二条会把第一条的应答顶掉，越重发越乱。
        正常单笔 12ms 左右，0.5s 窗口已经留了 40 倍余量。
        """
        now = time.time()
        with self.lock:
            p = self.inflight
            if not p:
                return
            if (now - p["t0"]) <= TXN_TIMEOUT_S:
                return

            self.inflight = None
            if p.get("rx_active") or p["buf"]:
                # ★ 收残包 —— 不该算从机离线。
                #   这和"从机没电"在现场是两件事：前者下一次就好了，后者会
                #   连续失败。所以只记 transient，不计入 consec_fail，
                #   否则链路好着也会被误标成离线。
                self.transient += 1
                self.last_fail_name = "ISO_TP_INCOMPLETE"
                return
            self.txn_fail += 1
            self.consec_fail += 1
            self.last_fail_name = "NO_CAN_REPLY"
            if self.consec_fail >= 4 and self.slave_online:
                self.slave_online = False
                self.publish({"t": "link", "slave": False})
            self.publish({"t": "log", "level": "warn",
                          "msg": "0x182 无应答（seq=%d, 网关没回）" % p["seq"]})

    # ---------------- 解码 ----------------
    def _decode(self, p, data):
        regs = [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]
        base = p["reg"] & 0xFFFF

        if p["cmd"] == CMD_READ_INPUT:
            for i, v in enumerate(regs):
                k = base + i - 0x1000
                if 0 <= k < len(self.input):
                    self.input[k] = v
            self._publish_telemetry()
        elif p["cmd"] == CMD_READ:
            for i, v in enumerate(regs):
                a = base + i
                if 0 <= a < len(self.holding):
                    self.holding[a] = v

    def _publish_telemetry(self):
        """把最新遥测推给界面 —— **按 UI_RATE_HZ 限流**。

        ★★ 为什么必须限流（模拟模式下实测出来的）★★
          真机上遥测约 85~95 Hz，但 --sim 的假总线没有往返延迟，能跑到
          6000 次/秒。每次事务都推一条 SSE 的话，每个浏览器的队列
          （上限 2000）瞬间就被 tele 塞满，而 Hub.publish 在队列满时是
          **把整个客户端踢掉**的 —— 于是 stats 事件全丢，面板上
          "适配器/CAN/485" 三个灯永远不变。

          也就是说：一个纯服务端的问题会表现成"界面不刷新"。限流到
          30 Hz 之后，队列里腾出的空间足够让 stats/log 这些关键事件
          挤进去，波形照旧平滑（30 Hz 画 20 秒窗口已经过剩）。

        ★ 丢的是"中间帧"，不是"最新帧"：下一次调用总会补上最新的一帧，
          所以界面不会看到过时的数据。 """
        now = time.time()
        if now - self._last_tele < self.TELE_MIN_INTERVAL_S:
            self._tele_dropped += 1
            return
        self._last_tele = now
        self.publish(self._telemetry_event())

    def _telemetry_event(self):
        """把定点寄存器翻译成物理量。界面不该懂"毫"和"低字在前"。"""
        inp = self.input

        def axis(base):
            b = base - 0x1000
            m = inp[b + IN_MODE]
            flags = inp[b + IN_FLAGS]
            return {
                "mode": m,
                "mode_name": MODE_NAMES.get(m, "?"),
                "vel": join_i32(inp[b + IN_VEL_LO], inp[b + IN_VEL_HI]) / 1000.0,
                "pos": join_i32(inp[b + IN_POS_LO], inp[b + IN_POS_HI]) / 1000.0,
                "uq": s16(inp[b + IN_UQ]) / 1000.0,
                "flags": flags,
                "armed": bool(flags & AXF_ARMED),
                "pos_valid": bool(flags & AXF_POS_VALID),
                "enc_live": bool(flags & AXF_ENC_LIVE),
                "arrived": bool(flags & AXF_POS_ARRIVED),
                "trip": bool(flags & AXF_TRIP),
                "enc_ok": inp[b + IN_ENC],
            }

        return {"t": "tele", "ts": time.time(),
                "common": {"temp": inp[0], "flags": inp[1],
                           "hb": inp[2], "loop_khz": inp[3]},
                "a": axis(AXIS_IN["A"]),
                "b": axis(AXIS_IN["B"])}

    # ---------------- 0x180 状态帧 ----------------
    def on_status_frame(self, d):
        if len(d) < 8:
            return
        st = {
            "flags": d[0],
            "cache": bool(d[0] & 0x01),
            "r485_ok": bool(d[0] & 0x02),
            "timeout": bool(d[0] & 0x04),
            "busoff": bool(d[0] & 0x08),
            "uptime": d[1] | (d[2] << 8),
            "r0": (d[3] << 8) | d[4],
            "r1": (d[5] << 8) | d[6],
            "err": d[7],
        }
        # uptime 回退 = F103 自己重启过（看门狗/掉电/手动复位）
        prev = self.status
        if prev is not None and st["uptime"] + 2 < prev.get("uptime", 0):
            self.gw_reboots += 1
            self.publish({"t": "log", "level": "warn",
                          "msg": "F103 重启过（uptime %d -> %d）"
                                 % (prev.get("uptime", 0), st["uptime"])})
        self.last_uptime = st["uptime"]
        self.status = st
        self.status_ts = time.time()
        if self.status_lost:
            self.status_lost = False
            self.publish({"t": "log", "level": "info", "msg": "F103 状态帧恢复"})

    def status_alive(self, now=None):
        """0x180 的新鲜度 —— 判断"F103 还在不在"的唯一可靠依据。"""
        if self.status is None:
            return False
        return ((now or time.time()) - self.status_ts) <= STATUS_STALE_S

    def poll_status_timeout(self):
        if self.status is not None and not self.status_lost and not self.status_alive():
            self.status_lost = True
            self.publish({"t": "log", "level": "err",
                          "msg": "F103 状态帧中断 %.1fs（掉电/没插 CAN/没 ACK）"
                                 % (time.time() - self.status_ts)})

    def stats_event(self):
        now = time.time()
        total = self.txn_ok + self.txn_fail
        lat = sorted(self.lat_hist)
        gw_alive = self.status_alive(now)
        diag = {
            "dev_ok": bool(self.bus.dev_ok),
            "dev_reopen": self.bus.reopen_count,
            "dev_err": self.bus.last_error,
            "can_ok": gw_alive,
            "gw_uptime_s": self.status.get("uptime") if self.status else None,
            "gw_age_s": round(now - self.status_ts, 1) if self.status_ts else None,
            "gw_reboots": self.gw_reboots,
            "can_busoff": bool(self.status and self.status.get("busoff")),
            "gw_cache": bool(self.status and self.status.get("cache")),
            "gw_485_ok": bool(self.status and self.status.get("r485_ok")),
            "gw_485_timeout": bool(self.status and self.status.get("timeout")),
            "gw_err": self.status.get("err") if self.status else None,
            "slave": self.slave_online,
            "reason": self.last_fail_name,
        }
        return {"t": "stats",
                "ok": self.txn_ok, "fail": self.txn_fail,
                "rate": round((self.txn_ok * 100.0 / total) if total else 0.0, 1),
                "lat": round(self.last_lat_ms, 1),
                "p50": round(lat[len(lat) // 2], 1) if lat else 0.0,
                "diag": diag}


# =============================================================================
#  轮询线程
# =============================================================================
class Poller(threading.Thread):
    """★ 单独一个线程：CAN 接收必须一直跑（0x180 每秒一帧 + 0x182 分片），
    而"发下一个请求"是低频的。合在一个循环里会让接收停顿，分片间隔拉长，
    看起来像丢包。

    ★ 三条不能省的防护（都对应现场踩过的坑）：
      1) 定时推 stats。以前只在页面初始化时生成一次，页面开着不动，
         成功率/延迟就永远停在打开那一刻。
      2) 适配器掉线自己重开。
      3) run() 整个包 try/except：线程一死，SSE 还连着，页面"看着活着"
         但数据永远不动 —— 这是最难查的一种坏。
    """

    REOPEN_INTERVAL_S = 2.0
    STATS_INTERVAL_S = 0.5
    SLOW_EVERY = 20
    # 打断在飞事务后给网关的喘息时间（避免 BUSY，见 _abort_inflight）
    GW_SETTLE_S = 0.20

    def __init__(self, bus, gw):
        threading.Thread.__init__(self, daemon=True)
        self.bus = bus
        self.gw = gw
        self.run_flag = True
        self.tick = 0
        self.next_poll = 0.0
        self.slow_idx = 0
        self._next_reopen = 0.0
        self._next_stats = 0.0
        # 命令队列由 Commander 挂进来。★ 本类是**唯一**发起事务的地方。
        self.cmd_queue = None
        # 刚发过一条写命令之后的"让路"时间：写完立刻再轮询会把
        # 上位机的下一条写命令挤到后面，人感觉是"点了没反应"。
        self._cmd_hold_until = 0.0
        self._gw_settle_until = 0.0
        self._slow_plan = [
            (CMD_READ_INPUT, 0x1000),   # 温度/标志/心跳/主循环
            (CMD_READ, 0x0000),         # uptime/请求数/命令槽
        ]

    def stop(self):
        self.run_flag = False

    def run(self):
        while self.run_flag:
            try:
                self._spin()
            except Exception as e:
                try:
                    self.gw.publish({"t": "log", "level": "err",
                                     "msg": "轮询线程异常: %r" % (e,)})
                except Exception:
                    pass
                time.sleep(0.05)

    def _spin(self):
        now = time.time()
        if not self.bus.opened or not self.bus.dev_ok:
            if now >= self._next_reopen:
                self._next_reopen = now + self.REOPEN_INTERVAL_S
                ok = self.bus.reopen()
                self.gw.publish({"t": "log",
                                 "level": "info" if ok else "warn",
                                 "msg": "CAN 适配器重开 %s %s"
                                        % ("成功" if ok else "失败",
                                           self.bus.last_error or "")})
            return

        frames = self.bus.receive(wait_ms=0)
        for cid, d in frames:
            if cid == GW_ID_RESPONSE:
                self.gw.on_response(d)
            elif cid == GW_ID_STATUS:
                self.gw.on_status_frame(d)

        self.gw.expire()
        self.gw.poll_status_timeout()

        if now >= self._next_stats:
            self._next_stats = now + self.STATS_INTERVAL_S
            self.gw.publish(self.gw.stats_event())

        # ★★ 写命令不排队等：它要能**打断**当前这条读事务 ★★
        #
        # 正常一条 READ 只要 12ms，但链路抖起来时可能要等到超时（0.5s）。
        # 如果写命令排在那后面，一条 set_axis 的 4 个写事务最坏要 4×0.5 = 2s，
        # 人点了"运行"要愣一下 —— 很容易被误判成"坏了"。
        #
        # 打断是安全的，因为：
        #   1) 旧的读事务只用来刷数字，这一拍不读完全没影响；
        #   2) 序号一直在往前推，被放弃那条的应答会因为 seq 不匹配
        #      被 on_response 直接丢掉，不会污染新事务。
        # 唯一的要求是"同一时刻总线上只有一条事务在飞"—— 这个约束仍然成立：
        # 我们放弃的是【旧】事务，不是并发发两条。
        if self.gw.inflight is not None and self._cmd_waiting():
            self._abort_inflight("被写命令打断")

        if self.gw.inflight is None and now >= self.next_poll:
            # ★ 命令优先，而且**只有这一个线程发事务**
            #
            # 踩过：命令也由另一个线程自己调 gw.start()，两个发起者互相抢
            # "inflight 为空"这个窗口。轮询是背靠背发的（刚收完就发下一条），
            # 命令线程几乎永远抢不到 —— 表现是界面上点"运行"后返回
            # "已排队"，然后队列一直不动，电机纹丝不动，日志里连一条失败
            # 都没有。串行化到单一发起者之后，命令和轮询就不会再互相饿死。
            if self._issue_cmd():
                return
            self._issue_poll()

        if not frames:
            time.sleep(0.001)

    def _cmd_waiting(self):
        return self.cmd_queue is not None and not self.cmd_queue.empty()

    def _abort_inflight(self, why):
        """放弃当前在飞的事务（不计数、不重发）。

        ★ 只有"人发了一条写命令"这一种情况才配打断读事务：
          读是后台刷数字，少一拍没影响；写是人在等结果。

        ★★ 打断之后必须**让网关先缓过来**（_gw_settle_until）★★
          本机实测：网关的 485 事务是内部状态机在跑，PC 这边放弃等待
          不代表网关那边完事了。立刻发下一条会拿到 `status=BUSY`，
          而 BUSY 会被当成一次失败 —— 表现是"点运行，holding 里一个
          字都没写进去，日志只有一句 BUSY"。
          给 200ms 让它把手上那条 485 事务收尾，就不会再撞 BUSY。
        """
        with self.gw.lock:
            p = self.gw.inflight
            if p is None:
                return
            self.gw.inflight = None
        # 读事务被打断不算失败，也不算离线 —— 它只是被让路了。
        self.gw.last_fail_name = ""
        self._gw_settle_until = time.time() + self.GW_SETTLE_S

    def _issue_cmd(self):
        """队列里有写命令就先发它。返回 True = 本拍已经用掉了。"""
        if self.cmd_queue is None:
            return False
        # 网关还没把上一条 485 事务收尾，现在发必吃 BUSY（见 _abort_inflight）
        if time.time() < self._gw_settle_until:
            return False
        try:
            reg, val, ts = self.cmd_queue.get_nowait()
        except queue.Empty:
            return False

        if (time.time() - ts) > Commander.PENDING_TTL_S:
            self.gw.publish({"t": "log", "level": "warn",
                             "msg": "写命令过期丢弃 reg=0x%04X（链路断过）" % reg})
            return False

        if self.gw.start(CMD_WRITE_ONE, reg=reg, cnt=1, aux=val) is None:
            self.cmd_queue.put((reg, val, ts))     # 没发出去，放回去
            return False

        self._cmd_hold_until = time.time() + 0.012
        return True

    def _issue_poll(self):
        """读事务。★ 队列里还有写命令时【整条不发】。

        为什么不是"交错发"：网关只有一个应答缓冲，读写交错会互相顶掉。
        如果写命令和读事务混着发，一条 set_axis 的 4 个写事务就要跟读抢，
        人点了"运行"会明显延迟才动 —— 而读事务晚几十毫秒完全无所谓
        （它只是刷新数字）。宁可让遥测停一下，也不让命令等。
        """
        if self.cmd_queue is not None and not self.cmd_queue.empty():
            return
        if time.time() < self._cmd_hold_until:
            return

        if self.tick > 0 and self.tick % self.SLOW_EVERY == 0:
            cmd, reg = self._slow_plan[self.slow_idx % len(self._slow_plan)]
            self.slow_idx += 1
        else:
            cmd, reg = (CMD_READ_INPUT, 0x1010)

        if self.gw.start(cmd, reg=reg, cnt=MAX_REGS_PER_READ) is None:
            self.next_poll = time.time() + 0.004     # 没发出去，下一圈再来
            return
        self.tick += 1
        self.next_poll = time.time()                  # 不人为等待


# =============================================================================
#  命令队列
# =============================================================================
class Commander(object):
    """把"让 A 轴转 3 rad/s"翻译成寄存器写序列并排队。

    ★ 为什么用一串 WRITE_ONE 而不是一条 WRITE_MULTI：
      网关的 WRITE_MULTI 只支持"递增种子"(aux+i)，装不下任意 16 位值
      （CAN 一帧只有 8 字节）。逐个写是正确的做法。
    ★ 顺序：先写目标，最后写 commit。中途失败也不会出现
      "模式切了、目标还是旧的"那种朝旧目标抽一下的中间态。
    ★ 过期丢弃：链路断了几秒，队列里的旧目标恢复时会一起涌出去。
      对电机那不是"补做动作"，是拿过时目标连抽几下。

    ★★ TTL 必须大于"一条命令队列最长耗时" ★★
      一条 set_axis 是 4 个写事务；链路最坏时每条事务要等到超时（0.5s），
      4 条就是 ~2s。TTL 太小会把最后那条 commit 当过期丢掉 —— 表现是
      "点了运行，holding 里模式写进去了、commit 没写进，电机不动"。
      这个坑极隐蔽：写事务一条都没报错，日志只有一句"过期丢弃"。
      => TTL 取 8s：足够跑完十几条写事务，又远小于"人去倒杯水"的尺度。
    """

    PENDING_TTL_S = 8.0

    def __init__(self, gw, poller):
        self.gw = gw
        self.poller = poller
        self.q = queue.Queue()

    # ---- 文本命令 ----
    def text(self, line):
        """解析一条文字命令。返回 (ok, msg)。"""
        s = (line or "").strip()
        if not s:
            return False, "空命令"
        if s in ("?", "h", "H", "help"):
            return True, ("R A 3 | S A | S | P A 1.57 | Y A B | Y OFF | "
                          "W 0x10 1 | ?")

        parts = s.replace(",", " ").replace(":", " ").split()
        head = parts[0].upper()
        args = parts[1:]

        def axis_of(tok):
            t = tok.upper().rstrip("轴")
            return t if t in ("A", "B") else None

        try:
            # R / RA 3 / R A 3
            if head.startswith("R"):
                ax = axis_of(head[1:]) if len(head) > 1 else None
                if ax is None and args:
                    ax = axis_of(args.pop(0))
                if ax is None:
                    return False, "R 需要轴: R A 3"
                val = float(args[0]) if args else 0.0
                return self.set_axis(ax, 1, vel=val)
            if head.startswith("S"):
                ax = axis_of(head[1:]) if len(head) > 1 else None
                if ax is None and args:
                    ax = axis_of(args.pop(0))
                if ax is None:
                    self.set_axis("A", 0)
                    return self.set_axis("B", 0)
                return self.set_axis(ax, 0)
            if head.startswith("P"):
                ax = axis_of(head[1:]) if len(head) > 1 else None
                if ax is None and args:
                    ax = axis_of(args.pop(0))
                if ax is None:
                    return False, "P 需要轴: P A 1.57"
                val = float(args[0]) if args else 0.0
                return self.set_axis(ax, 2, pos=val)
            if head.startswith("Y"):
                if args and args[0].upper() == "OFF":
                    self.set_axis("A", 0)
                    return self.set_axis("B", 0)
                if len(args) >= 2:
                    slave, master = axis_of(args[0]), axis_of(args[1])
                    if slave and master and slave != master:
                        return self.set_axis(slave, 3,
                                             master=0 if master == "A" else 1)
                return False, "同步: Y A B（A 跟随 B）或 Y OFF"
            if head in ("W", "WR"):
                if len(args) < 2:
                    return False, "W <reg> <val>，例如 W 0x10 1"
                reg = int(args[0], 0)
                val = int(args[1], 0)
                return self.write_reg(reg, val)
            if head in ("B", "RPM"):        # 备用: 直接看状态
                return True, "状态在界面上，无需命令"
        except (ValueError, IndexError) as e:
            return False, "参数错: %s" % (e,)

        return False, "不认识的命令: %s（'?' 看帮助）" % head

    # ---- 高层动作 ----
    def set_axis(self, ax, mode, vel=0.0, pos=0.0, master=0):
        if ax not in AXIS_HOLD:
            return False, "轴只能是 A/B"
        if not self.gw.slave_online:
            return False, "从机离线，命令未发（先看链路再试）"
        base = AXIS_HOLD[ax]
        plan = []
        if mode == 1:
            milli = int(round(vel * 1000.0))
            plan.append((base + 1, milli & 0xFFFF))
            plan.append((base + 2, (milli >> 16) & 0xFFFF))
        elif mode == 2:
            milli = int(round(pos * 1000.0))
            plan.append((base + 3, milli & 0xFFFF))
            plan.append((base + 4, (milli >> 16) & 0xFFFF))
        elif mode == 3:
            plan.append((base + 5, master & 0xFFFF))
        plan.append((base + 0, mode))
        plan.append((base + 6, 1))          # commit 最后写

        now = time.time()
        for reg, val in plan:
            self.q.put((reg, val & 0xFFFF, now))
        desc = {0: "停止", 1: "运行 %.3f rad/s" % vel,
                2: "位置 %.3f rad" % pos, 3: "同步"}[mode]
        return True, "%s 轴 %s（%d 个写事务排队）" % (ax, desc, len(plan))

    def write_reg(self, reg, val):
        if not self.gw.slave_online:
            return False, "从机离线，命令未发"
        self.q.put((reg & 0xFFFF, val & 0xFFFF, time.time()))
        return True, "写 0x%04X = 0x%04X 已排队" % (reg & 0xFFFF, val & 0xFFFF)

    # ---- 队列推进 ----
    # ★ 本类**不自己发事务**：队列交给 Poller，由它作为唯一发起者
    #   在"总线空闲"时优先取一条写命令。两个线程各自调 gw.start() 会互相
    #   抢 inflight 窗口 —— 轮询是背靠背发的，命令几乎永远抢不到，
    #   表现为"点了运行，电机不动，日志里连一条失败都没有"。实测踩过。


# =============================================================================
#  HTTP + SSE
# =============================================================================
class Hub(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def publish(self, obj):
        line = "data: " + json.dumps(obj, ensure_ascii=False) + "\n\n"
        with self.lock:
            dead = []
            for q in self.clients:
                try:
                    q.put_nowait(line)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self.clients.remove(q)


HUB = Hub()
STATE = {}


def make_handler(page):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                body = page.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/api/stream":
                return self._sse()
            if path == "/api/state":
                return self._json({"ok": True})
            self.send_error(404)

        def _json(self, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _sse(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()

            q = HUB.subscribe()
            try:
                hello = STATE.get("hello")
                if hello:
                    self.wfile.write(("data: " + json.dumps(hello, ensure_ascii=False)
                                      + "\n\n").encode("utf-8"))
                    self.wfile.flush()
                while True:
                    try:
                        line = q.get(timeout=15.0)
                        self.wfile.write(line.encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                HUB.unsubscribe(q)

        def do_POST(self):
            path = self.path.split("?")[0]
            try:
                n = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(n) if n else b"{}"
                req = json.loads(raw.decode("utf-8") or "{}")
            except Exception as e:
                return self._json({"ok": False, "msg": "bad json: %r" % e})

            fn = STATE.get("cmd")
            if path == "/api/cmd" and fn:
                try:
                    ok, msg = fn(req)
                except Exception as e:
                    ok, msg = False, repr(e)
                HUB.publish({"t": "log", "level": "info" if ok else "warn",
                             "msg": msg})
                return self._json({"ok": ok, "msg": msg})
            return self._json({"ok": False, "msg": "unknown endpoint"})

    return H


# =============================================================================
#  内嵌页面（离线可用，无 CDN）
# =============================================================================
PAGE = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FOC 调试台</title>
<style>
:root{
  --bg:#0f1319; --panel:#161c24; --panel2:#1c242e; --line:#27313d;
  --fg:#e6edf3; --dim:#8b98a5; --accent:#4aa8ff;
  --a:#4aa8ff; --b:#ffb04a; --ok:#3fb950; --warn:#d29922; --err:#f85149;
  --mono:"Cascadia Mono","Consolas",monospace;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);
     font:14px/1.45 "Microsoft YaHei UI",system-ui,sans-serif}
header{display:flex;align-items:center;gap:14px;padding:10px 16px;
       border-bottom:1px solid var(--line);background:#121820;flex-wrap:wrap}
.brand{font-size:16px;font-weight:600;letter-spacing:.3px}
.brand span{font-weight:400;color:var(--dim);font-size:12px;margin-left:8px}
.chips{display:flex;gap:8px;align-items:center;margin-left:auto;flex-wrap:wrap}
.chip{display:inline-flex;align-items:center;gap:6px;padding:3px 10px;
      border:1px solid var(--line);border-radius:99px;font-size:12px;
      background:var(--panel);color:var(--dim);white-space:nowrap}
.chip b{color:var(--fg);font-weight:600}
.dot{width:8px;height:8px;border-radius:99px;background:#4a5561}
.chip.on .dot{background:var(--ok);box-shadow:0 0 8px #3fb95088}
.chip.bad .dot{background:var(--err);box-shadow:0 0 8px #f8514988}
.chip.warn .dot{background:var(--warn)}
.stat{font-family:var(--mono);font-size:12px;color:var(--dim)}
main{display:grid;gap:12px;padding:12px 16px 18px;
     grid-template-columns:minmax(320px,1fr) minmax(320px,1fr);
     grid-template-areas:"ax ax" "charts charts" "cmd cmd" "log log"}
@media(min-width:1100px){
  main{grid-template-columns:1fr 1fr 1fr;
       grid-template-areas:"ax ax ax" "charts charts cmd" "log log log"}
}
section{background:var(--panel);border:1px solid var(--line);border-radius:10px}
.axes{grid-area:ax;display:grid;grid-template-columns:1fr 1fr;gap:12px;
      background:none;border:0}
.axis{padding:12px 14px;position:relative;overflow:hidden}
.axis.a{border-top:3px solid var(--a)}
.axis.b{border-top:3px solid var(--b)}
.axhead{display:flex;align-items:center;gap:10px;margin-bottom:6px}
.axname{font-size:15px;font-weight:600}
.mode{font-family:var(--mono);font-size:11px;padding:2px 8px;border-radius:5px;
      background:#243040;color:#9fb3c8;letter-spacing:.5px}
.mode.RUN{background:#12351d;color:#57d16f}
.mode.POS{background:#2f2a12;color:#e0b341}
.mode.SYNC{background:#2b1a33;color:#c77dff}
.speed{display:flex;align-items:baseline;gap:8px;margin:2px 0 4px}
.speed .v{font-family:var(--mono);font-size:38px;font-weight:600;line-height:1;
          font-variant-numeric:tabular-nums}
.speed .u{color:var(--dim);font-size:13px}
.speed .rpm{color:var(--dim);font-family:var(--mono);font-size:12px;margin-left:auto}
.kv{display:flex;gap:14px;flex-wrap:wrap;color:var(--dim);font-size:12px;
    font-family:var(--mono);margin:4px 0 8px}
.kv b{color:var(--fg);font-weight:600}
.tags{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:10px}
.tag{font-size:11px;padding:1px 7px;border-radius:4px;background:#202a36;
     color:#7f8e9d;font-family:var(--mono)}
.tag.on{background:#12351d;color:#57d16f}
.tag.off{opacity:.45}
.ctrl{display:flex;gap:6px;align-items:center;flex-wrap:wrap}
.ctrl input[type=number]{width:92px;background:#0c1117;color:var(--fg);
      border:1px solid var(--line);border-radius:6px;padding:5px 8px;
      font-family:var(--mono);font-size:13px}
button{background:#233040;color:var(--fg);border:1px solid #2f3f52;
       border-radius:6px;padding:5px 11px;font-size:13px;cursor:pointer}
button:hover{background:#2b3b4e}
button.primary{background:#1f4e79;border-color:#2a6ba3}
button.stop{background:#3a2020;border-color:#5a2b2b}
button.stop:hover{background:#4a2626}
button:active{transform:translateY(1px)}
.charts{grid-area:charts;padding:10px 12px 4px}
.chartbox{margin-bottom:10px}
.chartbox h3{margin:0 0 4px;font-size:12px;font-weight:500;color:var(--dim);
             display:flex;gap:12px;align-items:center}
.chartbox h3 em{font-style:normal;font-family:var(--mono);color:var(--fg)}
canvas{width:100%;height:150px;display:block}
.cmd{grid-area:cmd;padding:12px 14px}
.cmd h3{margin:0 0 8px;font-size:12px;font-weight:500;color:var(--dim)}
.cmdrow{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px}
.cmdrow input[type=text]{flex:1;min-width:130px;background:#0c1117;color:var(--fg);
      border:1px solid var(--line);border-radius:6px;padding:6px 9px;
      font-family:var(--mono);font-size:13px}
.hint{color:#6b7885;font-size:11.5px;font-family:var(--mono);line-height:1.7}
.log{grid-area:log;padding:8px 12px;max-height:190px;overflow:auto}
.log div{font-family:var(--mono);font-size:12px;color:#93a1af;padding:1px 0;
         white-space:pre-wrap;word-break:break-all}
.log div.warn{color:var(--warn)} .log div.err{color:var(--err)}
.log div .ts{color:#5b6875;margin-right:8px}
</style></head><body>

<header>
  <div class="brand">FOC 调试台<span>PC · CAN · F103 · 485 · F407</span></div>
  <div class="chips">
    <span class="chip" id="chipDev"><i class="dot"></i>适配器 <b>--</b></span>
    <span class="chip" id="chipCan"><i class="dot"></i>CAN/F103 <b>--</b></span>
    <span class="chip" id="chip485"><i class="dot"></i>485/F407 <b>--</b></span>
    <span class="stat" id="health">loop --</span>
    <span class="stat" id="stat">--</span>
  </div>
</header>

<main>
  <section class="axes">
    <section class="axis a" id="cardA">
      <div class="axhead"><span class="axname">A 轴</span>
        <span class="mode" id="modeA">--</span></div>
      <div class="speed"><span class="v" id="velA">0.000</span>
        <span class="u">rad/s</span><span class="rpm" id="rpmA">0 rpm</span></div>
      <div class="kv">电压 <b id="uqA">0.00</b> V · 位置 <b id="posA">0.000</b> rad</div>
      <div class="tags" id="tagsA"></div>
      <div class="ctrl">
        <input type="number" id="inA" value="3" step="0.1">
        <button class="primary" onclick="runAxis('A')">运行</button>
        <button onclick="posAxis('A')">位置</button>
        <button class="stop" onclick="stopAxis('A')">停止</button>
      </div>
    </section>

    <section class="axis b" id="cardB">
      <div class="axhead"><span class="axname">B 轴</span>
        <span class="mode" id="modeB">--</span></div>
      <div class="speed"><span class="v" id="velB">0.000</span>
        <span class="u">rad/s</span><span class="rpm" id="rpmB">0 rpm</span></div>
      <div class="kv">电压 <b id="uqB">0.00</b> V · 位置 <b id="posB">0.000</b> rad</div>
      <div class="tags" id="tagsB"></div>
      <div class="ctrl">
        <input type="number" id="inB" value="3" step="0.1">
        <button class="primary" onclick="runAxis('B')">运行</button>
        <button onclick="posAxis('B')">位置</button>
        <button class="stop" onclick="stopAxis('B')">停止</button>
      </div>
    </section>
  </section>

  <section class="charts">
    <div class="chartbox"><h3>转速 rad/s <em id="lgVel"></em></h3>
      <canvas id="cVel"></canvas></div>
    <div class="chartbox"><h3>Uq 电压 V <em id="lgUq"></em></h3>
      <canvas id="cUq"></canvas></div>
  </section>

  <section class="cmd">
    <h3>命令（也可以直接打字）</h3>
    <div class="cmdrow">
      <button onclick="syncAxis('A','B')">A 跟随 B</button>
      <button onclick="syncAxis('B','A')">B 跟随 A</button>
      <button class="stop" onclick="stopAxis('A');stopAxis('B')">全部停止</button>
    </div>
    <div class="cmdrow">
      <input type="text" id="cmdText" placeholder="R A 3   /   S   /   P A 1.57   /   Y A B"
             onkeydown="if(event.key==='Enter')sendText()">
      <button onclick="sendText()">发送</button>
    </div>
    <div class="hint">
      R A 3 &nbsp;运行 3 rad/s（负=反转）<br>
      S / S A &nbsp;停止（撤压，不锁定）<br>
      P A 1.57 &nbsp;位置模式（须先停止）<br>
      Y A B &nbsp;A 跟随 B &nbsp;·&nbsp; Y OFF 退出<br>
      W 0x10 1 &nbsp;直接写保持寄存器
    </div>
  </section>

  <section class="log" id="log"></section>
</main>

<script>
"use strict";
const MAXAGE = 20000;            // 波形窗口 20 秒
const hist = {
  velA:[], velB:[], uqA:[], uqB:[]
};
let lastTele = 0, fps = {t:0, n:0};

// ---------------- SSE ----------------
function connect(){
  const es = new EventSource("/api/stream");
  es.onmessage = e => { try { onEvent(JSON.parse(e.data)); } catch(_){} };
  es.onerror = () => { /* EventSource 自己会重连 */ };
}
connect();

function onEvent(o){
  if (o.t === "tele") return onTele(o);
  if (o.t === "stats") return onStats(o);
  if (o.t === "log") return log(o.msg, o.level);
}

function num(v, d){ return (v===undefined||v===null||isNaN(v)) ? "--" : v.toFixed(d); }

function onTele(o){
  const now = o.ts || Date.now()/1000;
  push("velA", now, o.a.vel); push("velB", now, o.b.vel);
  push("uqA", now, o.a.uq);   push("uqB", now, o.b.uq);
  setAxis("A", o.a); setAxis("B", o.b);
  // 主循环频率是"控制环还在不在转"的宏观指标；它 300ms 才更新一次，
  // 所以只在变化时写 DOM，避免每帧无谓重排。
  const h = document.getElementById("health");
  const txt = "loop " + o.common.loop_khz + " kHz";
  if (h.textContent !== txt) h.textContent = txt;
  window.__last = o;
}

function push(k, t, v){
  const a = hist[k];
  a.push([t, v]);
  const cut = t - MAXAGE/1000;
  while (a.length && a[0][0] < cut) a.shift();
}

function setAxis(ax, d){
  document.getElementById("mode"+ax).textContent = d.mode_name;
  document.getElementById("mode"+ax).className = "mode " + d.mode_name;
  document.getElementById("vel"+ax).textContent = num(d.vel, 3);
  document.getElementById("rpm"+ax).textContent = num(d.vel*9.5493, 0) + " rpm";
  document.getElementById("uq"+ax).textContent = num(d.uq, 2);
  document.getElementById("pos"+ax).textContent = num(d.pos, 3);

  const tags = [];
  tags.push(tag(d.armed, "已武装"));
  tags.push(tag(d.enc_live, "编码器"));
  if (d.pos_valid) tags.push(tag(true, "位置有效"));
  if (d.arrived) tags.push(tag(true, "到位"));
  if (d.trip) tags.push(tag(true, "保护动作", "err"));
  document.getElementById("tags"+ax).innerHTML = tags.join("");
}

function tag(on, text, cls){
  const c = cls === "err" ? "tag on" : (on ? "tag on" : "tag off");
  return '<span class="' + (on?c:"tag off") + '">' + text + '</span>';
}

function onStats(o){
  const d = o.diag || {};
  chip("chipDev", d.dev_ok, d.dev_ok ? "正常" :
       ("掉线" + (d.dev_err ? "" : "")), d.dev_err);
  chip("chipCan", d.can_ok, d.can_ok ?
       (d.gw_uptime_s!==null ? "up " + fmtDur(d.gw_uptime_s) : "正常") :
       (d.gw_age_s!==null ? "无帧 " + d.gw_age_s + "s" : "无帧"));
  chip("chip485", d.slave, d.slave ? "在线" : (d.reason || "无应答"));
  document.getElementById("stat").textContent =
    "事务 " + o.ok + "/" + (o.ok+o.fail) + " · 成功 " + o.rate.toFixed(1) + "%" +
    " · 延迟 " + o.lat.toFixed(1) + "ms (p50 " + o.p50.toFixed(1) + ")";
}

function chip(id, ok, text, title){
  const el = document.getElementById(id);
  el.className = "chip " + (ok ? "on" : "bad");
  el.querySelector("b").textContent = text;
  if (title) el.title = title;
}

function fmtDur(s){
  s = Math.floor(s);
  if (s < 60) return s + "s";
  if (s < 3600) return Math.floor(s/60) + "m" + (s%60) + "s";
  return Math.floor(s/3600) + "h" + Math.floor((s%3600)/60) + "m";
}

function log(msg, level){
  const box = document.getElementById("log");
  const d = document.createElement("div");
  if (level === "warn" || level === "err") d.className = level;
  const t = new Date().toLocaleTimeString("zh-CN", {hour12:false});
  d.innerHTML = '<span class="ts">' + t + '</span>' +
                String(msg).replace(/&/g,"&amp;").replace(/</g,"&lt;");
  box.appendChild(d);
  while (box.children.length > 120) box.removeChild(box.firstChild);
  box.scrollTop = box.scrollHeight;
}

// ---------------- 命令 ----------------
async function post(obj){
  try {
    const r = await fetch("/api/cmd", {method:"POST",
      headers:{"Content-Type":"application/json"}, body:JSON.stringify(obj)});
    const j = await r.json();
  } catch(e){ log("命令发送失败: " + e, "err"); }
}
function runAxis(ax){
  const v = parseFloat(document.getElementById("in"+ax).value) || 0;
  post({op:"set_axis", axis:ax, mode:1, vel:v});
}
function posAxis(ax){
  const v = parseFloat(document.getElementById("in"+ax).value) || 0;
  post({op:"set_axis", axis:ax, mode:2, pos:v});
}
function stopAxis(ax){ post({op:"set_axis", axis:ax, mode:0}); }
function syncAxis(slave, master){
  post({op:"set_axis", axis:slave, mode:3, master:(master==="A"?0:1)});
}
function sendText(){
  const el = document.getElementById("cmdText");
  const t = el.value.trim();
  if (!t) return;
  post({op:"text", text:t});
  el.value = "";
}

// ---------------- 波形 ----------------
function draw(canvasId, keys, colors, unit, dec){
  const cv = document.getElementById(canvasId);
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w*dpr) || cv.height !== Math.round(h*dpr)){
    cv.width = Math.round(w*dpr); cv.height = Math.round(h*dpr);
  }
  const g = cv.getContext("2d");
  g.setTransform(dpr,0,0,dpr,0,0);
  g.clearRect(0,0,w,h);

  const padL = 46, padR = 8, padT = 8, padB = 16;
  const iw = w-padL-padR, ih = h-padT-padB;

  // 统一 y 范围（多序列共用，才能直接比大小）
  let lo = Infinity, hi = -Infinity;
  for (const k of keys) for (const p of hist[k]){ if(p[1]<lo)lo=p[1]; if(p[1]>hi)hi=p[1]; }
  if (!isFinite(lo)){ lo = -1; hi = 1; }
  if (hi - lo < 1e-3){ hi = lo + 1; }
  const span = Math.max(hi-lo, Math.abs(hi)*0.2, 0.5);
  const mid = (hi+lo)/2;
  lo = mid - span/2; hi = mid + span/2;

  const now = Date.now()/1000;
  const t1 = now, t0 = now - MAXAGE/1000;
  const X = t => padL + (t-t0)/(t1-t0)*iw;
  const Y = v => padT + (1-(v-lo)/(hi-lo))*ih;

  // 网格 + y 轴刻度
  g.strokeStyle = "#222c37"; g.lineWidth = 1;
  g.fillStyle = "#6b7885"; g.font = "11px Cascadia Mono,Consolas,monospace";
  g.textAlign = "right"; g.textBaseline = "middle";
  for (let i=0;i<=4;i++){
    const v = lo + (hi-lo)*i/4, y = Y(v);
    g.beginPath(); g.moveTo(padL, y); g.lineTo(w-padR, y); g.stroke();
    g.fillText(v.toFixed(dec), padL-6, y);
  }
  // 零线
  if (lo < 0 && hi > 0){
    g.strokeStyle = "#33414f"; g.beginPath();
    g.moveTo(padL, Y(0)); g.lineTo(w-padR, Y(0)); g.stroke();
  }

  keys.forEach((k, idx) => {
    const arr = hist[k];
    if (arr.length < 2) return;
    g.strokeStyle = colors[idx]; g.lineWidth = 1.6;
    g.beginPath();
    // 抽稀：最多约 500 个点
    const step = Math.max(1, Math.floor(arr.length/500));
    let started = false;
    for (let i=0;i<arr.length;i+=step){
      const p = arr[i];
      if (p[0] < t0) continue;
      const x = X(p[0]), y = Y(p[1]);
      if (!started){ g.moveTo(x,y); started = true; } else g.lineTo(x,y);
    }
    g.stroke();
  });
}

function labels(){
  const o = window.__last;
  if (!o) return;
  document.getElementById("lgVel").textContent =
    "A " + o.a.vel.toFixed(2) + "  B " + o.b.vel.toFixed(2);
  document.getElementById("lgUq").textContent =
    "A " + o.a.uq.toFixed(2) + "  B " + o.b.uq.toFixed(2);
}

let lastDraw = 0;
function loop(ts){
  if (ts - lastDraw > 33){          // ~30fps，够看，CPU 也低
    lastDraw = ts;
    draw("cVel", ["velA","velB"], ["#4aa8ff","#ffb04a"], "rad/s", 2);
    draw("cUq",  ["uqA","uqB"],   ["#4aa8ff","#ffb04a"], "V", 2);
    labels();
  }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

log("界面已就绪，等待遥测…", "info");
</script>
</body></html>
"""


# =============================================================================
#  main
# =============================================================================
def publish_url(url, name="foc_debug.url"):
    """把真实监听地址写进 .bat 指定（或脚本旁）的文件，由 .bat 用 start 打开。

    ★ 本机实测 python 里的 webbrowser.open / os.startfile 会"返回成功但
      浏览器根本不起"，所以开浏览器这件事交给 .bat；这里只负责把**实际**
      端口告诉它 —— pick_port() 会在 8770 被占时顺延到 8771、8772…
    """
    try:
        p = os.environ.get("FOC_UI_URL_FILE")
        if not p:
            p = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
        with open(p, "w", encoding="utf-8") as f:
            f.write(url)
    except Exception as e:
        print("  [warn] 写 URL 通知文件失败: %s" % e)


def pick_port(preferred=8770):
    for p in range(preferred, preferred + 12):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", p))
                return p
            except OSError:
                continue
    raise RuntimeError("找不到可用的本地端口")


def main():
    ap = argparse.ArgumentParser(description="FOC 调试台（单文件 GUI）")
    ap.add_argument("--sim", action="store_true", help="没有硬件时用模拟数据")
    ap.add_argument("--port", type=int, default=8770, help="本地 HTTP 端口")
    ap.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    args = ap.parse_args()

    try:
        bus = SimBus() if args.sim else CanBus()
    except Exception as e:
        print("[ERROR] %s" % e)
        return 2

    gw = Gateway(bus, HUB.publish)
    poller = Poller(bus, gw)
    cmd = Commander(gw, poller)

    if not args.sim:
        try:
            bus.open()
        except Exception as e:
            # 适配器没插不算致命：轮询线程会自己重试，页面会显示"适配器掉线"
            print("[WARN] CAN 适配器未就绪: %s" % e)

    STATE["hello"] = {"t": "log", "level": "info", "msg": "已连接调试台"}

    def handle(req):
        op = req.get("op")
        if op == "set_axis":
            return cmd.set_axis(req.get("axis", "A"), int(req.get("mode", 0)),
                                float(req.get("vel", 0.0)),
                                float(req.get("pos", 0.0)),
                                int(req.get("master", 0)))
        if op == "text":
            return cmd.text(req.get("text", ""))
        if op == "write_reg":
            return cmd.write_reg(int(req.get("reg", 0)), int(req.get("val", 0)))
        return False, "unknown op"

    def tick_loop():
        """已废弃：命令队列现在由 Poller 作为唯一发起者推进。

        保留这个空函数是为了让 main 里的调用点不用改 —— 见 Commander 的
        "本类不自己发事务"注释：两个发起者会互相饿死。
        """
        return

    STATE["cmd"] = handle
    poller.cmd_queue = cmd.q          # ★ 把队列交给唯一的发起者
    poller.start()

    port = pick_port(args.port)
    url = "http://127.0.0.1:%d/" % port
    httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(PAGE))

    print("=" * 62)
    print(" FOC 调试台   %s" % ("（模拟模式 --sim）" if args.sim else "（真实硬件）"))
    print(" 打开: %s" % url)
    print(" 链路: PC -CAN 500k-> F103 -RS485 115200-> F407 FOC x2")
    print(" 提示: 页面关掉再双击 启动调试.bat 即可；命令可直接打字")
    print("=" * 62)

    publish_url(url)                     # 由 .bat 负责把浏览器拉起来
    if not args.no_browser:
        # 直接双击 .py 时走这条路（大概率不生效，见 publish_url 的注释）
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        poller.stop()
        try:
            bus.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
