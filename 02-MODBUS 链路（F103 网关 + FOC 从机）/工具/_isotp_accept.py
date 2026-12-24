# -*- coding: utf-8 -*-
r"""ISO-TP 传输层一致性测试（ISO 15765-2）—— PC 侧，必须 32 位 Python。

    D:\yingyong\MDK\配置文件\CAN\_tools\py32\python.exe _isotp_accept.py

和另外两份脚本的分工
--------------------
    gw_client.py     11 条点测，看"功能通不通"
    _mb_accept.py    移植验收：功能码 / 异常码 / 边界 / 突发 / 掉线恢复
    _isotp_accept.py ← 本文件：只测【传输层】。功能通不通已经有人管了，
                     这里专抓换协议最容易出的两类事：

                       1) 数据悄悄错位（不报错，status 还是 OK）
                       2) 通道卡死到下次上电（前一条没发完，后面全哑）

为什么这些必须在传输层测
------------------------
    _mb_accept.py 虽然按 ISO-TP 收包，但它不校验连续帧序号、不量 STmin、
    不测 FC 溢出 / 半包放弃 / 错序号。而缺一帧、乱一帧、多一帧的后果
    全都长一个样：拼出来的包长度还是对的，内容错几位，寄存器值看着"像真的"。

覆盖的 12 条判据
----------------
    1  单帧        PING 应答必须是 1 帧、DLC = 1+4、PCI = 0x04
    2  SF/FF 边界  包长 6 → 必须 SF；包长 8 → 必须 FF+1CF（CF 只带 2 字节）
    3  总长一致    首帧给的 12 位总长 == 实际收齐字节数
    4  序号连续    连续帧 SN 必须 1,2,...,F,0,1 连续回绕（读 64 个 = 19 帧）
    5  STmin 双向  FC 写 STmin=0 -> 19 帧 < 100ms；写 STmin=10 -> >= 150ms
    6  流控听话    FC 里 BS/STmin 是什么就按什么发 CF，WRITE_BLOCK 端到端对
    7  FC 溢出     FF 声明 300 字节（> 网关 256 上限）→ 必须回 FC 0x32
    8  半包放弃    FF 之后不发 CF → 网关 1s 超时作废，之后 PING 仍秒回
    9  错序号      CF 用 SN=7 → 整包作废，不能吐出半截应答
    10 旧协议已死  8 字节裸帧（无 PCI）必须被丢弃，不能"两种协议并存"
    11 应答头一致  seq/cmd/len 三个字段逐一核对（读 1..16 个）
    12 状态帧不断  多帧应答期间 0x180 仍按 1s 到达

判据为什么这么写（踩过的坑）
----------------------------
    · "收到过哪些片"不能当判据：缺片处会被 0 填满，长度照样够。
      ISO-TP 有强制序号，所以判"收齐"只看 len(buf) >= total + SN 连续。
    · 突发/流水线【不在本文件测】：网关只有一组应答缓冲，前一条连续帧还在
      发的时候来新请求会被丢掉（gw_stats.can_tx_evict++），这是设计限制，
      _mb_accept.py 的第 9 段已经把它记成 KNOWN。
"""
from __future__ import print_function

import argparse
import ctypes
import ctypes.wintypes as wt
import os
import sys
import time

# =============================================================================
#  协议常量（与 程序\F103 网关\User\gw\gw_proto.h 一致）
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
CMD_WRITE_BLOCK = 7

ST_NAME = {0: "OK", 1: "BADCMD", 2: "BADLEN", 3: "485_TIMEOUT",
           4: "485_CRC", 5: "MB_EXCEPTION", 6: "BUSY", 7: "485_ERROR"}

PATTERN_FOC = 0xF0C0

PCI_SF, PCI_FF, PCI_CF, PCI_FC = 0x00, 0x10, 0x20, 0x30
FC_CTS, FC_WT, FC_OVFLW = 0, 1, 2
MAX_SF_PAYLOAD = 7
ISOTP_MAX_MSG_LEN = 256        # 网关 isotp.h 里的上限

DEV = 4                        # VCI_USBCAN2 / CANalyst-II
DLL_CANDIDATES = (
    r"D:\yingyong\CANalyst",
    r"D:\yingyong\MDK\配置文件\CANalyst",
    r"D:\yingyong\MDK\配置文件\MODBUS\F103 网关\Tools",
)


def iso_frames(pkt_len):
    """一条应答包要几帧发完：首帧 6 字节 + 每连续帧 7 字节。"""
    if pkt_len <= MAX_SF_PAYLOAD:
        return 1
    return 1 + (pkt_len - 6 + 6) // 7


def load_dll():
    for d in DLL_CANDIDATES:
        p = os.path.join(d, "ControlCAN.dll")
        if os.path.isfile(p):
            try:
                os.add_dll_directory(d)
            except (AttributeError, OSError):
                pass
            return p
    raise SystemExit("ControlCAN.dll 找不到（这个 DLL 是 x86，必须 32 位 Python）")


class Cfg(ctypes.Structure):
    _fields_ = [("AccCode", wt.DWORD), ("AccMask", wt.DWORD),
                ("Reserved", wt.DWORD), ("Filter", ctypes.c_ubyte),
                ("T0", ctypes.c_ubyte), ("T1", ctypes.c_ubyte),
                ("Mode", ctypes.c_ubyte)]


class Obj(ctypes.Structure):
    _fields_ = [("ID", wt.UINT), ("TS", wt.UINT), ("TF", ctypes.c_ubyte),
                ("ST", ctypes.c_ubyte), ("RF", ctypes.c_ubyte),
                ("EF", ctypes.c_ubyte), ("DL", ctypes.c_ubyte),
                ("D", ctypes.c_ubyte * 8), ("R", ctypes.c_ubyte * 3)]


class Status(ctypes.Structure):
    _fields_ = [("ErrInterrupt", wt.UINT), ("regMode", wt.UINT),
                ("regStatus", wt.UINT), ("regALCapture", wt.UINT),
                ("regECCapture", wt.UINT), ("regEWLimit", wt.UINT),
                ("regRECounter", wt.UINT), ("regTECounter", wt.UINT),
                ("Reserved", wt.UINT)]


# =============================================================================
#  总线
# =============================================================================
class Bus(object):
    def __init__(self):
        self.dll = ctypes.WinDLL(load_dll())
        if self.dll.VCI_OpenDevice(DEV, 0, 0) != 1:
            raise SystemExit("VCI_OpenDevice 失败（CANalyst-II 被占用 / 没插？）")
        c = Cfg()
        c.AccCode, c.AccMask, c.Filter = 0, 0xFFFFFFFF, 1
        c.T0, c.T1, c.Mode = 0x00, 0x1C, 0        # 0x1C = 500 kbps
        if self.dll.VCI_InitCAN(DEV, 0, 0, ctypes.byref(c)) != 1:
            raise SystemExit("VCI_InitCAN 失败")
        if self.dll.VCI_StartCAN(DEV, 0, 0) != 1:
            raise SystemExit("VCI_StartCAN 失败")
        time.sleep(0.2)
        self.buf = (Obj * 2000)()
        self.seq = 0x40
        # 0x180 到帧时间戳：所有测试都从 recv() 取帧，所以统计放在 recv 里，
        # 不会被"某一笔事务把状态帧一起读走"骗过去。
        self.status_ts = []

    def close(self):
        try:
            self.dll.VCI_CloseDevice(DEV, 0)
        except Exception:
            pass

    def tec_rec(self):
        st = Status()
        if self.dll.VCI_ReadCANStatus(DEV, 0, 0, ctypes.byref(st)) == 1:
            return st.regTECounter, st.regRECounter
        return None, None

    def send(self, can_id, data):
        o = Obj()
        o.ID = can_id
        o.EF = 1                       # 扩展帧
        o.ST = 1                       # 单次发送
        o.DL = min(len(data), 8)
        for i, b in enumerate(data[:8]):
            o.D[i] = b
        return self.dll.VCI_Transmit(DEV, 0, 0, ctypes.byref(o), 1) == 1

    def recv(self, wait_ms=5):
        n = self.dll.VCI_Receive(DEV, 0, 0, ctypes.byref(self.buf), 2000, wait_ms)
        out = []
        now = time.time()
        for i in range(max(0, n)):
            o = self.buf[i]
            if o.ID == GW_ID_STATUS:
                self.status_ts.append(now)      # ★ 源头记账，见 __init__ 的说明
            out.append((o.ID, bytes(o.D[j] for j in range(o.DL))))
        return out

    def drain(self, ms=120):
        t0 = time.time()
        while (time.time() - t0) * 1000 < ms:
            self.recv(5)

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        if self.seq == 0:
            self.seq = 1
        return self.seq


# =============================================================================
#  ISO-TP 收包（带 PCI / 总长 / 序号校验）
# =============================================================================
class Pkt(object):
    __slots__ = ("data", "frames", "sns", "total", "err", "elapsed",
                 "first_pci", "first_dlc", "cf_dlcs")

    def __init__(self):
        self.data = None
        self.frames = 0
        self.sns = []
        self.total = None
        self.err = None
        self.elapsed = 0.0
        self.first_pci = None
        self.first_dlc = 0
        self.cf_dlcs = []

    def __repr__(self):
        return ("Pkt(data=%s, frames=%d, sns=%s, total=%s, err=%s)"
                % (self.data.hex(" ") if self.data else None,
                   self.frames, self.sns, self.total, self.err))


def collect(bus, seq, timeout_s=1.5, fc_reply=True, fc_stmin=0):
    """收一条应答包。返回 Pkt；err 非 None 表示传输层判失败。

    fc_reply=True 时，收到首帧立刻回 FC(CTS, BS=0, STmin=fc_stmin)。

    ★ fc_stmin 是【我们】规定的 Sender 帧间隔 —— ISO-TP 里 STmin 由接收方
      在 FC 里给，发送方照着做。网关 isotp_feed_can_frame() 的 FC 分支就是
      `tx_stmin = data[2]`，所以改这个值能直接量出它到底听不听话。
    """
    p = Pkt()
    buf = bytearray()
    total = None
    t0 = time.time()
    last_sn = None

    while time.time() - t0 < timeout_s:
        for cid, d in bus.recv(5):
            if cid != GW_ID_RESPONSE or len(d) < 1:
                continue
            pci = d[0] & 0xF0

            if pci == PCI_SF:
                n = d[0] & 0x0F
                if n < 1 or len(d) < 1 + n:
                    p.frames += 1
                    p.err = "SF 声明长度 %d 但只收到 %d 字节" % (n, len(d) - 1)
                    p.elapsed = time.time() - t0
                    return p
                p.frames += 1
                p.first_pci = PCI_SF
                p.first_dlc = len(d)
                p.data = bytes(d[1:1 + n])
                p.total = n
                p.elapsed = time.time() - t0
                return p

            if pci == PCI_FF:
                if len(d) < 8:
                    p.frames += 1
                    p.err = "FF 只有 %d 字节（必须 8）" % len(d)
                    p.elapsed = time.time() - t0
                    return p
                p.frames += 1
                p.first_pci = PCI_FF
                p.first_dlc = len(d)
                total = ((d[0] & 0x0F) << 8) | d[1]
                p.total = total
                buf = bytearray(d[2:8])
                if fc_reply:
                    bus.send(GW_ID_REQUEST,
                             bytes([PCI_FC | FC_CTS, 0, fc_stmin]))
                continue

            if pci == PCI_CF:
                if total is None:
                    continue                       # 没有首帧的连续帧，丢掉
                p.frames += 1
                sn = d[0] & 0x0F
                want = 1 if last_sn is None else ((last_sn + 1) & 0x0F)
                p.sns.append(sn)
                p.cf_dlcs.append(len(d))
                if sn != want:
                    p.err = "连续帧序号断：期望 %X 收到 %X（第 %d 帧）" % (
                        want, sn, p.frames)
                    p.elapsed = time.time() - t0
                    return p
                last_sn = sn
                buf.extend(d[1:8])
                if len(buf) >= total:
                    pkt = bytes(buf[:total])
                    if pkt and pkt[0] != seq:
                        # 不是这一笔的应答（超时重发的残留），丢掉重来
                        buf, total, last_sn = bytearray(), None, None
                        p.sns, p.frames = [], 0
                        continue
                    p.data = pkt
                    p.elapsed = time.time() - t0
                    if len(p.data) != total:
                        p.err = "总长不符：首帧说 %d，实际 %d" % (total, len(p.data))
                    return p
                continue

            if pci == PCI_FC:
                # 网关发给 PC 的流控帧（针对 PC 发的首帧请求），这里不算应答
                p.frames += 1
                continue

    if total is not None:
        p.err = "多帧未收齐（%d/%d 字节，收到 %d 帧）" % (len(buf), total, p.frames)
    p.elapsed = time.time() - t0
    return p


def xfer(bus, cmd, reg=0, arg=0, slave=0, timeout_s=1.5):
    """发一条 7 字节单帧请求，收一条应答。返回 (seq, Pkt)。"""
    seq = bus.next_seq()
    payload = bytes([seq & 0xFF, cmd & 0xFF,
                     reg & 0xFF, (reg >> 8) & 0xFF,
                     arg & 0xFF, (arg >> 8) & 0xFF,
                     slave & 0xFF])
    bus.send(GW_ID_REQUEST, bytes([PCI_SF | len(payload)]) + payload)
    return seq, collect(bus, seq, timeout_s)


def status_of(p):
    """从 Pkt 里取 (status, data)；无应答返回 (None, None)。"""
    if p.data is None or len(p.data) < 4:
        return None, None
    return p.data[1], p.data[4:4 + p.data[3]]


def regs_of(data):
    return [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]


# =============================================================================
#  结果记账
# =============================================================================
class Results(object):
    def __init__(self):
        self.passed = 0
        self.failed = 0
        self.fails = []

    def check(self, name, ok, detail=""):
        if ok:
            self.passed += 1
            print("  [PASS] %-46s %s" % (name, detail))
        else:
            self.failed += 1
            self.fails.append(name)
            print("  [FAIL] %-46s %s" % (name, detail))
        return ok

    def note(self, text):
        print("         " + text)

    def summary(self):
        print("\n" + "=" * 70)
        print("  RESULT: PASS %d / FAIL %d" % (self.passed, self.failed))
        for f in self.fails:
            print("    - %s" % f)
        print("=" * 70)
        return 0 if self.failed == 0 else 1


# =============================================================================
#  各段测试
# =============================================================================
def t_alive(bus, R):
    """先确认网关在总线上，否则后面全是"无应答"看不出信息。"""
    print("\n--- 0. 网关在线 ---")
    n = 0
    t0 = time.time()
    while time.time() - t0 < 2.2:
        for cid, d in bus.recv(20):
            if cid == GW_ID_STATUS and len(d) >= 8:
                n += 1
    if not R.check("2.2s 内收到 0x180", n > 0, "%d 帧" % n):
        print("\n  ★ 网关不在总线上，后面的判据全部无意义，停在这里。")
        return False
    tec, rec = bus.tec_rec()
    R.note("适配器 TEC=%s REC=%s（>0 只说明开机以来有帧没被 ACK）" % (tec, rec))
    return True


def t_single_frame(bus, R):
    print("\n--- 1. 单帧下发 / 单帧应答 ---")
    seq, p = xfer(bus, CMD_PING)
    st, data = status_of(p)
    R.check("PING 有应答", p.data is not None, p.err or "")
    R.check("应答是单帧（PCI 高 4 位 = 0）", p.first_pci == PCI_SF,
            "first_pci=0x%02X" % (p.first_pci or 0))
    R.check("帧数正好 1（短应答不该拆）", p.frames == 1, "frames=%d" % p.frames)
    if p.data:
        R.check("DLC = 1 + 4 = 5", p.first_dlc == 5, "DLC=%d" % p.first_dlc)
        R.check("seq 原样带回", p.data[0] == seq,
                "发 %02X 收 %02X" % (seq, p.data[0]))
        R.check("status=OK", st == 0, ST_NAME.get(st, "?"))
        R.check("cmd 回显=4(PING)", p.data[2] == CMD_PING, "cmd=%d" % p.data[2])
        R.check("len=0（PING 无数据）", p.data[3] == 0, "len=%d" % p.data[3])


def t_sf_ff_boundary(bus, R):
    """SF 最多装 7 字节应用数据：包长 7 走 SF，包长 8 必须走 FF+CF。

    应答包 = 4 字节头 + 2×寄存器数，所以 1 个寄存器 = 6 字节（SF），
    2 个 = 8 字节（FF + 1 个只带 2 字节的 CF）。这是整个协议最窄的一处
    边界，off-by-one 就错在这里，而且错了也"看起来能读到值"。
    """
    print("\n--- 2. SF / FF 边界（包长 6 vs 8）---")
    _, p1 = xfer(bus, CMD_READ, 0x0000, 1)
    st1, d1 = status_of(p1)
    R.check("读 1 个：包长 6 -> 单帧", p1.first_pci == PCI_SF and p1.total == 6,
            "pci=0x%02X total=%s" % (p1.first_pci or 0, p1.total))
    R.check("读 1 个：收齐 1 帧", p1.frames == 1, "frames=%d" % p1.frames)

    _, p2 = xfer(bus, CMD_READ, 0x0000, 2)
    st2, d2 = status_of(p2)
    R.check("读 2 个：包长 8 -> 首帧", p2.first_pci == PCI_FF and p2.total == 8,
            "pci=0x%02X total=%s" % (p2.first_pci or 0, p2.total))
    R.check("读 2 个：1 首帧 + 1 连续帧", p2.frames == 2, "frames=%d" % p2.frames)
    R.check("尾帧只带 2 字节（DLC=3，不补零到 8）",
            p2.cf_dlcs == [3], "cf_dlcs=%s" % p2.cf_dlcs)
    if d1 and d2:
        _, p3 = xfer(bus, CMD_READ, 0x0001, 1)
        d3 = status_of(p3)[1] or b"\0\0"
        R.check("两条读到的第一个寄存器一致（拼包没错位）",
                regs_of(d1)[0] == regs_of(d2)[0],
                "0x%04X vs 0x%04X" % (regs_of(d1)[0], regs_of(d2)[0]))
        R.check("读 2 个的第 2 个值 = 单独读 0x0001",
                regs_of(d2)[1] == regs_of(d3)[0],
                "0x%04X vs 0x%04X" % (regs_of(d2)[1], regs_of(d3)[0]))


def t_long_seq(bus, R):
    """读 64 个寄存器 = 128 字节数据 = 132 字节包 = 19 帧，序号要回绕一次半。

    序号 1..15 之后必须回到 0 再 1 —— 这里写错（比如 &0x07 或不清零）的
    症状是"读大块偶尔整包作废"，小包永远测不出来。
    """
    print("\n--- 3. 大包：132 字节 / 19 帧 / 序号回绕 ---")
    _, p = xfer(bus, CMD_READ, 0x0000, 64, timeout_s=2.0)
    st, data = status_of(p)
    if not R.check("读 64 个收齐", p.data is not None and p.err is None,
                   p.err or "frames=%d total=%s" % (p.frames, p.total)):
        return
    R.check("首帧总长 = 132", p.total == 132, "total=%d" % p.total)
    R.check("帧数 = 1 + 18 = 19", p.frames == 19, "frames=%d" % p.frames)
    R.check("数据长度 = 128（len 字段说的是 128）", len(data) == 128,
            "len(data)=%d" % len(data))
    want = [((i + 1) & 0x0F) for i in range(18)]
    R.check("连续帧序号 1..F,0,1,2 严格连续", p.sns == want,
            "sns=%s" % (" ".join("%X" % s for s in p.sns)))
    r = regs_of(data)
    R.check("pattern 锚点在（0xF0C0）", r[0] == PATTERN_FOC, "0x%04X" % r[0])
    R.check("version 在（0x0200）", r[1] == 0x0200, "0x%04X" % r[1])
    R.check("status=OK", st == 0, ST_NAME.get(st, "?"))


def t_stmin(bus, R):
    """STmin 是【接收方说了算】：PC 在 FC 里写多少，网关发连续帧就得隔多久。

    两个方向都要量：
      · 我们回 STmin=0  -> 网关应尽量快（19 帧不该拖到 100ms 以上）
      · 我们回 STmin=10 -> 18 个连续帧至少要 ~180ms
    只量一个方向会得出错误结论：比如只量 STmin=0 那次，会以为"网关无视
    STmin"；只量 STmin=10 那次，又看不出"STmin=0 时是不是真的快"。
    """
    print("\n--- 4. STmin 双向（接收方在 FC 里规定的间隔）---")

    # ---- 4a) 我们规定 STmin=0：应全速发 ----
    t0 = time.time()
    seq = bus.next_seq()
    payload = bytes([seq, CMD_READ, 0, 0, 64, 0, 0])
    bus.send(GW_ID_REQUEST, bytes([PCI_SF | len(payload)]) + payload)
    p = collect(bus, seq, 2.0, fc_stmin=0)
    fast = (time.time() - t0) * 1000.0
    if not R.check("64 个寄存器收齐（STmin=0 记时）",
                   p.data is not None and p.frames == 19, p.err or ""):
        return
    R.note("FC(STmin=0)：整笔 %.0f ms（纯 CAN 段 %.0f ms）"
           % (fast, p.elapsed * 1000.0))
    R.check("STmin=0 时全速发（19 帧 < 100ms）", fast < 100.0, "%.0fms" % fast)

    # ---- 4b) 我们规定 STmin=10：必须按 10ms 间隔 ----
    seq = bus.next_seq()
    payload = bytes([seq, CMD_READ, 0, 0, 64, 0, 0])
    bus.send(GW_ID_REQUEST, bytes([PCI_SF | len(payload)]) + payload)
    t0 = time.time()
    p = collect(bus, seq, 2.5, fc_stmin=10)
    slow = (time.time() - t0) * 1000.0
    if not R.check("64 个寄存器收齐（STmin=10 记时）",
                   p.data is not None and p.frames == 19, p.err or ""):
        return
    R.note("FC(STmin=10)：整笔 %.0f ms（纯 CAN 段 %.0f ms，18 个连续帧 × 10ms ≈ 180）"
           % (slow, p.elapsed * 1000.0))
    R.check("STmin=10 时按间隔发（>= 150ms）", slow >= 150.0, "%.0fms" % slow)
    R.check("STmin=10 时没被拖成秒级（<= 800ms）", slow <= 800.0, "%.0fms" % slow)
    R.check("18 个连续帧在 STmin=10 下一条不少", len(p.sns) == 18,
            "%d 帧" % len(p.sns))


def t_fc_and_block_write(bus, R):
    """PC -> 网关 方向的多帧：必须等 FC，并遵守里面的 BS/STmin。

    这一条同时验证三件事：
      1) 网关对请求首帧回了 FC，且类型是 CTS(0)
      2) PC 按 FC 说的 STmin 间隔发连续帧，网关能按序号拼对
      3) 拼出来的 8 个值原样写进从机（端到端，不只"网关说 OK"）
    """
    print("\n--- 5. 流控：PC 发多帧请求（WRITE_BLOCK 8 个寄存器）---")
    vals = [0x0101, 0x0202, 0x0303, 0x0404, 0x0505, 0x0606, 0x0707, 0x0808]
    seq = bus.next_seq()
    payload = bytearray([seq, CMD_WRITE_BLOCK, 0x08, 0x00,
                         len(vals) & 0xFF, 0, 0])
    for v in vals:
        payload.append((v >> 8) & 0xFF)     # 大端，原样上 485
        payload.append(v & 0xFF)
    total = len(payload)
    R.note("请求 %d 字节 = 首帧 + %d 连续帧（%d 个寄存器）"
           % (total, iso_frames(total) - 1, len(vals)))

    bus.send(GW_ID_REQUEST, bytes([PCI_FF | ((total >> 8) & 0x0F),
                                   total & 0xFF]) + bytes(payload[:6]))

    # ---- 等流控 ----
    fc = None
    t0 = time.time()
    while time.time() - t0 < 1.0:
        for cid, d in bus.recv(5):
            if cid == GW_ID_RESPONSE and len(d) >= 3 and (d[0] & 0xF0) == PCI_FC:
                fc = (d[0] & 0x0F, d[1], d[2])
                break
        if fc:
            break
    if not R.check("网关对请求首帧回了 FC", fc is not None,
                   "fs=%d bs=%d stmin=%s" % fc if fc else "1s 内没收到"):
        return
    fs, bs, stmin = fc
    R.check("FC 类型 = 继续(0)", fs == FC_CTS, "fs=%d" % fs)
    R.note("FC: BS=%d（0=不限）  STmin=%d ms" % (bs, stmin))

    # ---- 按 FC 说的节奏发连续帧 ----
    off, sn, sent = 6, 1, 0
    while off < total:
        if bs and sent >= bs:               # 网关 BS=0，走不到这里
            R.note("按 BS=%d 等下一个 FC" % bs)
            t1 = time.time()
            while time.time() - t1 < 1.0:
                got = [d for cid, d in bus.recv(5)
                       if cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) == PCI_FC]
                if got:
                    break
            sent = 0
        n = min(7, total - off)
        bus.send(GW_ID_REQUEST, bytes([PCI_CF | (sn & 0x0F)])
                 + bytes(payload[off:off + n]))
        off += n
        sn = (sn + 1) & 0x0F
        sent += 1
        if stmin and off < total:
            time.sleep(stmin / 1000.0)

    p = collect(bus, seq, 1.5)
    st, data = status_of(p)
    R.check("多帧写有应答", p.data is not None, p.err or "")
    R.check("status=OK", st == 0, ST_NAME.get(st, "?"))

    # ---- 回读：真的写进去了才算通 ----
    _, p2 = xfer(bus, CMD_READ, 0x0008, len(vals))
    got = regs_of(status_of(p2)[1] or b"")
    R.check("回读 8 个值逐字节一致", got == vals,
            "%s %s" % (["0x%04X" % v for v in got],
                       "MATCH" if got == vals else "!= 期望"))


def t_fc_overflow(bus, R):
    """请求首帧声明 300 字节 > 网关上限 256 —— 必须回 FC 溢出(2)，
    而不是一声不响地等超时（等超时的话上位机要卡 1 秒才知道发错了）。"""
    print("\n--- 6. FC 溢出：首帧声明 300 字节 ---")
    bus.drain(80)
    bus.send(GW_ID_REQUEST, bytes([PCI_FF | ((300 >> 8) & 0x0F), 300 & 0xFF,
                                   0, 0, 0, 0, 0, 0]))
    fs = None
    t0 = time.time()
    while time.time() - t0 < 1.0:
        for cid, d in bus.recv(5):
            if cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) == PCI_FC:
                fs = d[0] & 0x0F
                break
        if fs is not None:
            break
    R.check("回了 FC 溢出(2)", fs == FC_OVFLW, "fs=%s" % fs)

    _, p = xfer(bus, CMD_PING, timeout_s=1.2)
    R.check("溢出之后 PING 仍秒回（状态没卡死）",
            status_of(p)[0] == 0, p.err or ST_NAME.get(status_of(p)[0], "?"))


def t_abandon(bus, R):
    """首帧发了、连续帧不发 —— 网关必须靠 1s 超时自己作废，
    而且作废之后不能把上一条的残余拼到下一条上。"""
    print("\n--- 7. 半包放弃：首帧之后不发连续帧 ---")
    bus.drain(80)
    bus.send(GW_ID_REQUEST, bytes([PCI_FF, 20, 0x77, CMD_READ, 0, 0, 4, 0]))

    # 1.3s 内不该有任何 0x182 数据帧（FC 帧允许，那是它回给我们的）
    bad = []
    t0 = time.time()
    while time.time() - t0 < 1.3:
        for cid, d in bus.recv(5):
            if cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) != PCI_FC:
                bad.append(d.hex(" "))
    R.check("半包期间没吐应答（不会拿残缺数据冒充结果）", not bad,
            "多出来: %s" % bad[:3])

    _, p = xfer(bus, CMD_PING, timeout_s=1.2)
    R.check("超时作废后 PING 仍正常", status_of(p)[0] == 0,
            p.err or ST_NAME.get(status_of(p)[0], "?"))


def t_bad_sn(bus, R):
    """连续帧序号故意写错 —— 网关必须整包作废（序号是强制校验，
    不是"随便拼起来就行"）。作废后不能留下半截状态影响下一笔。"""
    print("\n--- 8. 错序号：连续帧 SN 故意写成 7 ---")
    bus.drain(80)
    bus.send(GW_ID_REQUEST, bytes([PCI_FF, 20, 0x66, CMD_READ, 0, 0, 8, 0]))
    # 先收它回的 FC（必须收，否则下一步它还在等）
    t0 = time.time()
    while time.time() - t0 < 0.5:
        if any(cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) == PCI_FC
               for cid, d in bus.recv(5)):
            break
    # 期望 SN=1，故意发 7
    bus.send(GW_ID_REQUEST, bytes([PCI_CF | 7, 0x68, 0x00, 0x01, 0x00,
                                   0xFF, 0xFF, 0xFF]))

    seen = []
    t0 = time.time()
    while time.time() - t0 < 0.6:
        for cid, d in bus.recv(5):
            if cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) != PCI_FC:
                seen.append(d.hex(" "))
    R.check("错序号整包作废（没有应答）", not seen, "多出来: %s" % seen[:3])

    _, p = xfer(bus, CMD_READ, 0x0000, 2, timeout_s=1.2)
    st, data = status_of(p)
    R.check("之后正常请求不受影响", st == 0 and data is not None,
            p.err or ST_NAME.get(st, "?"))
    R.check("读到的 pattern 仍是 0xF0C0（没被垃圾数据污染）",
            data is not None and regs_of(data)[0] == PATTERN_FOC,
            "0x%04X" % (regs_of(data)[0] if data else 0))


def t_legacy_rejected(bus, R):
    """旧协议是 8 字节裸帧。换成 ISO-TP 之后，裸帧的第一字节会被当成 PCI，
    所以必须【被丢弃】而不是"碰巧还能用" —— 两种协议并存的后果是
    上位机以为发了新协议、网关按老协议理解了，联调时会查疯。"""
    print("\n--- 9. 旧 8 字节裸帧必须被丢弃 ---")
    bus.drain(80)
    # 旧格式：seq cmd reg_lo reg_hi cnt_lo cnt_hi aux_lo aux_hi
    # seq=1 -> PCI 被解析成"单帧 1 字节"，应用层只拿到 1 字节，长度不够
    bus.send(GW_ID_REQUEST, bytes([0x01, CMD_PING, 0, 0, 0, 0, 0, 0]))
    seen = []
    t0 = time.time()
    while time.time() - t0 < 0.6:
        for cid, d in bus.recv(5):
            if cid == GW_ID_RESPONSE and d and (d[0] & 0xF0) == PCI_SF:
                seen.append(d.hex(" "))
    R.check("裸帧没有应答（说明只认 ISO-TP）", not seen, "多出来: %s" % seen[:3])

    _, p = xfer(bus, CMD_PING, timeout_s=1.2)
    R.check("裸帧之后 PING 仍正常", status_of(p)[0] == 0, p.err or "")


def t_header_consistency(bus, R):
    """读 1..16 个寄存器，逐个核对应答头三字段 + 帧数是否符合 ISO-TP 算术。

    这一条是把"帧数 / 包长 / len 字段"三套数字对齐，任何一处 off-by-one
    都会在这里露出来，而不是等到某天读 8 个寄存器突然少一个值。
    """
    print("\n--- 10. 应答头一致性（读 1..16 个）---")
    bad = []
    for cnt in range(1, 17):
        pkt_len = 4 + cnt * 2
        want_f = iso_frames(pkt_len)
        seq, p = xfer(bus, CMD_READ, 0x0000, cnt, timeout_s=1.5)
        st, data = status_of(p)
        why = []
        if p.data is None:
            why.append(p.err or "无应答")
        else:
            if p.data[0] != seq:
                why.append("seq %02X!=%02X" % (p.data[0], seq))
            if p.data[2] != CMD_READ:
                why.append("cmd %d" % p.data[2])
            if p.data[3] != cnt * 2:
                why.append("len %d != %d" % (p.data[3], cnt * 2))
            if p.total != pkt_len:
                why.append("total %s != %d" % (p.total, pkt_len))
            if p.frames != want_f:
                why.append("frames %d != %d" % (p.frames, want_f))
            if st != 0:
                why.append("status %s" % ST_NAME.get(st, st))
        print("         cnt=%2d  包长=%3d  帧数=%d/%d  %s"
              % (cnt, pkt_len, p.frames, want_f, "ok" if not why else " ".join(why)))
        if why:
            bad.append(cnt)
    R.check("读 1..16 全部头字段自洽", not bad, "不合格: %s" % bad)


def t_status_during_frames(bus, R):
    """多帧应答期间 0x180 不能断流。

    老版本为了发连续帧把主循环占住，0x180 会漏拍；这里在连续大包期间
    数 0x180 的到达间隔。★ 统计必须在 Bus.recv() 里做 —— 事务函数读帧时
    会把状态帧一起读走，在测试函数里自己数就会数出 0 帧（假阴性）。
    """
    print("\n--- 11. 多帧应答期间 0x180 不断流 ---")
    bus.status_ts = []
    t0 = time.time()
    reads = 0
    while time.time() - t0 < 3.0:
        xfer(bus, CMD_READ, 0x0000, 64, timeout_s=2.0)   # 每轮压一个 19 帧大包
        reads += 1
    ts = list(bus.status_ts)
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    worst = max(gaps) if gaps else 99.0
    R.note("3s 内压了 %d 个大包，0x180 收到 %d 帧" % (reads, len(ts)))
    R.check("3s 内 0x180 至少 2 帧", len(ts) >= 2, "%d 帧" % len(ts))
    R.check("最长到帧间隔 <= 1.6s（没被连续帧挡住）", worst <= 1.6, "%.2fs" % worst)


# =============================================================================
#  main
# =============================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-slow", action="store_true",
                    help="跳过 STmin / 状态帧这两段慢测")
    args = ap.parse_args()

    R = Results()
    bus = Bus()
    try:
        print("ISO-TP 传输层一致性测试   CANalyst-II @500kbps  TEC/REC=%s"
              % (bus.tec_rec(),))
        bus.drain(150)
        if not t_alive(bus, R):
            return 2

        t_single_frame(bus, R)
        t_sf_ff_boundary(bus, R)
        t_long_seq(bus, R)
        if not args.skip_slow:
            t_stmin(bus, R)
        t_fc_and_block_write(bus, R)
        t_fc_overflow(bus, R)
        t_abandon(bus, R)
        t_bad_sn(bus, R)
        t_legacy_rejected(bus, R)
        t_header_consistency(bus, R)
        if not args.skip_slow:
            t_status_during_frames(bus, R)

        return R.summary()
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
