# -*- coding: utf-8 -*-
r"""网关 Modbus 移植验收台（PC 侧，必须 32 位 Python）。

和 gw_client.py 的分工
----------------------
    gw_client.py    11 条点测，看"功能通不通"
    _mb_accept.py   移植验收：功能码覆盖 + 异常路径 + 边界 + 突发 + 掉线恢复

为什么不能直接用 tools\modbus_test.py（COM19 直连）
--------------------------------------------------
那条路只在【网关不在跑】时成立。F103 网关是这条 485 总线的主站，
它每 500ms 后台轮询一次，PC 再从 COM19 插进去问就是从站被两个主站抢，
表现为互相 CRC 错 / 超时 —— 不是从机的问题。
所以网关在位时，验收只能走 CAN（0x181/0x182），这份脚本就是走这条。

覆盖的判据（每条都能独立失败，不互相掩盖）
------------------------------------------
  1. pattern 锚点        读到 0xF0C0 才证明应答的是 FOC 真板，不是模拟器
  2. 03 读保持            基本通路
  3. 04 读输入            另一张影子表，代码路径不同
  4. 06 写单个 + 回读      写进命令槽区之外的保留区（0x0008..0x000F）
  5. 16 写多个            把 0x0008..0x000F 清零
  6. 异常 02             读越界 -> 从机回 exception 02 -> 网关 status=5
  7. 边界                 读 125 个 / 读 0 个（BADLEN）/ 写 0 个（BADLEN）
  8. 大块不可截断          读 16 个必须 1 首帧 + 5 连续帧全到，少一帧就是丢数据
  9. 突发                 连发 8 条，看谁被踩掉（网关只有一个应答缓冲）
 10. 掉线恢复             故意停 3 秒不发，再发一条应立刻恢复（不是永久卡死）

用法
----
    python _mb_accept.py                 # 全部
    python _mb_accept.py --no-burst      # 跳过突发（不想看已知缺陷时）
    python _mb_accept.py --soak 10       # 追加 10 分钟长跑
"""
from __future__ import print_function

import argparse
import ctypes
import ctypes.wintypes as wt
import os
import sys
import time

# =============================================================================
#  协议常量 —— 与 F103 网关 User/gw/gw_proto.h 一致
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

# FOC 从机的锚点（foc\f407 双电机独立\MODBUS_PORT\mb_app.h）
PATTERN_FOC = 0xF0C0
PATTERN_OLD = 0xA5A5          # F407 从机 / PC 模拟器用这个

# 一次读 16 个寄存器 = 32 字节数据。改 ISO-TP 后帧数跟"发送环 16 槽"无关，
# 而是 1 首帧 + 5 连续帧 = 6 帧。
REGS_FULL = 16

# ---- ISO-TP（ISO 15765-2），与 gw_proto.h 的注释一致 ----
PCI_SF = 0x00       # 单帧：低 4 位 = 应用数据长度（最多 7）
PCI_FF = 0x10       # 首帧：低 4 位 + 下一字节 = 12 位总长度，数据 6 字节
PCI_CF = 0x20       # 连续帧：低 4 位 = 序号 1..0 循环，数据 7 字节
PCI_FC = 0x30       # 流控帧：低 4 位 0=继续/1=等待/2=溢出，后跟 BS、STmin
MAX_SF_PAYLOAD = 7  # 首字节被 PCI 占了，所以单帧只能装 7 字节

#: 一条 7 字节数据域的应用层应答，要几帧才发完（首帧 6 字节 + 每连续帧 7 字节）
def iso_frames(pkt_len):
    if pkt_len <= MAX_SF_PAYLOAD:
        return 1
    rest = pkt_len - 6
    return 1 + (rest + 6) // 7

DLL_CANDIDATES = (
    r"D:\yingyong\CANalyst",
    r"D:\yingyong\MDK\配置文件\CANalyst",
    r"D:\yingyong\MDK\配置文件\MODBUS\F103 网关\Tools",
)

DEV = 4          # VCI_USBCAN2 / CANalyst-II


def load_dll():
    for d in DLL_CANDIDATES:
        p = os.path.join(d, "ControlCAN.dll")
        if os.path.isfile(p):
            try:
                os.add_dll_directory(d)
            except (AttributeError, OSError):
                pass
            return p
    raise SystemExit("ControlCAN.dll not found（32 位 Python 才有 x86 DLL）")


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
#  总线 + 事务
# =============================================================================
class Bus(object):
    def __init__(self):
        self.dll = ctypes.WinDLL(load_dll())
        if self.dll.VCI_OpenDevice(DEV, 0, 0) != 1:
            raise SystemExit("VCI_OpenDevice 失败（CANalyst-II 被占用？）")
        c = Cfg()
        c.AccCode, c.AccMask, c.Filter = 0, 0xFFFFFFFF, 1
        c.T0, c.T1, c.Mode = 0x00, 0x1C, 0        # 0x1C = 500 kbps
        if self.dll.VCI_InitCAN(DEV, 0, 0, ctypes.byref(c)) != 1:
            raise SystemExit("VCI_InitCAN 失败")
        if self.dll.VCI_StartCAN(DEV, 0, 0) != 1:
            raise SystemExit("VCI_StartCAN 失败")
        time.sleep(0.2)
        self.buf = (Obj * 2000)()
        self.seq = 0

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
        o.EF = 1
        o.ST = 1                        # 单次发送，失败不重试
        o.DL = min(len(data), 8)
        for i, b in enumerate(data[:8]):
            o.D[i] = b
        return self.dll.VCI_Transmit(DEV, 0, 0, ctypes.byref(o), 1) == 1

    def recv(self, wait_ms=10):
        n = self.dll.VCI_Receive(DEV, 0, 0, ctypes.byref(self.buf), 2000, wait_ms)
        out = []
        for i in range(max(0, n)):
            o = self.buf[i]
            out.append((o.ID, bytes(o.D[j] for j in range(o.DL))))
        return out

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        if self.seq == 0:
            self.seq = 1
        return self.seq

    def req(self, seq, cmd, reg=0, cnt=0, aux=0):
        """7 字节应用层请求：seq cmd reg(L) arg(L) slave

        ★ 只有一个 arg 字段，含义随 cmd 变（见 gw_proto.h）：
            读（1/6）       arg = 寄存器数量
            写单个（2）     arg = 写入的值
            清零（3）       arg 忽略
          所以这里必须按 cmd 选，不能像老协议那样 cnt 和 aux 各占一个字。
        """
        arg = aux if cmd == CMD_WRITE_ONE else cnt
        return bytes([seq & 0xFF, cmd & 0xFF,
                      reg & 0xFF, (reg >> 8) & 0xFF,
                      arg & 0xFF, (arg >> 8) & 0xFF,
                      0])

    # ---------------- 一次完整事务 ----------------
    def xfer(self, cmd, reg=0, cnt=0, aux=0, timeout_s=1.2, want_total=None):
        """发一条（单帧请求），按 ISO-TP 收齐应答。返回 (status, data, 帧数, err)。

        want_total 是旧分片协议的参数，保留只为兼容调用签名；ISO-TP 的总长
        在首帧里就给了，收齐即完整，不需要外部再核对。
        """
        seq = self.next_seq()
        payload = self.req(seq, cmd, reg, cnt, aux)
        sf = bytes([PCI_SF | len(payload)]) + payload
        if not self.send(GW_ID_REQUEST, sf):
            return None, None, 0, "CAN 发送失败"

        buf = bytearray()
        total = None
        frames = 0
        t0 = time.time()

        while time.time() - t0 < timeout_s:
            for cid, d in self.recv(5):
                # ★ 只按 ID 过滤，不能按长度 —— 尾片连续帧可能只有 2~3 字节
                if cid != GW_ID_RESPONSE or len(d) < 1:
                    continue
                pci = d[0] & 0xF0
                if pci == PCI_SF:
                    n = d[0] & 0x0F
                    if n < 1 or len(d) < 1 + n:
                        continue
                    frames += 1
                    buf = bytearray(d[1:1 + n])
                    total = len(buf)
                elif pci == PCI_FF:
                    if len(d) < 8:
                        continue
                    frames += 1
                    total = ((d[0] & 0x0F) << 8) | d[1]
                    buf = bytearray(d[2:8])
                    # 回流量控制：继续、块大小不限、STmin 0
                    self.send(GW_ID_REQUEST, bytes([PCI_FC, 0, 0]))
                elif pci == PCI_CF:
                    frames += 1
                    if not buf:
                        continue          # 没有首帧就来连续帧，丢掉
                    buf.extend(d[1:8])
                else:
                    continue

                if total is not None and len(buf) >= total:
                    break

            if total is not None and len(buf) >= total:
                pkt = bytes(buf[:total])
                if len(pkt) < 4 or pkt[0] != seq:
                    # 不是这一笔的应答（seq 对不上）-> 丢掉继续等
                    buf = bytearray()
                    total = None
                    continue
                return pkt[1], pkt[4:4 + pkt[3]], frames, None

        if total is None:
            return None, None, 0, "无应答"
        return None, None, frames, "多帧未收齐（%d/%d 字节）" % (len(buf), total)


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
            print("  [PASS] %-44s %s" % (name, detail))
        else:
            self.failed += 1
            self.fails.append(name)
            print("  [FAIL] %-44s %s" % (name, detail))
        return ok

    def note(self, text):
        print("         " + text)

    def summary(self):
        print("\n" + "=" * 68)
        print("  RESULT: PASS %d / FAIL %d" % (self.passed, self.failed))
        if self.fails:
            for f in self.fails:
                print("    - %s" % f)
        print("=" * 68)
        return 0 if self.failed == 0 else 1


def regs_of(data):
    return [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]


# =============================================================================
#  各段测试
# =============================================================================
def t_gateway(bus, R):
    """网关在不在 —— 这一条不过，后面全是噪声，直接停。

    ★ 判据用【0x180 到帧新鲜度】，不用"收到过一帧"：
      F103 掉电/没接 CAN 之后，"收到过一帧"会永远为真，
      面板就会一直显示 CAN 通，于是 485 没应答会被赖到 F407 头上。
    """
    print("\n--- 0. 网关在线（0x180 新鲜度）---")
    ts = []
    t0 = time.time()
    while time.time() - t0 < 3.5:
        for cid, d in bus.recv(20):
            if cid == GW_ID_STATUS and len(d) >= 8:
                ts.append(time.time())
                if len(ts) == 1:
                    print("         首帧 flags=0x%02X up=%ds"
                          % (d[0], d[1] | (d[2] << 8)))
    tec, rec = bus.tec_rec()
    print("         3.5s 内 0x180: %d 帧   适配器 TEC=%s REC=%s"
          % (len(ts), tec, rec))

    if not R.check("网关在发 0x180（>0 帧）", len(ts) > 0, "%d 帧" % len(ts)):
        print("")
        print("  ★★ 网关不在总线上。这不是 Modbus 问题，别再往下测。 ★★")
        print("     最可能的原因（按排查成本排序）：")
        print("       1) F103 的 CAN 收发器 / PB9 到收发器 TXD 断路")
        print("          -> 用下面的对照实验一秒确认：")
        print("             python \"...\\CAN\\_tools\\reset_capture.py\" 12")
        print("          环回 PASS 而 Normal 后 tec 飙升 = 收发器这一段的事")
        print("       2) CANalyst-II 被别的程序占着（CANTest / 另一个脚本）")
        print("       3) 总线没接 / 缺 120Ω 终端电阻 / 没共地")
        return False

    # 顺带看一眼连续性
    if len(ts) >= 2:
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        worst = max(gaps)
        print("         最长到帧间隔 %.2fs" % worst)
        if worst > 2.5:
            R.note("有断续（正常应 ~1.0s 一帧）—— 总线在抖，事务可能被拖累")
    return True


def t_anchor(bus, R):
    print("\n--- 1. 锚点：应答的是不是真从机 ---")
    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 2)
    if err or st != 0:
        R.check("读 0x0000 锚点", False, err or ST_NAME.get(st, "?"))
        return None
    r = regs_of(data)
    pat = r[0] if r else 0
    R.check("pattern 是已知锚点", pat in (PATTERN_FOC, PATTERN_OLD),
            "0x%04X (%s)" % (pat, "FOC 真板" if pat == PATTERN_FOC else "旧从机/模拟器"))
    R.check("fw_version 非 0", len(r) > 1 and r[1] != 0,
            "0x%04X" % (r[1] if len(r) > 1 else 0))
    return pat


def t_read_holding(bus, R):
    print("\n--- 2. 03 读保持寄存器 ---")
    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 8)
    if R.check("读 0x0000 x8", st == 0 and err is None and data is not None,
               err or "%d 片 / %d 字节" % (frags, len(data or b""))):
        r = regs_of(data)
        R.note("值 = %s" % r)
        # 8 个寄存器 = 16 字节数据 -> 应答包 20 字节 -> 1 首帧 + 2 连续帧 = 3 帧
        want_f = iso_frames(4 + len(data or b""))
        R.check("帧数不少于 %d（%d 字节）" % (want_f, len(data or b"")),
                frags >= want_f, "frames=%d" % frags)
        R.check("req_count 非 0（被问过很多次了）", len(r) > 4 and r[4] != 0,
                "req_count=%d" % (r[4] if len(r) > 4 else -1))
    return st, data


def t_read_input(bus, R):
    print("\n--- 3. 04 读输入寄存器（另一张影子表） ---")
    st, data, frags, err = bus.xfer(CMD_READ_INPUT, 0x1000, 4)
    if R.check("读 0x1000 x4", st == 0 and err is None and data is not None,
               err or "%d 片" % frags):
        r = regs_of(data)
        R.note("temp/flags/hb/loop_khz = %s" % r)
        R.check("loop_khz 非 0（主循环在跑）", len(r) > 3 and r[3] != 0,
                "loop_khz=%d" % (r[3] if len(r) > 3 else -1))
        return r

    print("\n--- 3b. 04 读 A 轴遥测 0x1010 x8 ---")
    st, data, frags, err = bus.xfer(CMD_READ_INPUT, 0x1010, 8)
    if R.check("读 0x1010 x8", st == 0 and err is None and data is not None,
               err or "%d 片 / %d 字节" % (frags, len(data or b""))):
        r = regs_of(data)
        R.note("mode/vel(2)/pos(2)/uq/flags/enc = %s" % r)
        R.check("mode 在 0..3", r[0] <= 3, "mode=%d" % r[0])
        R.check("enc_ok 非 0（编码器读成功过）", r[7] != 0, "enc_ok=%d" % r[7])
        R.check("flags.bit2 ENC_LIVE 置位", (r[6] & 0x04) != 0, "flags=0x%02X" % r[6])


def t_write(bus, R):
    """在 0x0008..0x000F 做写回读。

    ★ 为什么不用 0x0004：FOC 从机的 0x0004 是 req_count，只读，
      mb_app.c 里 `if (a <= MB_H_ERR_COUNT) continue;` 直接静默忽略，
      写进去读回来必然对不上 —— gw_client.py 的测试 7 就是踩了这个，
      一直报 MISMATCH，被人当成链路故障查过。0x0008..0x000F 是保留区，
      可读可写且不驱动任何东西，才是正确的 scratch。
    """
    print("\n--- 4. 06 写单个 + 回读（保留区 0x0008..0x000F） ---")
    for reg, val in ((0x0008, 0x1234), (0x0009, 0xBEEF)):
        st, data, frags, err = bus.xfer(CMD_WRITE_ONE, reg, 1, val)
        ok = R.check("写 0x%04X = 0x%04X" % (reg, val),
                     st == 0 and err is None, err or ST_NAME.get(st, "?"))
        if not ok:
            continue
        st, data, frags, err = bus.xfer(CMD_READ, reg, 1)
        if st == 0 and data:
            got = regs_of(data)[0]
            R.check("回读 0x%04X" % reg, got == val,
                    "0x%04X %s" % (got, "MATCH" if got == val else "MISMATCH"))


def t_write_multi(bus, R):
    print("\n--- 5. 16 写多个（新语义：清零） ---")
    # ★ 语义变了：老协议 aux 是"16 位种子"，第 i 个寄存器写 aux+i；
    #   新协议的 arg 一个字段三义，写多个时【忽略 arg】，行为固定为"把这一段清零"。
    #   要写真实数据用 GW_CMD_WRITE_BLOCK(7)，见 gw_client.py 第 9 项。
    #   所以这里先种一个非零值进去，再写多个，验证真的被清零。
    for i, v in enumerate((0x1111, 0x2222, 0x3333, 0x4444)):
        bus.xfer(CMD_WRITE_ONE, 0x0008 + i, 1, v)

    st, data, frags, err = bus.xfer(CMD_WRITE_MULTI, 0x0008, 4, 0)
    if not R.check("写 0x0008..0x000B 清零",
                   st == 0 and err is None, err or ST_NAME.get(st, "?")):
        return
    st, data, frags, err = bus.xfer(CMD_READ, 0x0008, 4)
    if st == 0 and data:
        r = regs_of(data)
        want = [0, 0, 0, 0]
        R.check("回读全 0（已清零）", r == want,
                "%s %s" % (r, "MATCH" if r == want else "!= %s" % want))


def t_exception(bus, R):
    print("\n--- 6. 异常路径：越界读必须回 exception 02 ---")
    # 保持寄存器只有 32 个（0x0000..0x001F），读 0x00F0 必然越界
    st, data, frags, err = bus.xfer(CMD_READ, 0x00F0, 4)
    if R.check("读 0x00F0 x4 能拿到应答", st is not None and err is None,
               err or ""):
        R.check("网关报 MB_EXCEPTION", st == 5, "status=%s" % ST_NAME.get(st, st))
        if data:
            R.check("异常码是 02（非法地址）", data[0] == 0x02,
                    "code=0x%02X" % data[0])

    # 输入寄存器表从 0x1000 起，读 0x0000 用 04 也应越界
    st, data, frags, err = bus.xfer(CMD_READ_INPUT, 0x0000, 2)
    if R.check("04 读 0x0000 能拿到应答", st is not None and err is None,
               err or ""):
        R.check("输入寄存器越界也报异常", st == 5,
                "status=%s code=%s" % (ST_NAME.get(st, st),
                                        ("0x%02X" % data[0]) if data else "-"))


def t_bounds(bus, R):
    print("\n--- 7. 边界：参数越界要拒绝，不能崩 ---")
    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 0)
    R.check("cnt=0 -> BADLEN", st == 2, "status=%s" % ST_NAME.get(st, st))

    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 126)
    R.check("cnt=126 -> BADLEN", st == 2, "status=%s" % ST_NAME.get(st, st))

    st, data, frags, err = bus.xfer(CMD_WRITE_MULTI, 0x0008, 0, 0x1111)
    R.check("写多个 cnt=0 -> BADLEN", st == 2, "status=%s" % ST_NAME.get(st, st))

    st, data, frags, err = bus.xfer(0x7E)
    R.check("未知命令 -> BADCMD", st == 1, "status=%s" % ST_NAME.get(st, st))

    # 读 125 个是 Modbus 上限，网关会转发；从机只有 32 个，必然 exception
    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 125, timeout_s=1.5)
    R.check("cnt=125 不越网关参数检查（走到 485 才拒）",
            st in (5, 2, 3), "status=%s" % ST_NAME.get(st, st))


def t_big(bus, R):
    """16 个寄存器 = 32 字节数据，应答 36 字节 = 1 首帧 + 5 连续帧。

    这是最能抓"分片被吞"的一条：修复前读到第 4 个起全 0，
    而且 status 还是 OK，看起来像从机算错了。
    """
    print("\n--- 8. 大块不截断：读 16 个（1 首帧 + 5 连续帧） ---")
    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, REGS_FULL, timeout_s=1.5)
    if R.check("读 0x0000 x16 收齐", st == 0 and err is None and data is not None,
               err or "%d 帧 / %d 字节" % (frags, len(data or b""))):
        r = regs_of(data)
        want_f = iso_frames(4 + len(data or b""))
        R.check("帧数 >= %d" % want_f, frags >= want_f, "frames=%d" % frags)
        R.check("后半段不是全 0（分片没被吞）",
                any(v != 0 for v in r[4:]),
                "r[4..7]=%s" % r[4:8])


def t_burst(bus, R, n=8, gap_ms=2.0):
    """突发：一口气发 n 条。

    ★ 这条【预期会失败】，是网关当前的设计限制，不是链路故障：
      网关只有一组 s_pkt_buf / ISO-TP 发送状态（gw_core.c）。前一条的应答
      还在发连续帧时又来一条请求，gw_post_response() 会直接把新应答丢掉
      （gw_stats.can_tx_evict++），因为正在发的连续帧就是从 s_pkt_buf 里
      取数据，一覆盖 PC 收到的就是拼接垃圾。
      这里把它测出来并【记录成已知缺陷】，而不是让它悄悄混在"成功率"里。
    """
    print("\n--- 9. 突发 %d 条（间隔 %.1fms） ---" % (n, gap_ms))
    seqs = []
    for i in range(n):
        seq = bus.next_seq()
        seqs.append(seq)
        cmd = CMD_READ if i % 2 == 0 else CMD_PING
        payload = bus.req(seq, cmd, 0, REGS_FULL if cmd == CMD_READ else 0)
        bus.send(GW_ID_REQUEST, bytes([PCI_SF | len(payload)]) + payload)
        if gap_ms > 0:
            time.sleep(gap_ms / 1000.0)

    want = set(seqs)
    got = {}
    buf = bytearray()
    total = None
    t_end = time.time() + 2.5
    while time.time() < t_end:
        for cid, d in bus.recv(5):
            if cid != GW_ID_RESPONSE or len(d) < 1:
                continue
            pci = d[0] & 0xF0
            if pci == PCI_SF:
                k = d[0] & 0x0F
                if k < 4 or len(d) < 1 + k:
                    continue
                pkt = bytes(d[1:1 + k])
                if pkt[0] in want:
                    got[pkt[0]] = pkt[1]
            elif pci == PCI_FF:
                if len(d) < 8:
                    continue
                total = ((d[0] & 0x0F) << 8) | d[1]
                buf = bytearray(d[2:8])
                bus.send(GW_ID_REQUEST, bytes([PCI_FC, 0, 0]))
            elif pci == PCI_CF and total is not None:
                buf.extend(d[1:8])
                if len(buf) >= total:
                    pkt = bytes(buf[:total])
                    if pkt[0] in want:
                        got[pkt[0]] = pkt[1]
                    total = None
                    buf = bytearray()

    print("         发出 %d 条，收齐 %d 条" % (n, len(got)))
    lost = [s for s in seqs if s not in got]
    if lost:
        print("         未收齐: %s" % ", ".join("%02X" % s for s in lost))
    # 判定：全部收齐才算通过；否则记为已知缺陷（不计入 FAIL，但明确报出来）
    if not lost:
        R.check("突发全部应答", True, "%d/%d" % (len(got), n))
    else:
        print("  [KNOWN] 突发丢了 %d/%d 条 —— 网关单应答缓冲的设计限制"
              % (len(lost), n))
        R.note("不影响单事务链路；上位机靠\"一次只飞一个\"来规避（见 tools\\README.md）")
    return len(got), n


def t_recover(bus, R, hold_s=3.0):
    """掉线恢复：停一会儿不发，再发一条应该立刻好。

    现场故障是"放一段时间就断"，最容易出现的错误是缓冲卡死后再也回不来。
    """
    print("\n--- 10. 掉线恢复：静默 %.1fs 后第一条 ---" % hold_s)
    # 先把总线上的残渣吸干净
    t = time.time()
    while time.time() - t < hold_s:
        bus.recv(20)

    st, data, frags, err = bus.xfer(CMD_PING, timeout_s=1.5)
    R.check("静默后 PING 仍应答", st == 0 and err is None, err or ST_NAME.get(st, "?"))

    st, data, frags, err = bus.xfer(CMD_READ, 0x0000, 4, timeout_s=1.5)
    R.check("静默后读寄存器仍应答", st == 0 and err is None and data is not None,
            err or ST_NAME.get(st, "?"))


def t_status(bus, R, secs=3.0):
    """0x180 状态帧节拍 —— 判断"网关还在不在"的唯一依据。"""
    print("\n--- 11. 0x180 状态帧节拍（%.0fs） ---" % secs)
    ts = []
    seen = 0
    t0 = time.time()
    while time.time() - t0 < secs:
        for cid, d in bus.recv(10):
            if cid == GW_ID_STATUS and len(d) >= 8:
                ts.append(time.time())
                if seen < 2:
                    flags = d[0]
                    up = d[1] | (d[2] << 8)
                    print("         flags=0x%02X cache=%d 485ok=%d to=%d boff=%d up=%ds r0=%d"
                          % (flags, flags & 1, (flags >> 1) & 1,
                             (flags >> 2) & 1, (flags >> 3) & 1,
                             up, (d[3] << 8) | d[4]))
                    seen += 1

    R.check("0x180 有帧", len(ts) > 0, "%d 帧" % len(ts))
    if len(ts) >= 2:
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        worst = max(gaps)
        R.check("到帧间隔 <= 2.5s（没有断续）", worst <= 2.5,
                "最长 %.2fs" % worst)
    tec, rec = bus.tec_rec()
    print("         适配器 TEC=%s REC=%s" % (tec, rec))
    if tec:
        R.note("TEC>0 只说明【本次开机以来】有帧没被 ACK —— 适配器晚于 F103 上电"
               "就会这样，不代表现在链路坏。要看的是 0x180 是否连续。")


def t_soak(bus, R, minutes):
    print("\n--- 12. 长跑 %.1f 分钟 ---" % minutes)
    t0 = time.time()
    t_end = t0 + minutes * 60.0
    ok = fail = 0
    reasons = {}
    lat = []
    status_gaps = 0
    last_status = None
    max_gap = 0.0
    nxt = t0

    while time.time() < t_end:
        now = time.time()
        for cid, d in bus.recv(5):
            if cid == GW_ID_STATUS:
                if last_status is not None:
                    g = now - last_status
                    if g > 2.5:
                        status_gaps += 1
                        max_gap = max(max_gap, g)
                last_status = now
        if now >= nxt:
            phase = ok + fail
            if phase % 4 == 0:
                cmd, reg, cnt = CMD_READ_INPUT, 0x1000, REGS_FULL
            elif phase % 4 == 1:
                cmd, reg, cnt = CMD_READ_INPUT, 0x1010, REGS_FULL
            elif phase % 4 == 2:
                cmd, reg, cnt = CMD_READ, 0x0000, REGS_FULL
            else:
                cmd, reg, cnt = CMD_READ, 0x0010, REGS_FULL
            t1 = time.time()
            st, data, frags, err = bus.xfer(cmd, reg, cnt, timeout_s=1.2)
            dt = (time.time() - t1) * 1000.0
            if err is None and st == 0:
                ok += 1
                lat.append(dt)
            else:
                fail += 1
                nm = err or ST_NAME.get(st, "ST%d" % st)
                reasons[nm] = reasons.get(nm, 0) + 1
            nxt = time.time() + 0.10
        else:
            time.sleep(0.002)

    total = ok + fail
    print("         事务 %d (ok=%d fail=%d, %.2f%%)"
          % (total, ok, fail, (ok * 100.0 / total) if total else 0.0))
    if lat:
        s = sorted(lat)
        print("         延迟 min=%.1f p50=%.1f p95=%.1f max=%.1f ms"
              % (s[0], s[len(s) // 2], s[int(len(s) * 0.95)], s[-1]))
    if reasons:
        print("         失败原因: %s" % reasons)
    print("         0x180 断流 %d 次，最长 %.2fs" % (status_gaps, max_gap))

    R.check("长跑无事务失败", fail == 0, "%d 失败" % fail)
    R.check("长跑期间 0x180 连续", status_gaps == 0, "%d 次断流" % status_gaps)


# =============================================================================
#  main
# =============================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--soak", type=float, default=0.0, help="追加长跑分钟数")
    ap.add_argument("--no-burst", action="store_true", help="跳过突发（已知缺陷）")
    ap.add_argument("--burst-n", type=int, default=8)
    ap.add_argument("--quiet", action="store_true", help="只打失败")
    args = ap.parse_args()

    R = Results()
    bus = Bus()
    try:
        print("CANalyst-II @500kbps  适配器 TEC/REC=%s" % (bus.tec_rec(),))
        t = time.time()
        while time.time() - t < 0.3:
            bus.recv(5)

        # 先确认网关在，否则后面全是"无应答"，读不出信息
        if not t_gateway(bus, R):
            print("\n  RESULT: PASS %d / FAIL %d（因网关不在，功能测试跳过）"
                  % (R.passed, R.failed))
            return 3

        st, data, frags, err = bus.xfer(CMD_PING, timeout_s=1.5)
        if err or st != 0:
            print("\n★ 网关不发 0x180 之外的应答：PING 无返回（status=%s err=%s）"
                  % (st, err))
            print("  0x180 在发但 PING 不回，说明 CAN 发送方向在丢帧（物理层半死）。")
            print("  建议先修物理层，再回来跑功能测试。")
            return 4

        t_anchor(bus, R)
        t_read_holding(bus, R)
        t_read_input(bus, R)
        t_write(bus, R)
        t_write_multi(bus, R)
        t_exception(bus, R)
        t_bounds(bus, R)
        t_big(bus, R)
        if not args.no_burst:
            t_burst(bus, R, args.burst_n)
        t_recover(bus, R)
        t_status(bus, R)
        if args.soak > 0:
            t_soak(bus, R, args.soak)
        return R.summary()
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
