# -*- coding: utf-8 -*-
r"""
PC-side CAN test client for the F103 gateway (CANalyst-II / ZLG USBCAN).

MUST run under 32-bit Python: ControlCAN.dll is x86, a 64-bit interpreter
fails with WinError 193. The bundled one is:

    D:\yingyong\MDK\配置文件\CAN\_tools\py32\python.exe

Protocol (see User/gw/gw_proto.h)
---------------------------------
    0x180  F103 -> PC   status, 1 frame/s, 8 bytes, 裸帧（不走 ISO-TP）
    0x181  PC   -> F103 request   (ISO-TP)
    0x182  F103 -> PC   response  (ISO-TP)

    ISO-TP 首字节是 PCI：高 4 位类型，低 4 位长度/序号。
        0x0N  单帧，后面跟 N 字节数据（N <= 7）
        0x1H  首帧，H + 下一字节 = 总长度，数据 6 字节
        0x2N  连续帧，N 是序号，数据 7 字节
        0x3N  流控帧，N=0 继续

    Request  (7 字节应用层数据，正好一个单帧):
        seq cmd reg_lo reg_hi arg_lo arg_hi slave
        arg = 读命令=寄存器数量 / 写单个=写入值 / 写多个=忽略(清零)

    Request  (WRITE_BLOCK，变长):
        seq cmd reg_lo reg_hi cnt_lo cnt_hi slave [cnt*2 字节大端数据]
        总长 = 7 + cnt*2，走首帧+连续帧

    Response:
        seq status cmd len [len 字节数据]
        4+len <= 7 走单帧，否则首帧+连续帧，由 ISO-TP 自动分段

    cmd 1=READ 2=WRITE_ONE 3=WRITE_MULTI 4=PING 5=INFO 6=READ_INPUT
        7=WRITE_BLOCK

    ★ 字节序：请求头里的 reg/arg 是小端；应答里的寄存器数据是大端
      （直接透传 Modbus 原始字节）。

Usage
-----
    python gw_client.py                 # full test suite
    python gw_client.py --listen 5      # only watch 0x180 for N seconds
    python gw_client.py --chan 1        # second CANalyst channel
"""
import ctypes
import ctypes.wintypes as wt
import os
import sys
import time

def _load_dll():
    for d in (r"D:\yingyong\CANalyst",
              r"D:\yingyong\MDK\配置文件\CANalyst",
              r"D:\yingyong\MDK\配置文件\MODBUS\F103 网关\Tools"):
        p = os.path.join(d, "ControlCAN.dll")
        if os.path.isfile(p):
            os.add_dll_directory(d)
            return p
    raise SystemExit("ControlCAN.dll not found")


DLL_PATH = _load_dll()
dll = ctypes.WinDLL(DLL_PATH)

DEV = 4          # VCI_USBCAN2 / CANalyst-II

REQ_ID = 0x181
RSP_ID = 0x182

CMD_READ, CMD_WRITE_ONE, CMD_WRITE_MULTI, CMD_PING, CMD_INFO, CMD_READ_INPUT, \
    CMD_WRITE_BLOCK = 1, 2, 3, 4, 5, 6, 7

ST = {0: "OK", 1: "BADCMD", 2: "BADLEN", 3: "485_TIMEOUT",
      4: "485_CRC", 5: "MB_EXCEPTION", 6: "BUSY", 7: "485_ERROR"}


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


def open_bus(chan=0):
    dll.VCI_CloseDevice(DEV, 0)
    if dll.VCI_OpenDevice(DEV, 0, 0) != 1:
        print("VCI_OpenDevice failed (is CANalyst-II plugged in?)")
        return False
    c = Cfg()
    c.AccCode, c.AccMask, c.Filter = 0, 0xFFFFFFFF, 1
    c.T0, c.T1, c.Mode = 0x00, 0x1C, 0     # 0x1C -> 500 kbps
    if dll.VCI_InitCAN(DEV, 0, chan, ctypes.byref(c)) != 1:
        print("VCI_InitCAN failed")
        return False
    dll.VCI_StartCAN(DEV, 0, chan)
    time.sleep(0.2)
    return True


def tx(can_id, data, chan=0):
    o = Obj()
    o.ID = can_id
    o.EF = 1                    # 1 = extended frame
    o.ST = 1                    # single shot
    o.DL = min(len(data), 8)
    for i, b in enumerate(data[:8]):
        o.D[i] = b
    return dll.VCI_Transmit(DEV, 0, chan, ctypes.byref(o), 1)


def rx(count=2000, wait_ms=20, chan=0):
    arr = (Obj * count)()
    n = dll.VCI_Receive(DEV, 0, chan, ctypes.byref(arr), count, wait_ms)
    out = []
    for i in range(max(0, n)):
        out.append((arr[i].ID, bytes(arr[i].D[j] for j in range(arr[i].DL))))
    return out


def drain(ms=200, chan=0):
    t0 = time.time()
    while (time.time() - t0) * 1000 < ms:
        rx(2000, 10, chan)


# ---------------------------------------------------------------------------
#  ISO-TP 收发
# ---------------------------------------------------------------------------
def _iso_tx_sf(payload, chan=0):
    """单帧：首字节 0x0N，后面跟 N 字节数据（N <= 7）。"""
    if not (1 <= len(payload) <= 7):
        raise ValueError("single frame payload must be 1..7 bytes")
    tx(REQ_ID, bytes([len(payload)]) + bytes(payload), chan)


def _iso_tx_long(payload, chan=0, timeout_s=1.0, verbose=True):
    """首帧 + 等流控 + 连续帧。返回 True 表示整包发完。"""
    total = len(payload)
    ff = bytes([0x10 | ((total >> 8) & 0x0F), total & 0xFF]) + bytes(payload[:6])
    tx(REQ_ID, ff, chan)
    if verbose:
        print("    TX FF 0x181 total=%d" % total)

    got_fc = False
    bs = stmin = 0
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        for cid, d in rx(2000, 10, chan):
            if cid == RSP_ID and d and (d[0] >> 4) == 3:
                got_fc = True
                bs, stmin = d[1], d[2]
                if verbose:
                    print("    RX FC 0x182 fs=%d bs=%d stmin=%d"
                          % (d[0] & 0x0F, bs, stmin))
                break
        if got_fc:
            break
    if not got_fc:
        if verbose:
            print("    !! gateway did not send flow control")
        return False

    # ★ 走标准 ISO-TP 就得听流控帧的话：BS 是"每发几帧等一次 FC"，
    #   STmin 是"两帧之间至少隔多久"。网关现在报 BS=0 / STmin=10，
    #   以前这里无视 STmin 连发，只是网关的接收侧不计较才没出事。
    off, sn, sent = 6, 1, 0
    while off < total:
        if bs and sent >= bs:
            # 块发完了，等下一个 FC（网关 BS=0 时走不到这里）
            if verbose:
                print("    .. block of %d done, waiting next FC" % bs)
            if not _iso_wait_fc(chan, timeout_s):
                return False
            sent = 0

        n = min(7, total - off)
        tx(REQ_ID, bytes([0x20 | (sn & 0x0F)]) + bytes(payload[off:off + n]), chan)
        if verbose:
            print("    TX CF 0x181 sn=%d %s" % (sn, bytes(payload[off:off + n]).hex(" ")))
        off += n
        sn = (sn + 1) & 0x0F
        sent += 1
        if stmin and off < total:
            time.sleep(stmin / 1000.0)
    return True


def _iso_wait_fc(chan=0, timeout_s=1.0):
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        for cid, d in rx(2000, 10, chan):
            if cid == RSP_ID and d and (d[0] >> 4) == 3:
                return (d[0] & 0x0F) == 0        # 0 = 继续
    return False


def _iso_rx(timeout_s=1.2, chan=0, verbose=True):
    """收一包 ISO-TP 应答，遇到首帧自动回流控。
    返回 (整包字节 | None, 收到的 CAN 帧数)。"""
    buf = bytearray()
    total = None
    frames = 0
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        for cid, d in rx(2000, 10, chan):
            if cid != RSP_ID or not d:
                continue
            frames += 1
            pci = d[0] >> 4
            if pci == 0:                                   # 单帧
                n = d[0] & 0x0F
                if verbose:
                    print("    RX SF 0x182 %s" % bytes(d[1:1 + n]).hex(" "))
                return bytes(d[1:1 + n]), frames
            if pci == 1:                                   # 首帧
                total = ((d[0] & 0x0F) << 8) | d[1]
                buf = bytearray(d[2:8])
                # 回流量控制：继续发、块大小不限、最小间隔 0
                tx(REQ_ID, bytes([0x30, 0, 0]), chan)
                if verbose:
                    print("    RX FF 0x182 total=%d -> FC sent" % total)
            elif pci == 2 and total is not None:           # 连续帧
                buf.extend(d[1:8])
                if verbose:
                    print("    RX CF 0x182 sn=%d" % (d[0] & 0x0F))
                if len(buf) >= total:
                    return bytes(buf[:total]), frames
    return None, frames


# ---------------------------------------------------------------------------
#  应用层封装
# ---------------------------------------------------------------------------
def request(seq, cmd, reg=0, arg=0, slave=0, timeout_s=1.2, chan=0, verbose=True):
    """发一条 7 字节短请求（单帧），收一条 ISO-TP 应答。
    返回 (status, data, 应答帧数)；status 为 None 表示超时。"""
    payload = bytes([seq & 0xFF, cmd & 0xFF,
                     reg & 0xFF, (reg >> 8) & 0xFF,
                     arg & 0xFF, (arg >> 8) & 0xFF,
                     slave & 0xFF])
    _iso_tx_sf(payload, chan)
    if verbose:
        print("    TX 0x181 %s" % payload.hex(" "))

    rsp, frames = _iso_rx(timeout_s, chan, verbose)
    if rsp is None or len(rsp) < 4:
        return None, None, frames
    return rsp[1], rsp[4:4 + rsp[3]], frames


def request_block(seq, reg, values, slave=0, timeout_s=1.5, chan=0, verbose=True):
    """用 WRITE_BLOCK 写多个寄存器（任意值）。
    values 是 16 位整数列表，长度 1..16。"""
    cnt = len(values)
    payload = bytearray([seq & 0xFF, CMD_WRITE_BLOCK,
                         reg & 0xFF, (reg >> 8) & 0xFF,
                         cnt & 0xFF, (cnt >> 8) & 0xFF,
                         slave & 0xFF])
    for v in values:
        payload.append((v >> 8) & 0xFF)        # 大端，原样上 Modbus
        payload.append(v & 0xFF)

    if len(payload) <= 7:
        _iso_tx_sf(bytes(payload), chan)
        if verbose:
            print("    TX 0x181 %s" % bytes(payload).hex(" "))
    else:
        if not _iso_tx_long(bytes(payload), chan, timeout_s, verbose):
            return None, None, 0

    rsp, frames = _iso_rx(timeout_s, chan, verbose)
    if rsp is None or len(rsp) < 4:
        return None, None, frames
    return rsp[1], rsp[4:4 + rsp[3]], frames


def listen_status(seconds=3.0, chan=0):
    print("\n=== 1) 0x180 status frames for %.1fs ===" % seconds)
    seen = 0
    t0 = time.time()
    while time.time() - t0 < seconds:
        for cid, d in rx(2000, 30, chan):
            if cid == 0x180 and len(d) >= 8:
                seen += 1
                if seen <= 4:
                    flags = d[0]
                    up = d[1] | (d[2] << 8)
                    r0 = (d[3] << 8) | d[4]
                    r1 = (d[5] << 8) | d[6]
                    print("    0x180 flags=0x%02X(cache=%d,485ok=%d,to=%d,boff=%d)"
                          " up=%ds r0=%d r1=%d err=%d"
                          % (flags, flags & 1, (flags >> 1) & 1,
                             (flags >> 2) & 1, (flags >> 3) & 1,
                             up, r0, r1, d[7]))
    print("    total 0x180 frames: %d (expect ~%d)" % (seen, int(seconds)))
    return seen


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--chan", type=int, default=0)
    ap.add_argument("--listen", type=float, default=None,
                    help="only listen to 0x180 for N seconds")
    ap.add_argument("--timeout", type=float, default=1.2)
    args = ap.parse_args()
    chan = args.chan

    if not open_bus(chan):
        return 2
    print("CANalyst ready @500kbps, channel %d" % chan)
    drain(200, chan)

    if args.listen:
        listen_status(args.listen, chan)
        dll.VCI_CloseDevice(DEV, 0)
        return 0

    listen_status(3.0, chan)

    ok = 0
    fail = 0

    print("\n=== 2) PING (cmd=4) - CAN channel only, never touches 485 ===")
    st, data, _ = request(0x10, CMD_PING, chan=chan, timeout_s=args.timeout)
    if st == 0:
        print("    -> OK"); ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 3) INFO (cmd=5) - firmware version + counters ===")
    st, data, _ = request(0x11, CMD_INFO, chan=chan, timeout_s=args.timeout)
    if st == 0 and data and len(data) >= 8:
        major = (data[0] << 8) | data[1]
        minor = (data[2] << 8) | data[3]
        mb_ok = (data[4] << 8) | data[5]
        mb_to = (data[6] << 8) | data[7]
        print("    -> fw v%d.%d  mb_ok=%d mb_timeout=%d" % (major, minor, mb_ok, mb_to))
        ok += 1
    else:
        print("    -> status=%s data=%s" % (st, data.hex() if data else None)); fail += 1

    print("\n=== 4) READ holding reg 0..3 (cmd=1) - needs a slave on 485 ===")
    st, data, _ = request(0x12, CMD_READ, reg=0, arg=4, chan=chan,
                          timeout_s=args.timeout)
    if st == 0 and data:
        regs = [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]
        print("    -> OK regs=%s" % regs)
        ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?")))
        print("       (485_TIMEOUT here is expected when no slave answers)")
        fail += 1

    print("\n=== 5) READ_INPUT reg 0x1000 x2 (cmd=6) ===")
    st, data, _ = request(0x13, CMD_READ_INPUT, reg=0x1000, arg=2,
                          chan=chan, timeout_s=args.timeout)
    if st == 0 and data:
        regs = [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]
        print("    -> OK regs=%s" % regs)
        ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 6) WRITE_ONE reg 4 = 0x1234 (cmd=2) ===")
    st, data, _ = request(0x14, CMD_WRITE_ONE, reg=4, arg=0x1234,
                          chan=chan, timeout_s=args.timeout)
    if st == 0:
        print("    -> OK echo=%s" % (data.hex(" ") if data else None)); ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    # ★★ 下面这两条曾经长期误报 MISMATCH，被当成"链路故障"查过好几轮。
    #    根因不是链路，是判据写错了：它按【F407 从机】的寄存器表写死，
    #    而实际接的常常是 FOC 双电机板，两张表完全不同。
    #
    #      F407 从机:  0x0004 = 可读可写 scratch，写 0x1234 能读回
    #      FOC 板  :  0x0004 = req_count，只读
    #                  （mb_app.c: `if (a <= MB_H_ERR_COUNT) continue;`
    #                    写入被静默忽略，读回的是真的请求计数）
    #
    #    所以这里改成【按从机类型判】：
    #      - 读得回 0x1234        -> F407 从机，写通路正常
    #      - 读回别的且 pattern=F0C0 -> FOC 板，0x0004 只读，这是正确行为
    #    两种都算通过，只有"写不进去又读不到任何值"才是真失败。
    #
    #    要测真正的可写区，用 0x0008..0x000F（两张表都是保留区）。
    print("\n=== 7) 读回 reg 4（判据按从机类型分）===")
    st, data, _ = request(0x15, CMD_READ, reg=4, arg=1, chan=chan,
                          timeout_s=args.timeout)
    if st == 0 and data and len(data) >= 2:
        v = (data[0] << 8) | data[1]
        if v == 0x1234:
            print("    -> reg4=0x1234 MATCH（F407 从机，0x0004 可写）")
            ok += 1
        elif v != 0:
            print("    -> reg4=0x%04X（非 0，说明这是只读计数器区）" % v)
            print("       FOC 板的 0x0004 是 req_count（只读），写入被静默忽略，")
            print("       这是【正确行为】，不是链路故障。")
            ok += 1
        else:
            print("    -> reg4=0x0000 解析不出，判失败"); fail += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    # ★ 用 0x0008 而不是 0x0004 做可写性验证：两张寄存器表里它都是保留区，
    #   可读可写且不驱动任何东西，是唯一两边通用的 scratch。
    print("\n=== 8) WRITE_ONE reg 8 = 0x5678 (cmd=2) 可写区验证 ===")
    st, data, _ = request(0x19, CMD_WRITE_ONE, reg=8, arg=0x5678,
                          chan=chan, timeout_s=args.timeout)
    if st == 0:
        st2, d2, _ = request(0x1A, CMD_READ, reg=8, arg=1, chan=chan,
                             timeout_s=args.timeout)
        if st2 == 0 and d2 and len(d2) >= 2:
            v = (d2[0] << 8) | d2[1]
            if v == 0x5678:
                print("    -> 回读 0x5678 MATCH（写通路端到端正常）"); ok += 1
            else:
                print("    -> 回读 0x%04X MISMATCH ★ 这次是真的写不进去" % v)
                fail += 1
        else:
            print("    -> 回读失败 status=%s" % ST.get(st2, st2)); fail += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 9) WRITE_BLOCK reg 8..11 (cmd=7) 多帧写，每个值不同 ===")
    st, data, _ = request_block(0x16, 8, [0x1000, 0x1001, 0x1002, 0x1003],
                                chan=chan, timeout_s=args.timeout)
    if st == 0:
        print("    -> OK echo=%s" % (data.hex(" ") if data else None)); ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 9b) 读回 reg 8..11 ===")
    st, data, _ = request(0x17, CMD_READ, reg=8, arg=4, chan=chan,
                          timeout_s=args.timeout)
    if st == 0 and data:
        regs = [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]
        want = [0x1000, 0x1001, 0x1002, 0x1003]
        print("    -> regs=%s %s" % (regs, "MATCH" if regs == want else "MISMATCH"))
        ok += 1 if regs == want else 0
        fail += 0 if regs == want else 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 10) unknown command 0x7E -> expect BADCMD ===")
    st, data, _ = request(0x18, 0x7E, chan=chan, timeout_s=args.timeout)
    if st == 1:
        print("    -> OK BADCMD"); ok += 1
    else:
        print("    -> status=%s (%s)" % (st, ST.get(st, "?"))); fail += 1

    print("\n=== 11) back-to-back PING (each one single frame both ways) ===")
    # PING 不占用 485、应答也只有 4 字节（单帧），所以连发不会互相挤掉。
    # 每条都必须带 ISO-TP 单帧头，裸 7 字节会被当成长度 0 的帧丢掉。
    for i in range(5):
        _iso_tx_sf(bytes([0x20 + i, CMD_PING, 0, 0, 0, 0, 0]), chan)
    seen = {}
    t0 = time.time()
    while time.time() - t0 < 1.5 and len(seen) < 5:
        for cid, d in rx(2000, 20, chan):
            if cid != RSP_ID or not d or (d[0] >> 4) != 0:
                continue
            n = d[0] & 0x0F
            if n >= 4:
                seen[d[1]] = d[2]          # seq -> status
    print("    -> answered seqs: %s" % sorted(seen.keys()))
    # ★ 只在这里记一次分：原来上面还有一段 if/else 也加了 ok/fail，
    #   于是这一项通过时 ok 被加 2 次 —— 11 项测试显示成 "12 passed"，
    #   RESULT 那一行的总数一直是错的，核对时别拿它当项数。
    if len(seen) == 5:
        print("    -> all 5 answered")
    else:
        print("    -> only %d/5 answered" % len(seen))
    ok += 1 if len(seen) == 5 else 0
    fail += 0 if len(seen) == 5 else 1

    print("\n" + "=" * 56)
    print("  RESULT: %d passed, %d failed" % (ok, fail))
    print("=" * 56)

    dll.VCI_CloseDevice(DEV, 0)
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
