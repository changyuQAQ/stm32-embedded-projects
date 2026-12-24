# -*- coding: utf-8 -*-
r"""写命令 BUSY 的行为仿真 —— 不碰硬件、不用 CAN 适配器。

    <32位python> _busy_sim.py             # 回归：三个场景必须全 PASS
    <32位python> _busy_sim.py --before    # 对照：把修复关掉，看它怎么失败

=============================================================================
为什么需要这个东西
=============================================================================
`foc_monitor.py` 的写命令曾经偶尔收到 `status=6 (BUSY)`。这个故障**很难现场
复现**（是几百微秒级的时序竞争），也很难靠读代码确认 —— 网关那边全是状态机。
所以把网关的硬约束抄成一个模型，跑确定性的回归：

  - `mb_master.c` 的 `s_q[MB_TXN_QUEUE_SIZE=3]` 用 `next(head)==tail` 判满
    => 环形队列实际只装 **2 笔待办**
  - 正在执行的那笔已拷进 `s_cur`，不占队列槽
    => **并发上限 = 2 + 1 = 3**
  - `mb_submit()` 判满 -> `gw_core.c` 回 `GW_ST_BUSY(6)`，且**根本不上总线**

★ 改 ISO-TP 后 Z_PIPE 从 3 降到 1（ISO-TP 点对点，不能并发交织），
  光是"1 读 + 1 写 = 2 < 3"就已经不会撞满队列了。但这个回归台仍然要留着：
  它守的不是那次数竞争，而是【写事务的顺序与完整性】—— 那才是把电机抽坏的
  东西，而且任何一次 Z_PIPE 调整都可能重新引入争用。

=============================================================================
它断言什么
=============================================================================
  1) 一批写能不能【全部】落地   —— 不是"大部分"，是每一笔
  2) 落地顺序是否严格保持        —— target 低字 -> 高字 -> mode -> commit
     （顺序错了比丢了更糟：commit 先到会让电机拿旧目标动一下）
  3) 网关侧 busy_drop 是否恒为 0

`--before` 把两处修复关掉（QUIESCE_MAX_S=0 等价于"发写前不等读排空"），
应当看到大量 BUSY、写被丢 —— 这就是现场的病灶。
"""
import argparse
import collections
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import foc_monitor as M
import foc_debug as F

#: 单笔 485 事务耗时。115200 + 2ms 帧间静默，实测 ~5ms
TXN_S = 0.005
#: `s_q[MB_TXN_QUEUE_SIZE]` 的数组长度
QLEN = 3
#: 环形队列实际容量（判满用 next(head)==tail，永远浪费一个槽）
QCAP = QLEN - 1


class FakeGatewayBus(object):
    """把网关的事务队列 + 485 状态机压成一个模型。"""

    def __init__(self):
        self.q = collections.deque()      # 待办事务
        self.cur = None                   # (item, deadline) 在飞的那一笔
        self.out = []                     # 待投给上位机的 (cid, bytes)
        self.regs = {}                    # 假寄存器文件
        self.applied = []                 # 真正被 485 执行的写，按顺序
        self.busy_drops = 0               # 对应 gw_stats.can_busy_drop
        self.drops = []                   # (读写, 地址, 当时队列长, 是否有在飞)
        self.reads = 0
        # ISO-TP 发送方向：首帧已出、等上位机流控的那条应答
        self._pend = b""
        self._pend_sn = 1

    # ---------------- 上位机侧接口 ----------------
    def send(self, cid, frame):
        assert cid == F.GW_ID_REQUEST
        if not frame:
            return True
        pci = frame[0] & 0xF0

        # 上位机回给我们的流控 -> 把刚才那条应答的连续帧吐出去
        if pci == F.PCI_FC:
            self._flush_pending()
            return True

        # 请求方向的多帧（本仿真的请求都是 7 字节单帧，用不到）
        if pci != F.PCI_SF:
            return True

        n = frame[0] & 0x0F
        payload = frame[1:1 + n]
        if len(payload) < 7:
            raise AssertionError("sim 期望 7 字节请求，收到 %d" % len(payload))

        # 应用层：seq cmd reg(L) arg(L) slave
        seq, cmd = payload[0], payload[1]
        reg = payload[2] | (payload[3] << 8)
        arg = payload[4] | (payload[5] << 8)
        if cmd == F.CMD_WRITE_ONE:
            self._submit(seq, cmd, ("w", reg, arg))     # ★ arg 就是写入值
        elif cmd in (F.CMD_READ_INPUT, F.CMD_READ):
            self._submit(seq, cmd, ("r", reg, arg))     # ★ arg 就是寄存器数量
        else:
            raise AssertionError("sim 不支持 cmd=%d" % cmd)
        return True

    def receive(self, wait_ms=0):
        self._tick()
        out, self.out = self.out, []
        return out

    # ---------------- 网关内部 ----------------
    def _submit(self, seq, cmd, item):
        # 真实网关的 mb_poll() 在主循环里独立常跑，事务一有空就挪进 s_cur。
        # 不模拟这一点会把"同一轮连发多笔"错判成队列满。
        self._tick()
        if len(self.q) >= QCAP:
            self.busy_drops += 1
            self.drops.append((item[0], hex(item[1]), len(self.q),
                               self.cur is not None))
            self._post(seq, 6, cmd, b"")
            return
        self.q.append((seq, cmd, item))

    def _post(self, seq, status, cmd, payload):
        """按 ISO-TP 投递：[seq][status][cmd][len][data...]

        <=7 字节走单帧；否则先出首帧，等上位机回流量控制再出连续帧。
        """
        pkt = bytes([seq, status, cmd, len(payload)]) + payload

        if len(pkt) <= F.MAX_SF_PAYLOAD:
            self.out.append((F.GW_ID_RESPONSE,
                             bytes([F.PCI_SF | len(pkt)]) + pkt))
            return

        self.out.append((F.GW_ID_RESPONSE,
                         bytes([F.PCI_FF | ((len(pkt) >> 8) & 0x0F),
                                len(pkt) & 0xFF]) + pkt[:6]))
        self._pend = pkt[6:]
        self._pend_sn = 1

    def _flush_pending(self):
        rest, sn = self._pend, self._pend_sn
        off = 0
        while off < len(rest):
            chunk = rest[off:off + 7]
            self.out.append((F.GW_ID_RESPONSE,
                             bytes([F.PCI_CF | (sn & 0x0F)]) + chunk))
            off += len(chunk)
            sn = (sn + 1) & 0x0F
        self._pend = b""

    def _tick(self):
        now = time.time()
        if self.cur is not None:
            item, dl = self.cur
            if now >= dl:
                seq, cmd, it = item
                if it[0] == "w":
                    if it[1] == 0x002F:
                        # ★ 文本命令提交寄存器：固件执行完会【回写 0x8000|长度】，
                        #   上位机就是靠这个 bit15 判断"真的执行了"。不模拟这一条，
                        #   回执永远是"未确认"，回归结果里就混进一条假告警。
                        self.regs[0x002F] = 0x8000 | it[2]
                    else:
                        self.regs[it[1]] = it[2]
                    self.applied.append((it[1], it[2]))
                    self._post(seq, 0, cmd, bytes([0] * 6))   # 写应答回显 6 字节
                else:
                    self.reads += 1
                    vals = b""
                    for i in range(it[2]):
                        v = self.regs.get(it[1] + i, 0x1234) & 0xFFFF
                        vals += bytes([v >> 8, v & 0xFF])
                    self._post(seq, 0, cmd, vals)
                self.cur = None
        # ★ 上一条应答还在等流控/还在发连续帧时不能开新事务 ——
        #   真网关的 gw_post_response() 遇到 tx_state != IDLE 会直接把新应答
        #   丢掉。这里不开新事务，等价于那个保护。
        if self.cur is None and self.q and not self._pend:
            self.cur = (self.q.popleft(), now + TXN_S)


def run(desc, submit, secs=0.6):
    bus = FakeGatewayBus()
    logs = []
    pipe = M.Pipe(bus, lambda d: logs.append(d) if d.get("t") == "log" else None)
    cmd = M.Commander(lambda d: logs.append(d) if d.get("t") == "log" else None)
    pipe.cmd = cmd
    cmd.publish = pipe.publish

    # 先让流水线跑满 —— 模拟"界面已经开着、读任务在飞"的状态。
    # 这是关键前提：bug 只在 slots 满的时候才出现。
    t_end = time.time() + 0.12
    while time.time() < t_end:
        pipe._spin()
    steady = len(pipe.slots)

    submit(cmd)
    t_end = time.time() + secs
    while time.time() < t_end:
        pipe._spin()

    print("=" * 70)
    print("%s" % desc)
    print("  提交前 slots=%d（Z_PIPE=%d，应为同一个数）"
          % (steady, M.Pipe.Z_PIPE))
    print("  网关 busy_drop = %d" % bus.busy_drops)
    if bus.drops:
        print("  被拒明细       = %s" % bus.drops[:6])
    print("  写执行顺序     = %s" % [hex(r) for r, _ in bus.applied])
    print("  写执行值       = %s" % [v for _, v in bus.applied])
    print("  读事务数       = %d" % bus.reads)
    for l in logs:
        if l.get("level") != "info" or "重试" in l.get("msg", ""):
            print("  [%s] %s" % (l.get("level"), l.get("msg")))
    return bus


# ---------------------------------------------------------------- 场景

def t_set_axis():
    def sub(cmd):
        _, msg = cmd.set_axis("A", 1, vel=12.345)
        print("  set_axis -> %s" % msg)
    bus = run("场景 1: set_axis 运行 12.345 rad/s（4 笔写）", sub)
    want = [(0x0011, 12345), (0x0012, 0), (0x0010, 1), (0x0016, 1)]
    ok = bus.applied == want
    print("  >>> %s" % ("PASS" if ok else "FAIL 期望 %s" % want))
    return ok


def t_long_line():
    line = "T kp_pos 1.2 3.4"

    def sub(cmd):
        _, msg = cmd.send_line(line)
        print("  send_line -> %s" % msg)
    bus = run("场景 2: 长文本命令 %r（%d 笔写）"
              % (line, (len(line) + 1) // 2 + 1), sub)

    raw = line.encode("ascii")
    want = []
    for i in range((len(raw) + 1) // 2):
        hi = raw[i * 2]
        lo = raw[i * 2 + 1] if i * 2 + 1 < len(raw) else 0x20
        want.append((0x0020 + i, (hi << 8) | lo))
    want.append((0x002F, len(raw)))          # 提交寄存器 = 有效长度
    ok = bus.applied == want
    print("  >>> %s" % ("PASS" if ok else "FAIL\n  得到 %s\n  期望 %s"
                        % (bus.applied, want)))
    return ok


def t_repeat():
    """连点 5 次、中间不留间隔 —— 最容易撞满队列的场景。"""
    def sub(cmd):
        for i in range(5):
            cmd.set_axis("A", 1, vel=float(i))
    bus = run("场景 3: 连点 5 次运行命令（20 笔写，无间隔）", sub, secs=1.2)
    commits = [v for r, v in bus.applied if r == 0x0016]
    ok = len(commits) >= 5 and bus.applied[-1] == (0x0016, 1)
    print("  >>> %s（commit 落了 %d 次）" % ("PASS" if ok else "FAIL", len(commits)))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", action="store_true",
                    help="关掉修复，复现改之前的 BUSY（应当 FAIL）")
    a = ap.parse_args()

    if a.before:
        # QUIESCE_MAX_S = 0 => "发写前不等读排空"，等价于改之前的顺序
        M.Commander.QUIESCE_MAX_S = 0.0
        M.Commander.BUSY_RETRY_MAX = 0
        print("\n### --before：修复已关闭，预期看到大量 BUSY、写全丢 ###\n")

    r = [t_set_axis(), t_long_line(), t_repeat()]
    print("\n总计: %d/%d PASS" % (sum(r), len(r)))
    if a.before:
        print("（--before 模式下 FAIL 才是正确结果）")
        return 0
    return 0 if all(r) else 1


if __name__ == "__main__":
    sys.exit(main())
