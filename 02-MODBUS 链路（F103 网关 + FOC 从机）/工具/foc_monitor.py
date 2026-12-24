# -*- coding: utf-8 -*-
r"""
FOC 调试台 v2 —— 一个文件、一个窗口：只显示关键参数，不下波形

    <32位 python> foc_monitor.py            # 真实硬件
    <32位 python> foc_monitor.py --sim      # 没有硬件，验界面
    <32位 python> foc_monitor.py --hz 20    # 指定遥测刷新率

浏览器自动打开 http://127.0.0.1:8771/

=============================================================================
为什么 v2 和 v1（foc_debug.py）并存，而不是直接改它
=============================================================================
v1 的定位是"全功能台架"：两个轴的滚动波形、事务统计、日志、命令框。
现场反馈的是两个具体问题：

  1) **"转速更新太慢了"** —— v1 实测 1.00 Hz（`/api/stream` 里 tele 的速率）。
  2) 界面上的东西比实际用的多（波形占了大半屏，但有 VOFA+ 做波形了）。

所以 v2 只做一件事：把关键参数**尽快**刷新出来，并保留下命令的能力。

=============================================================================
★ 那条 1 Hz 的真相（历史结论已被推翻两次，这里记最终版）
=============================================================================
第一版归因："F103 CAN 物理层缺陷，某一片恒定晚 870ms"。→ 错的。
第二版归因："`gw_frag_poll()` 每拍只推一片，第 2 片撞上主循环阻塞被压后，
             所以单笔锁死 ~1 秒，只能靠并发多笔绕开"。→ 现象描述对，根因不对。

最终定位（2026-10-30）：根因是【自定义分片协议本身】。
  0x182 上一帧只装 3 字节数据，一个 20 字节应答要 11 帧，全塞进 16 深的
  发送环；而环里三帧同 ID 时 bxCAN 按【邮箱号】仲裁，新帧进邮箱 0 会插到
  还排在 1/2 号邮箱里的旧帧前面 —— 落地就是乱序，接收侧按 seq 一校验就
  作废，于是"某一片迟到/丢失"在时间上看起来是随机的。

修法：把 0x181/0x182 换成标准 ISO-TP（ISO 15765-2）。
  · 单帧装 7 字节、连续帧装 7 字节 → 20 字节应答只要 3 帧，压不到环边界；
  · `CAN1_TxPoll()` 改成严格按序：上一帧 RQCP 没置位就不塞新帧，
    从根上消除"三邮箱同 ID 乱序"。
  · 于是【串行、单笔】就够了：实测 **~150 Hz、0 丢帧**（原来 1 Hz）。

★ 所以 Z_PIPE 现在是 1，不是 4。ISO-TP 是点对点、按序的，同一通道同一
  时刻只能有一个传输；多笔并发会让首帧/连续帧交织，接收端按序号校验
  直接作废。串行反而更快 —— 因为单笔从 ~1000ms 降到了 ~6.6ms。

=============================================================================
流水线怎么做的（这是本文件与 v1 最本质的区别）
=============================================================================
v1：发一笔 -> 等它收齐 -> 再发下一笔。

v2：同一个 seq 空间里挂 Z_PIPE 笔在飞（现在是 1）。收到应答就按 seq 归位；
    UI 每 PUSH_HZ 把"最新的完整快照"推给页面。

    ★ 为什么仍保留 seq + 按 seq 归位的结构：一来 ISO-TP 的应用层包自带 seq
      （第 0 字节），核对很便宜；二来以后要放开并发（比如给多通道/多网关）
      时这套骨架不用重写。
    ★ 为什么深度只能取 1：见上面"最终定位"。网关只有一个应答缓冲
      (`s_pkt_buf`)，前一条还在发连续帧时来新请求，`gw_post_response()`
      会直接把新应答丢掉（`can_tx_evict++`），因为正在发的连续帧就是从
      那块内存取数据。

=============================================================================
参数取舍：只显示"看一眼就知道正不正常"的那些
=============================================================================
每个轴 6 个：模式 / 转速 / 平均转速 / 位置 / Uq / Iq。
    转速 (0x1011-2) 和位置 (0x1013-4) 是 32 位、单位"毫"（×1000），
    低字在前 —— 与 mb_app.h 的 put_i32 一致。
    Uq 是 int16，单位 mV，要按有符号解释（否则 -0.3V 会显示成 65.2V）。
    Iq 是 int16 mA（0x1004/0x1005/0x1006/0x1007，两轴各"实测 + 目标"），
    也按有符号解释。

    ★ 平均转速在【这一侧】算，不走固件（1 秒时间窗，按到达时间戳出窗）：
      它是纯显示口径。链路的丢帧、推送间隔抖动、浏览器标签页被降频，
      全都发生在这侧；固件算的"控制环平均"和用户在屏幕上看到的必然是
      两个数。窗口没填满时前面加 '~'，不冒充稳态值。
    ★ Iq 为什么要"实测 + 目标"成对读：这两个数语义上就是一对，分两笔读会
      出现"实测是新的、目标是旧的"这种拼起来的假对比。一笔 2 寄存器刚好。

公共 3 个：温度 / 状态位 / 主循环频率。
    这几项决定"为什么不动"，比波形有用得多。

★ 不显示波形是刻意的：波形走 VOFA+（COM12，200Hz，不经 CAN/485）。
  在 20Hz 的遥测里画电流波形只会得到一个混叠得很漂亮的假图。

=============================================================================
调试命令是怎么接进来的（v3）
=============================================================================
界面上的"调试命令"框把整行命令原样写进固件的保持寄存器 0x0020..0x002F
（30 个字符 + 一个提交寄存器），固件侧调【同一个】exec_line() ——
也就是串口那个解析器。于是串口能敲的这里都能敲，不存在两份参数表。

    ★ 为什么不是"一个参数一个寄存器"：那要固件再抄一份参数表（名字/量纲/
      上下限），两份表迟早分叉，而"改了一个参数却没生效"最难查。
    ★ 回执：固件执行完把 0x002F 写成 0x8000|长度，界面上会显示"已执行"还是
      "未确认"。命令的【返回值】仍然打在串口 COM12 上（本工具不读串口）。

=============================================================================
2026-10-23 界面改版（简约版）
=============================================================================
1) 观感：去掉暗色卡片墙、圆角色块和全大写字母标签。改成浅色近单色相 ——
   细线分隔代替卡片，一个强调色，字号只靠层级不靠颜色。信息密度不变。

2) 版面：主板块放【双轴的转速调试 / 位置设置 / 实时转速 / Uq / Iq】，
   右侧一栏是【调试参数】。原来的公共卡片（温度/状态位/帧统计）收进头部
   那一行细字里，因为它们只在"为什么不动"的时候才有人看。

3) 平均转速窗口 1 s -> 2 s。窗口仍按【到达时间戳】截，不数样本个数：
   链路抖动时"最近 N 个"可能覆盖 0.3s 也可能 3s，那个数没法拿去比目标。
   ★ 2 s 比 1 s 更能压住抖动，代价是变化后要等 2 s 才稳定下来 —— 所以：
     - 窗口没填满时前缀 '~'（这个数还没稳，不是稳态值）；
     - 模式切换、以及从本页下发命令时，窗口【清零重新累计】，
       否则刚改完目标的那 2 秒里，显示的是一段旧数据的平均值。

4) 参数面板：每一行是固件一个 'T' 子键（外加 'V' 的 Uq 上限），
   初始值取自固件源码的 FOC_* 宏 —— 是【代码默认值】，不是从板子读回的
   当前值（本工具不读文本参数，只能下发）。改过的行会高亮，
   "恢复默认"只改输入框、不发送；"下发"把这一行拼成命令发出去。

   ★ 30 字符的坑：命令缓冲是 15 个寄存器 × 2 字符 = 30。'T bf' 三个六位
     小数按全精度是 31 字符，差一个就进不去，而固件的拒绝理由是"空或太长"，
     回执里根本看不出是哪个毛病。所以界面先算长度：放不下就把小数位逐级
     收缩（'T bf A 0.021016 …' -> 'T bf A 0.02102 …'），并在日志里注明
     "小数位已收缩"；还放不下就明说，不把问题丢给固件。

5) 位置读数：每轴只有【一个】"位置 rad"，含义是"本轴这一次运行累计走了
   多少 rad"，零点在武装完成那一刻建立。它和转速并排、同样字号 ——
   这两个是主要观察量，其余四个（平均转速 / Iq 实测 / Iq 目标 / Uq）小一号。

   ★ 同步从机的位置【由固件换算到主机坐标系后再上报】（foc_axis.c 的
     ax_pos_report），所以两轴读数天然同口径：主机走到 2 附近，从机也该在
     2 附近，两个数之间的差就是此刻的位置误差。以前从机报的是它自己的
     pos_zero 系（零点取自它自己武装那一刻），两轴武装不同时读数就差一个
     常数偏置，看着像"从机还停在 100 多"。
   ★ 未武装时显示 '--'，不出数。此时没有合法的运行里程（编码器从开机起的
     绝对角，或者编码器掉线、位置不可信）。
   ★ 切模式后 '--' 会持续到对齐完成（最长 3 s），因为固件在切模式时清掉
     零点标志（ResetState），重新武装才重建。连续点「定位」不会触发，
     因为固件对同模式的切换是幂等的。
"""

import argparse
import json
import os
import queue
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import foc_debug as F       # CAN 协议、Gateway、CanBus 只在这一处实现


# =============================================================================
#  流水线轮询器 —— 本文件的核心
# =============================================================================

def now_push_ready(last, hz):
    """到点该推页面了吗（单独提出来，好让两条 return 路径共用）。"""
    return (time.time() - last) >= 1.0 / hz


class Pipe(object):
    """把遥测拆成【多个 2 寄存器的读】串行轮转，按 seq 归位。

    =========================================================================
     ★ 为什么是"每笔只读 2 个寄存器"
    =========================================================================
    纯粹是【显示口径】的选择，不是链路限制：2 个寄存器正好是一个 int32
    （转速、位置）或一对相关 int16（Iq 实测 + 目标、模式 + uq）。

    ★ 换成 ISO-TP 之后，"一次读得越大越容易丢"这个老结论已经不成立了：
      16 个寄存器的应答是 36 字节 = 1 首帧 + 5 连续帧，读 16 个一样是
      0 丢帧（`_mb_accept.py` 第 8 段就在守这条）。所以尺寸可以按语义挑，
      不用为了可靠性迁就。

    ★ 那为什么不做成"一次读 16 个"的快照大读？因为快照越大，单笔越久，
      而页面 PUSH_HZ 只要 20，2 寄存器的小读能把"最新值"更均匀地摊开，
      单个量变旧的时间反而更短（跟 v1 的 1 Hz 完全不是一个量级：
      现在整轮 14 笔只要 ~90ms）。

    =========================================================================
     与 v1 的根本区别
    =========================================================================
    v1：一笔收齐 -> 再发下一笔，单笔被老分片协议的乱序拖到 ~1 秒 => 1 Hz。
    v2：同样的"一笔一笔来"，但协议换成 ISO-TP、固件发送改成严格按序，
        单笔 6.6ms => ~150 Hz。并发反而是错的（见类属性 Z_PIPE 的说明）。
    """

    #: 每笔读几个寄存器。★ 2 = 一个 int32 或一对相关 int16，语义刚好对得上。
    NREGS = 2
    #: 同时在飞的笔数。
    # ★ 必须是 1（硬约束，不是调参）。
    #   ISO-TP 是点对点、按序的：同一通道同一时刻只能有一个传输在进行，
    #   多笔并发会让首帧/连续帧交织，接收端按序号校验直接作废。
    #   旧的 3 字节分片能并发（每片自带 seq），ISO-TP 不能。
    #   而且网关只有一个 `s_pkt_buf`，前一条应答还在发连续帧时来新请求，
    #   `gw_post_response()` 会直接丢弃（`can_tx_evict++`）。
    #   串行反而更快：单笔约 6.6ms，实测 ~150 笔/秒，远超原来 1Hz 的上限。
    Z_PIPE = 1
    #: 推给页面的频率。这是"人眼看"的上限，不是链路上限
    PUSH_HZ = 20.0
    #: 单笔超时。2 寄存器正常 7ms 内到，0.5 秒已经非常宽松
    TXN_TIMEOUT_S = 0.5

    #: 要读的寄存器地址表 —— 每个生成的"读任务"就是 (地址, 2 个寄存器)。
    #:
    #: ★ 顺序即优先级：同一轮里按这个顺序发，先发的先回，
    #:   于是"最想看的量"总是最新的。转速排在最前，因为现场最常盯它。
    #:
    #: ★ 必须是偶数对齐、且每项 2 个寄存器（一个 int32 / 两个 int16）。
    #:   成对的量一定要落在同一笔里，否则"低字新、高字旧"会算出跳变
    #:   （位置跨 32768 的时候尤其明显）。
    REGS = (
        (0x1011, "A 转速"),       # A_vel_lo/hi   int32 mrad/s
        (0x1013, "A 位置"),       # A_pos_lo/hi   int32 mrad
        (0x1004, "A iq+目标"),    # A_iq, A_iq_ref  int16 mA  ★ 一笔刚好成对
        (0x1019, "B 转速"),       # B_vel_lo/hi
        (0x101B, "B 位置"),       # B_pos_lo/hi
        (0x1006, "B iq+目标"),    # B_iq, B_iq_ref  int16 mA
        (0x1010, "A 模式+标志"),  # A_mode, A_uq  (两个 int16 一起取)
        (0x1015, "A uq+flags"),   # A_uq, A_flags
        (0x1016, "A flags+enc"),  # A_flags, A_enc_ok
        (0x1018, "B 模式+uq"),    # B_mode, B_uq
        (0x101D, "B uq+flags"),   # B_uq, B_flags
        (0x101E, "B flags+enc"),  # B_flags, B_enc_ok
        (0x1000, "公共 温度+标志"),  # temp, status_flags
        (0x1002, "公共 hb+loop"),    # hb, loop_khz
    )

    def __init__(self, bus, publish):
        self.bus = bus
        self.publish = publish
        self.run_flag = True
        self.slots = {}
        self.seq = 0
        self.next_task = 0
        self.frames_done = 0
        self.frames_lost = 0
        self.busy = 0
        self.last_push = 0.0
        self.lat = []
        self.regs = {}
        self.rate_win = []
        self.last_err = ""
        self.task_ok = [0] * len(self.REGS)
        self.task_bad = [0] * len(self.REGS)
        # ISO-TP 接收状态（全通道唯一：CF 不带 seq，没法按事务区分）
        self._rx_active = False
        self._rx_total = 0
        self._rx_buf = bytearray()
        self._rx_sn = 1
        self._tx_wait_fc = False
        self._tx_payload = b""
        self._tx_off = 0
        self._tx_sn = 1
        #: 写命令处理器。★ 由本类负责驱动（见 Commander 的说明：
        #:  两个线程各收各的会互相抢帧）
        self.cmd = None

    def send_raw(self, reg, val):
        """给 Commander 用：发一笔写单个寄存器，返回它的 seq。"""
        self.seq = (self.seq + 1) & 0xFF
        seq = self.seq
        # 应用层 7 字节：seq cmd reg_lo hi arg_lo hi slave
        frame = bytes([seq, F.CMD_WRITE_ONE,
                       reg & 0xFF, (reg >> 8) & 0xFF,
                       val & 0xFF, (val >> 8) & 0xFF,          # ★ arg = 值
                       0])
        if not self._tx(frame):
            return None
        return seq

    def send_read(self, reg, nregs=2):
        """给 Commander 用：发一笔【保持寄存器】读（遥测那套是输入寄存器）。

        ★ 仍然固定 2 个寄存器：链路上"每笔 2 寄存器"是唯一零丢帧的形状
          （见类注释的实测表），这里没有理由为了省一个寄存器去换丢帧。
        """
        self.seq = (self.seq + 1) & 0xFF
        seq = self.seq
        frame = bytes([seq, F.CMD_READ,
                       reg & 0xFF, (reg >> 8) & 0xFF,
                       nregs & 0xFF, (nregs >> 8) & 0xFF,
                       0])
        if not self._tx(frame):
            return None
        return seq

    # ---------------- 内部 ----------------
    def _fire(self):
        """按 REGS 表轮转发出一笔 2 寄存器的读。"""
        if not self.REGS:
            return False
        ti = self.next_task % len(self.REGS)
        addr = self.REGS[ti][0]
        self.next_task += 1

        self.seq = (self.seq + 1) & 0xFF
        seq = self.seq
        frame = bytes([seq, F.CMD_READ_INPUT,
                       addr & 0xFF, (addr >> 8) & 0xFF,
                       self.NREGS & 0xFF, (self.NREGS >> 8) & 0xFF,
                       0])
        self.slots[seq] = {"addr": addr, "ti": ti, "seen": set(),
                           "buf": bytearray(), "t0": time.time()}
        if not self._tx(frame):
            self.slots.pop(seq, None)
            return False
        return True

    def _tx(self, payload):
        """按 ISO-TP 发一包：<=7 字节单帧，否则首帧 + 等流控。"""
        n = len(payload)
        if n <= F.MAX_SF_PAYLOAD:
            return self.bus.send(F.GW_ID_REQUEST, bytes([F.PCI_SF | n]) + payload)
        ok = self.bus.send(F.GW_ID_REQUEST,
                           bytes([F.PCI_FF | ((n >> 8) & 0x0F), n & 0xFF])
                           + payload[:6])
        if ok:
            self._tx_payload = payload
            self._tx_off = 6
            self._tx_sn = 1
            self._tx_wait_fc = True
        return ok

    def _tx_continue(self):
        """网关回了流控帧 -> 把剩余连续帧推出去。"""
        if not self._tx_wait_fc:
            return
        self._tx_wait_fc = False
        payload = self._tx_payload
        off, sn = self._tx_off, self._tx_sn
        frames = []
        while off < len(payload):
            chunk = payload[off:off + 7]
            frames.append(bytes([F.PCI_CF | (sn & 0x0F)]) + chunk)
            off += len(chunk)
            sn = (sn + 1) & 0x0F
        self._tx_off, self._tx_sn = off, sn
        for f in frames:
            self.bus.send(F.GW_ID_REQUEST, f)

    def _on_frag(self, d):
        """0x182 上的一帧 -> ISO-TP 拼包，收齐后交给 _handle_packet。"""
        if not d:
            return
        pci = d[0] & 0xF0

        if pci == F.PCI_FC:
            self._tx_continue()
            return

        if pci == F.PCI_SF:
            n = d[0] & 0x0F
            if n >= 4 and len(d) >= 1 + n:
                self._handle_packet(d[1:1 + n])
            return

        if pci == F.PCI_FF:
            if len(d) < 8:
                return
            self._rx_active = True
            self._rx_total = ((d[0] & 0x0F) << 8) | d[1]
            self._rx_buf = bytearray(d[2:8])
            self._rx_sn = 1
            # 回流量控制：继续、块大小不限、STmin 0
            self.bus.send(F.GW_ID_REQUEST, bytes([F.PCI_FC, 0, 0]))
            return

        if pci == F.PCI_CF and self._rx_active:
            sn = d[0] & 0x0F
            if sn != self._rx_sn:
                self._rx_active = False
                self.frames_lost += 1
                return
            self._rx_buf.extend(d[1:8])
            self._rx_sn = (sn + 1) & 0x0F
            if len(self._rx_buf) >= self._rx_total:
                pkt = bytes(self._rx_buf[:self._rx_total])
                self._rx_active = False
                self._handle_packet(pkt)

    def _handle_packet(self, p):
        """一整包应用层应答：seq status cmd len data

        ★ 先问写命令处理器：它认领了就归它，否则当读的结果处理。
        """
        if len(p) < 4:
            return
        seq, status = p[0], p[1]
        data = p[4:4 + p[3]]

        if self.cmd is not None and self.cmd.on_packet(p):
            return

        s = self.slots.get(seq)
        if s is None:
            return

        if status != 0:
            self.last_err = F.ST_NAME.get(status, "ST%d" % status)
            self.slots.pop(seq, None)
            if status == 6:
                self.busy += 1
            else:
                self.frames_lost += 1
            return

        s["buf"] = bytearray(data)
        self._finish(seq)


    def _finish(self, seq):
        s = self.slots.pop(seq, None)
        if not s:
            return
        self.lat.append(time.time() - s["t0"])
        if len(self.lat) > 40:
            self.lat.pop(0)
        self.frames_done += 1
        self.rate_win.append(time.time())
        self.rate_win = [t for t in self.rate_win if time.time() - t < 3.0]

        # 大端、每寄存器 2 字节 —— Modbus 线上格式，网关透传不做转换
        b = s["buf"]
        if len(b) >= self.NREGS * 2:
            base = s["addr"]
            for i in range(self.NREGS):
                self.regs[base + i] = (b[i * 2] << 8) | b[i * 2 + 1]
            ti = s["ti"]
            if 0 <= ti < len(self.task_ok):
                self.task_ok[ti] += 1
        elif "ti" in s:
            ti = s["ti"]
            if 0 <= ti < len(self.task_bad):
                self.task_bad[ti] += 1

    def hz(self):
        return len(self.rate_win) / 3.0 if self.rate_win else 0.0

    def _expire(self):
        now = time.time()
        for s in [k for k, v in self.slots.items()
                  if now - v["t0"] > self.TXN_TIMEOUT_S]:
            self.slots.pop(s, None)
            self.frames_lost += 1
            self._rx_active = False

    # ---------------- 主循环 ----------------
    def run(self):
        while self.run_flag:
            try:
                self._spin()
            except Exception as e:
                try:
                    self.publish({"t": "log", "level": "err",
                                  "msg": "轮询异常: %r" % (e,)})
                except Exception:
                    pass
                time.sleep(0.05)

    def _spin(self):
        for cid, d in self.bus.receive(wait_ms=0):
            # ★ 只按 ID 过滤，不能再按长度过滤！
            #   旧分片协议每片至少 4 字节（seq+total+idx+数据），所以这里
            #   曾写 `len(d) < 5` 顺手挡掉短帧。改 ISO-TP 后这条是致命错误：
            #   尾片连续帧只有"PCI + 剩下几个字节"，2 寄存器应答的尾片就是
            #   `21 ff ff` 共 3 字节，流控帧也只有 3 字节 —— 全被这条挡在
            #   状态机外面，于是每笔都拼不全、只能等超时。
            #   现场症状：抓包看得到 CF，但 frames_done 恒为 0。
            if cid != F.GW_ID_RESPONSE or len(d) < 1:
                continue
            # ★ 分派移到 _handle_packet：ISO-TP 的连续帧不带 seq，
            #   在"帧"这一层无法判断这包属于 Pipe 还是 Commander，
            #   只能等整包收齐后按 seq 归属。
            self._on_frag(d)

        self._expire()

        # ★★ 有写命令在等/在飞的时候必须【停止补读】★★
        #
        # 网关能并发的上限是 3 笔，而这 3 笔的构成容易看错，先记下来：
        #   `mb_master.c` 的 `s_q[MB_TXN_QUEUE_SIZE]` 是环形队列，判满用
        #   `next(head) == tail` —— 也就是【只装得下 2 笔待办】；
        #   正在执行的那一笔已经被拷贝到 `s_cur`，不占队列槽。
        #   => 真正的并发上限 = 2 待办 + 1 在飞 = 3。
        #
        # ★ 现在 Z_PIPE=1，写事务通常不会撞满队列了。但这段"先排空再发写"
        #   仍然必须留着，因为它守的是【顺序】而不是吞吐：一条读在飞时就去
        #   发写，会让网关的 485 队列里读写交错，commit 可能赶在 target 之前
        #   落地 —— 电机拿旧目标动一下。这类故障只在毫秒级竞争里出现，
        #   现场几乎不可能复现，所以宁可在这里多等一下。
        #
        # ⚠ 而且"停止补读"本身不足以让写成功 —— 这里曾经有个【顺序 bug】：
        #   原来 drain() 写在这一段的最前面，于是第一笔写是在读【还占满
        #   队列】的那一刻发出去的，必然 BUSY；而 BUSY 应答一个 CAN 往返
        #   (~1ms) 就回来，下一笔又立刻发出，读却要 ~10~15ms 才排空
        #   => 一批写的前 1~3 笔会被连续拒掉。
        #   现场表现就是"有时候参数发不下去"，更坏的是 `set_axis()` 一批写
        #   里【前面被拒、后面成功】：目标只写进半个字，或者 mode+commit 落了
        #   而 target 没落 —— 电机按旧目标（甚至是垃圾目标）动，界面上还写着
        #   "已排队"。
        #
        # 所以正确顺序是：先停止补读 -> 等在飞的读【排空】-> 再发第一笔写。
        # 后续写不必再等：读一直停着，网关里只剩当前这一笔写，发完一笔就空。
        #
        # 排空最多只等 QUIESCE_MAX_S（默认 120ms）。超时说明有读被卡住
        # （单笔超时是 TXN_TIMEOUT_S），这时候不能陪着等 —— 强行发，
        # 让 BUSY 重试去兜。
        if self.cmd is not None:
            c = self.cmd
            pending = (c.inflight is not None) or (c.head_item is not None) \
                or (not c.q.empty())
            if pending and c.inflight is None and self.slots \
                    and (time.time() - c.pend_t0) < c.QUIESCE_MAX_S:
                # 有写要发，但先把在飞的读收完；这一小段读慢几毫秒，
                # 换来的是命令一定能落地 —— "人的操作"比"刷数字"重要。
                if now_push_ready(self.last_push, self.PUSH_HZ):
                    self.last_push = time.time()
                    self.publish(self.telemetry())
                return

            c.drain(self.send_raw, self.send_read)
            if c.inflight is not None or c.head_item is not None \
                    or not c.q.empty() or c.ack_want is not None:
                # 让已经在飞的那几笔读自然收尾，不再追加新的
                if now_push_ready(self.last_push, self.PUSH_HZ):
                    self.last_push = time.time()
                    self.publish(self.telemetry())
                return

        # ★★ 正在收一包多帧时不发新请求 ★★
        #   ISO-TP 同一通道同一时刻只能有一个传输。这里踩过：首帧到了、
        #   我们回了流控，但紧接着补发了下一笔读 —— 网关那边收到新请求
        #   会把 ISO-TP 状态从"等流控"重置成空闲，剩下的连续帧就永远
        #   不来了，这一笔只能等超时。表现是"读 2 个寄存器都超时"。
        if self._rx_active:
            if now_push_ready(self.last_push, self.PUSH_HZ):
                self.last_push = time.time()
                self.publish(self.telemetry())
            return

        while len(self.slots) < self.Z_PIPE:
            if not self._fire():
                break

        if now_push_ready(self.last_push, self.PUSH_HZ):
            self.last_push = time.time()
            self.publish(self.telemetry())

    # ---------------- 组页面数据 ----------------
    def telemetry(self):
        rg = self.regs

        def reg(a):
            return rg.get(a, 0)

        def s16(v):
            return v - 0x10000 if v & 0x8000 else v

        def i32(lo_addr, hi_addr):
            """★ 低字在前 —— 与 MODBUS_PORT/mb_app.c 的 put_i32() 一致。"""
            v = (reg(lo_addr) & 0xFFFF) | ((reg(hi_addr) & 0xFFFF) << 16)
            return v - 0x100000000 if v & 0x80000000 else v

        def axis(mode_addr, iq_addr):
            fl = reg(mode_addr + 6)
            return {
                "mode": reg(mode_addr),
                "vel": i32(mode_addr + 1, mode_addr + 2) / 1000.0,
                "pos": i32(mode_addr + 3, mode_addr + 4) / 1000.0,
                "uq": s16(reg(mode_addr + 5)) / 1000.0,
                # ★ Iq：0x1004 起四个寄存器（int16，mA）。老固件没有这一段，
                #   读事务会一直失败 -> regs 里根本没有这个地址 ->
                #   "iq_ok" 为假，界面显示 "--" 而不是假装 0.000 A。
                #   这是"缺数据"和"真值为 0"必须分开的一句话，别省。
                "iq": s16(reg(iq_addr)) / 1000.0,
                "iq_ref": s16(reg(iq_addr + 1)) / 1000.0,
                "iq_ok": (iq_addr in rg),
                "armed": bool(fl & 0x01),
                "pos_valid": bool(fl & 0x02),
                "enc_live": bool(fl & 0x04),
                "arrived": bool(fl & 0x08),
                "trip": bool(fl & 0x10),
                "enc_ok": reg(mode_addr + 7),
            }

        return {
            "t": "tele",
            "hz": round(self.hz(), 1),
            "lat_ms": round(1000.0 * (sum(self.lat) / len(self.lat)), 0) if self.lat else 0,
            "done": self.frames_done,
            "lost": self.frames_lost,
            "busy": self.busy,
            "loop_khz": reg(0x1003),
            "flags": reg(0x1001),
            "temp": reg(0x1000),
            "A": axis(0x1010, 0x1004),
            "B": axis(0x1018, 0x1006),
            "err": self.last_err,
        }


# =============================================================================
#  命令（走 Gateway 的写事务，仍然一次一笔 —— 写命令不能流水线）
# =============================================================================

CMD_REGS_BASE  = 0x0020     # 文本命令字符区（15 个寄存器 = 30 字符）
CMD_REGS_WORDS = 15
CMD_TOTAL_REG  = 0x002F     # 提交寄存器：写长度 -> 固件执行
CMD_ACK_REG    = 0x002E     # 回执读的起点（必须 2 寄存器、偶数对齐）
CMD_MAXLEN     = CMD_REGS_WORDS * 2


class Commander(object):
    """写命令队列。

    ★★ 必须与轮询器【共用同一个接收循环】，不能自己再起一个 receive ★★
      实测踩到的现象：Commander 自己在自己的线程里 `bus.receive()`，
      而 Pipe 每秒要调 200 次 receive。两个线程抢同一个 VCI 接收队列：
        - 写命令的 0x182 应答被 Pipe 收走（seq 不匹配，被当迟到片丢弃），
          于是 Commander 一直等到 0.5s 超时；
        - 更糟的是 Pipe 那些 2 寄存器读的应答也被 Commander 吞掉了。
      表现：命令 ack 回显"已排队"、`status=0` 也看到过，但寄存器一点没变，
      偶尔又能成一次 —— 看起来像"从机不听话"，其实是主机自己抢帧。

    所以 Commander 只做两件事：**投递**（放进队列）和 **在 Pipe 的循环里
    被调用**（`drain()`）。谁拥有 CAN 接收，谁就负责分发。
    """

    #: 有写待发时，最多愿意为"等在飞读排空"牺牲多久（见 Pipe._spin）
    QUIESCE_MAX_S = 0.12
    #: 网关回 BUSY 时同一笔写最多重发几次
    BUSY_RETRY_MAX = 6

    def __init__(self, publish):
        self.q = queue.Queue()
        self.publish = publish
        self.last_result = ""
        #: 已发出、正在等应答的写事务: seq -> (reg, val, t0)
        self.inflight = None
        #: 因 BUSY 要重发的那一笔。★ 必须能插回【队头】，见 on_packet
        self.head_item = None
        #: 连续 BUSY 计数（成功一次就清零）
        self.retry_n = 0
        #: 当前这批写最早入队的时刻 —— 排空等待的超时基准
        self.pend_t0 = 0.0
        #: 文本命令回执：ack_want = (命令原文, 计划读回的时刻)；
        #: ack_seq = 已发出去的那笔回执读的 seq（在 on_packet 里认领）；
        #: ack_buf / ack_seen = 历史遗留，ISO-TP 由 Pipe 统一拼包，这里不再用
        self.ack_want = None
        self.ack_seq = None
        self.ack_t0 = 0.0
        self.ack_tries = 0
        self.ack_buf = bytearray()
        self.ack_seen = set()

    # ---------------- 投递（主线程/HTTP 线程调用） ----------------
    def set_axis(self, axis, mode, vel=0.0, pos=0.0, master=1):
        base = 0x0010 if axis == "A" else 0x0018
        now = time.time()
        plan = []

        # ★★ 从机不能跟自己做主机 —— 这里必须兜住, 否则"B 轴同步"永远发不出去 ★★
        #   两轴系统里"B 同步"的唯一语义就是"B 跟随 A", 主机没有第二个候选。
        #   历史 bug: 界面上的"同步"按钮只发 {axis, mode}, 服务端默认
        #   master=1(=B 轴), 于是
        #       A 同步 -> 从机 A(0) 主机 B(1)  合法, 能用
        #       B 同步 -> 从机 B(1) 主机 B(1)  固件按 slave==master 拒掉
        #   现场看到的现象就是"A 轴同步能下发, B 轴不能"。
        #   固件那条校验是【对的】(防同步链成环, 见 AGENT §14.4), 不该放宽,
        #   所以要修的是主机在这里把主机轴算对。
        if mode == 3:
            slave_id = 0 if axis == "A" else 1
            if master == slave_id or master not in (0, 1):
                master = 1 - slave_id       # 唯一的合法主机: 另一根轴

        if mode == 1:
            mv = int(round(vel * 1000.0))
            plan.append((base + 1, mv & 0xFFFF))
            plan.append((base + 2, (mv >> 16) & 0xFFFF))
        elif mode == 2:
            mp = int(round(pos * 1000.0))
            plan.append((base + 3, mp & 0xFFFF))
            plan.append((base + 4, (mp >> 16) & 0xFFFF))
        elif mode == 3:
            plan.append((base + 5, master & 0xFFFF))
        plan.append((base + 0, mode))
        plan.append((base + 6, 1))          # commit 最后写
        self.pend_t0 = now                  # 排空等待的超时基准，见 Pipe._spin
        for reg, val in plan:
            self.q.put((reg, val & 0xFFFF, now))
        desc = {0: "停止", 1: "运行 %.3f rad/s" % vel,
                2: "位置 %.3f rad" % pos,
                3: "同步（%s 跟随 %s）" % (axis, "A" if master == 0 else "B")}.get(mode, "?")
        return True, "%s 轴 %s（%d 个写事务排队）" % (axis, desc, len(plan))

    # ---------------- 在 Pipe 的循环里被调用 ----------------
    def send_line(self, line):
        """把一整行调试命令下发到固件的文本命令寄存器（0x0020..0x002F）。

        =====================================================================
         ★★ 为什么走"寄存器拼字符串"而不是给每个参数一个寄存器 ★★
        =====================================================================
        串口那边已经有 15 个命令首字母、几十个子参数（`T kp_pos`、`T j 1 20 20`、
        `O A 100 10`、`D A` …）。如果在这里给每个参数配一个寄存器，固件就得
        再维护一份参数表 —— 两份表迟早分叉，而"改了一个参数却没生效"这种
        故障在现场最难查。原样传字符串、固件侧走【同一个】exec_line()，
        就不存在分叉：串口能敲的，这里就能敲。

        =====================================================================
         协议（固件侧见 MODBUS_PORT/mb_app.h 的 MB_H_CMD_*）
        =====================================================================
            0x0020..0x002E   30 个字符，每寄存器 2 个：高字节 = 前一个字符
            0x002F           写【有效长度】= 执行；固件执行完写回 0x8000|长度

        ★ 长度必须显式给：缓冲区是复用的，上一轮的长命令会留下残字符。
          只靠 '\\0' 截断不可靠 —— "先发 'T j 1 20 20'、再发 'S'"，若只写了
          半个寄存器，后半字节还是旧值，'S' 就变成了 'S 20 20'。
          这个故障现场几乎无法复现，所以宁可在协议里多一个字节。
        """
        line = (line or "").strip()
        if not line:
            return False, "命令为空"
        if len(line) > CMD_MAXLEN:
            return False, "命令太长（%d > %d 字符）" % (len(line), CMD_MAXLEN)
        try:
            raw = line.encode("ascii")
        except UnicodeEncodeError:
            return False, "命令只能用 ASCII（固件是 ASCII 命令解析器）"

        now = time.time()
        nwords = (len(raw) + 1) // 2

        self.pend_t0 = now                  # 排空等待的超时基准，见 Pipe._spin
        for i in range(nwords):
            hi = raw[i * 2] if i * 2 < len(raw) else 0x20
            lo = raw[i * 2 + 1] if i * 2 + 1 < len(raw) else 0x20
            self.q.put((CMD_REGS_BASE + i, (hi << 8) | lo, now))
        self.q.put((CMD_TOTAL_REG, len(raw), now))

        # 回执：等写事务都落地 + 固件跑完一次主循环（~8us）之后再读。
        # 40ms 远大于两者，留足余量；读回的是 0x002F，bit15=1 表示已执行。
        self.ack_want = (line, time.time() + 0.04)
        self.ack_seq = None
        self.ack_tries = 0

        return True, "已下发 %d 字符（%d 个写事务 + 1 提交）" % (len(raw), nwords)

    def _maybe_ack(self, send_read):
        """命令写完之后，读回 0x002F 确认"固件真的执行了"。"""
        if self.ack_want is None or send_read is None:
            return
        if self.ack_seq is not None:
            return                      # ★ 已有一笔回执读在飞，别重复发
        if time.time() < self.ack_want[1]:
            return

        seq = send_read(CMD_ACK_REG, 2)
        if seq is None:
            self.ack_want = (self.ack_want[0], time.time() + 0.2)
            return
        self.ack_seq = seq
        self.ack_t0 = time.time()
        self.ack_buf = bytearray()      # ★ 每次重发都要清，否则会拼上上一轮的片
        self.ack_seen = set()

    # ---------------- 在 Pipe 的循环里被调用 ----------------
    def drain(self, send, send_read=None):
        """推进写队列。`send(frame)` 由 Pipe 提供，负责真正发出去。

        ★ 一次只飞一笔写事务，且要等它应答（或超时）才发下一笔。
          写命令是"有副作用"的，不能像读那样流水线并发 ——
          并发会让 commit 和它前面的 mode/target 交错，电机就会朝旧目标抽。
        """
        now = time.time()

        # 在飞的那笔超时了？放弃（不重发：重发可能让同一条命令执行两次）
        if self.inflight is not None:
            seq, reg, val, t0 = self.inflight
            if now - t0 > 0.6:
                self.inflight = None
                self.publish({"t": "log", "level": "warn",
                              "msg": "写 0x%04X 超时" % reg})
            else:
                return

        # 回执读也超时了？重试一次再放弃。
        #
        # ★ 为什么要重试：实测第一条命令的回执读偶尔整笔丢失（写事务刚落地，
        #   网关的 485 事务队列还没腾干净）。只丢一次就读不到，界面会报
        #   "未确认" —— 而命令其实已经执行了，那个提示会把查问题的人带偏
        #   （"到底执行没执行"变成猜）。重试一次的成本是一条事件帧，
        #   而收益是"已执行/未确认"这个提示真的可信。
        if self.ack_seq is not None and now - self.ack_t0 > 0.6:
            self.ack_seq = None
            self.ack_buf = bytearray()
            self.ack_seen = set()
            if self.ack_want is not None and self.ack_tries < 2:
                self.ack_tries += 1
                self.ack_want = (self.ack_want[0], time.time() + 0.05)
            else:
                if self.ack_want is not None:
                    self.publish({"t": "log", "level": "warn",
                                  "msg": "回执读取超时：%s" % self.ack_want[0]})
                self.ack_want = None

        # 取下一笔
        while self.inflight is None:
            # ★ BUSY 要重发的那一笔必须【插回队头】，不能 queue.put() 回队尾：
            #   写事务之间有顺序依赖（target 低/高字 -> mode -> commit），
            #   commit 跑到 target 前面去比不发更糟 —— 电机拿旧目标动一下。
            if self.head_item is not None:
                reg, val, ts = self.head_item
                self.head_item = None
            else:
                try:
                    reg, val, ts = self.q.get_nowait()
                except queue.Empty:
                    self._maybe_ack(send_read)
                    return
            # ★ 过期丢弃：链路断过之后攒下的旧目标不能一起涌出去，
            #   那对电机不是"补做动作"，而是拿过时目标连抽几下
            if time.time() - ts > 3.0:
                self.publish({"t": "log", "level": "warn",
                              "msg": "丢弃过期写 0x%04X" % reg})
                continue
            seq = send(reg, val)
            if seq is None:
                continue
            self.inflight = (seq, reg, val, time.time())
            return

    def on_packet(self, p):
        """Pipe 收齐一整包后先给它看：认出是自己的就吃掉。

        p = [seq][status][cmd][len][data...]
        ★ 旧实现按帧处理（每片自带 seq、要自己重组）；ISO-TP 的连续帧
          不带 seq，只能等整包，所以入口换成 on_packet。
        """
        if len(p) < 4:
            return False
        seq, status = p[0], p[1]
        data = p[4:4 + p[3]]

        # ---- 文本命令的回执读 ----
        if self.ack_seq is not None and seq == self.ack_seq:
            line = self.ack_want[0] if self.ack_want else "?"
            self.ack_seq = None
            self.ack_want = None

            if status != 0:
                if status == 6:
                    # ★ BUSY 是"没执行"，不是"失败"：网关事务队列满，
                    #   这一笔根本没进队。重排一次回执读是安全的。
                    if self.ack_tries < 2:
                        self.ack_tries += 1
                        self.ack_want = (line, time.time() + 0.05)
                        self.publish({"t": "log", "level": "info",
                                      "msg": "回执读被网关拒（BUSY），%d 次重读…"
                                             % self.ack_tries})
                    else:
                        self.publish({"t": "log", "level": "warn",
                                      "msg": "回执读连续 BUSY，未能确认：%s" % line})
                else:
                    self.publish({"t": "log", "level": "warn",
                                  "msg": "回执失败（%s）：板端可能是旧固件，"
                                         "没有 0x0020 文本命令区"
                                         % F.ST_NAME.get(status, "ST%d" % status)})
                return True

            # 2 寄存器 = 4 字节，第二个寄存器（0x002F）就是提交寄存器
            done = len(data) >= 4 and (data[2] & 0x80)
            self.publish({"t": "log",
                          "level": "info" if done else "warn",
                          "msg": ("已执行  " if done else "未确认  ") + line})
            return True

        # ---- 写命令应答 ----
        if self.inflight is None:
            return False
        if seq != self.inflight[0]:
            return False
        _, reg, val, _ = self.inflight
        self.inflight = None
        name = F.ST_NAME.get(status, "ST%d" % status)
        self.last_result = "写 0x%04X=%d %s" % (reg, val, name)

        # ★ BUSY(6) 是"没执行"，不是"失败了" —— 必须重发。
        #   status=6 只有一个来源：网关 mb_submit() 队列满，这一笔没进队、
        #   更没上总线，重发无副作用。这和"写超时"必须严格区分：超时时
        #   事务可能已经执行，重发会让同一条命令执行两次。
        if status == 6:
            if self.retry_n < self.BUSY_RETRY_MAX:
                self.retry_n += 1
                self.head_item = (reg, val, time.time())
                self.publish({"t": "log", "level": "info",
                              "msg": "写 0x%04X 网关忙，重试 %d/%d"
                                     % (reg, self.retry_n, self.BUSY_RETRY_MAX)})
            else:
                self.retry_n = 0
                self.publish({"t": "log", "level": "warn",
                              "msg": "写 0x%04X 连续 %d 次 BUSY，已放弃"
                                     % (reg, self.BUSY_RETRY_MAX + 1)})
            return True

        self.retry_n = 0
        self.publish({"t": "log",
                      "level": "info" if status == 0 else "warn",
                      "msg": self.last_result})
        return True



# =============================================================================
#  SSE
# =============================================================================

class Hub(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []

    def subscribe(self):
        q = queue.Queue(maxsize=600)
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

PAGE = r"""<!DOCTYPE html>
<html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FOC 双轴台架</title>
<style>
*{box-sizing:border-box}
:root{--bg:#fcfcfc;--fg:#16181a;--dim:#6c7278;--dim2:#9aa0a6;
      --line:#e7e8ea;--line2:#d6d8db;--soft:#f3f4f5;
      --acc:#1855c0;--bad:#b3261e}
html,body{margin:0;padding:0}
body{background:var(--bg);color:var(--fg);
     font:13px/1.55 system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
     -webkit-font-smoothing:antialiased}
a{color:var(--acc);text-decoration:none;cursor:pointer}
a:hover{text-decoration:underline}

header{display:flex;align-items:baseline;gap:14px;padding:13px 20px;
       border-bottom:1px solid var(--line)}
header .t{font-weight:600}
header .rt{margin-left:auto;font-size:12px;color:var(--dim2)}
header .rt #rt{margin-left:12px}
header .rt .bad{color:var(--bad)}

main{display:grid;grid-template-columns:minmax(0,1fr) 432px;
     grid-template-rows:auto minmax(0,1fr)}

.axes{grid-column:1;grid-row:1;padding:16px 20px 20px;min-width:0}
.axis{padding-bottom:16px;margin-bottom:16px;border-bottom:1px solid var(--line)}
.axis:last-child{border-bottom:0;margin-bottom:0;padding-bottom:0}

.ah{display:flex;align-items:baseline;gap:10px;margin-bottom:9px}
.ah .n{font-weight:600}
.ah .m{color:var(--dim);font-size:12px}
.ah .b{margin-left:auto;font-size:11.5px;color:var(--dim2)}
.ah .b i{font-style:normal;margin-left:10px}
.ah .b i.on{color:var(--fg)}
.ah .b i.bad{color:var(--bad);font-weight:600}

/* flex-end 让六个读数的标签落在同一条基线上 —— 大号转速和普通读数混排时,
   不这么对齐就会出现"标签一行高一行的"。 */
.ro{display:flex;flex-wrap:wrap;align-items:flex-end;gap:13px 30px;margin-bottom:13px}
.ro .r{display:flex;flex-direction:column}
.ro .r .v{font-family:ui-monospace,"Cascadia Mono",Consolas,monospace;
          font-variant-numeric:tabular-nums;font-size:15px;line-height:1.3}
.ro .r.hi .v{font-size:29px;font-weight:500;letter-spacing:-.4px}
.ro .r.dim .v{color:var(--dim2)}
.ro .r .k{font-size:11.5px;color:var(--dim2);white-space:nowrap}

.ctl{display:flex;align-items:center;gap:7px;flex-wrap:wrap}
.ctl span{color:var(--dim);font-size:12px;margin-left:5px}
input,button{font:inherit;color:inherit}
input[type=number],input[type=text]{background:#fff;border:1px solid var(--line2);
  border-radius:3px;padding:5px 7px;width:86px;
  font-family:ui-monospace,"Cascadia Mono",Consolas,monospace}
input:focus,button:focus{outline:2px solid #cbd9f2;outline-offset:1px;border-color:var(--acc)}
button{background:#fff;border:1px solid var(--line2);border-radius:3px;
  padding:5px 13px;cursor:pointer;white-space:nowrap}
button:hover{background:var(--soft)}
button.pri{color:var(--acc);border-color:#b6c8e8}
button.s:hover{color:var(--bad);border-color:#e2b4b0;background:#fdf2f1}

.side{grid-column:2;grid-row:1/3;border-left:1px solid var(--line);
      padding:16px 20px 18px;min-width:0}
.side .h{display:flex;align-items:baseline;gap:10px}
.side .h .t{font-weight:600}
.side .h .r{margin-left:auto;font-size:12px}
.side .note{color:var(--dim2);font-size:11.5px;margin:3px 0 12px;line-height:1.55}
#plist{max-height:57vh;overflow:auto;overscroll-behavior:contain}
.g{color:var(--dim2);font-size:11.5px;margin:12px 0 5px;padding-top:9px;
   border-top:1px solid var(--line)}
.g:first-child{border-top:0;padding-top:0;margin-top:0}
.p{display:grid;grid-template-columns:minmax(0,1fr) auto auto;gap:7px;
   align-items:center;padding:2px 0}
.p .l{color:var(--dim);font-size:12px;white-space:nowrap;overflow:hidden;
      text-overflow:ellipsis}
.p .f{display:flex;gap:4px}
.p input{width:54px;padding:3px 5px;font-size:12px}
.p.on .l{color:var(--fg)}
.p.on input{border-color:#b6c8e8;background:#fbfcfe}
.p button{padding:3px 8px;font-size:12px;color:var(--dim2);background:transparent;
          border-color:transparent}
.p button:hover{color:var(--fg);background:var(--soft);border-color:var(--line2)}
.cmd{margin-top:13px;padding-top:12px;border-top:1px solid var(--line)}
.cmd input{width:100%}
.cmd .q{margin-top:8px;font-size:12px;color:var(--dim2)}
.cmd .q a{margin-right:11px}

/* 日志占满左栏剩下的高度：否则双轴卡片下面的空当会一直空着，
   而日志被挤到整页最底下，中间隔一大块白。 */
.logwrap{grid-column:1;grid-row:2;display:flex;flex-direction:column;min-height:0;
         border-top:1px solid var(--line);padding:10px 20px 14px}
.logwrap .h{display:flex;align-items:baseline;gap:10px;margin-bottom:4px}
.logwrap .h .t{color:var(--dim);font-size:12px}
.logwrap .h .r{margin-left:auto;font-size:12px;color:var(--dim2)}
#log{flex:1;min-height:80px;overflow:auto;
     font-family:ui-monospace,"Cascadia Mono",Consolas,monospace;
     font-size:11.5px;color:var(--dim);line-height:1.6}
#log div{white-space:pre-wrap}
#log div.e{color:var(--bad)}

@media(max-width:1060px){
  main{grid-template-columns:1fr;grid-template-rows:auto auto auto}
  .axes{grid-row:1}
  .side{grid-column:1;grid-row:2;border-left:0;border-top:1px solid var(--line)}
  .logwrap{grid-column:1;grid-row:3}
  #plist{max-height:none}
}
</style></head><body>

<header>
  <div class="t">FOC 双轴台架</div>
  <div class="rt"><span id="conn">连接中</span><span id="rt"></span></div>
</header>

<main>
  <div class="axes">
    <div class="axis" id="axA"></div>
    <div class="axis" id="axB"></div>
  </div>

  <div class="side">
    <div class="h">
      <span class="t">调试参数</span>
      <span class="r"><a id="btnReset">恢复默认</a></span>
    </div>
    <div class="note">初始值是固件代码里的默认值，不是从板子读回的当前值。
      改过的行会高亮；点“下发”把这一行拼成命令发出去。</div>
    <div id="plist"></div>
    <div class="cmd">
      <input id="cline" placeholder="原始命令：G / T / H / D A / S"
             onkeydown="if(event.key==='Enter')sendLine()">
      <div class="q" id="quick"></div>
    </div>
  </div>

  <div class="logwrap">
    <div class="h"><span class="t">日志</span><span class="r" id="logr"></span></div>
    <div id="log"></div>
  </div>
</main>

<script>
const $ = id => document.getElementById(id);
const MODE = ['STOP','RUN','POS','SYNC'];

/* 平均转速窗口：2 秒。
 * 按【到达时间戳】截窗，不是数固定样本数 —— 链路抖动时“最近 N 个”覆盖的
 * 可能是 0.3s 也可能是 3s，那个数没法拿去和目标比对。
 * 窗口没填满时前缀 '~'，表示这个数还没稳定，而不是冒充稳态值。 */
const AVG_WIN_MS = 2000;

const avgBuf   = {A:[], B:[]};
const lastMode = {A:-1, B:-1};

function avgReset(k){ avgBuf[k].length = 0; }

function avgSpeed(k, v){
  const t = performance.now(), b = avgBuf[k];
  b.push([t, v]);
  while (b.length > 1 && t - b[0][0] > AVG_WIN_MS) b.shift();
  let s = 0;
  for (const e of b) s += e[1];
  const span = b.length > 1 ? (t - b[0][0]) : 0;
  return {v: s / b.length, full: span >= AVG_WIN_MS * 0.9};
}

/* ---------------- 轴卡片 ---------------- */
function axisHtml(k, label){
  const p = 'ax' + k;
  return '<div class="ah"><span class="n">' + label + '</span>'
    + '<span class="m" id="' + p + '_mode">--</span>'
    + '<span class="b" id="' + p + '_bits"></span></div>'
    + '<div class="ro">'
    + '<div class="r hi"><span class="v" id="' + p + '_vel">--</span>'
    +   '<span class="k">转速 rad/s</span></div>'
    + '<div class="r hi"><span class="v" id="' + p + '_pos">--</span>'
    +   '<span class="k">位置 rad</span></div>'
    + '<div class="r"><span class="v" id="' + p + '_avg">--</span>'
    +   '<span class="k">平均 2 s</span></div>'
    + '<div class="r"><span class="v" id="' + p + '_iq">--</span>'
    +   '<span class="k">Iq 实测 A</span></div>'
    + '<div class="r dim"><span class="v" id="' + p + '_iqr">--</span>'
    +   '<span class="k">Iq 目标 A</span></div>'
    + '<div class="r"><span class="v" id="' + p + '_uq">--</span>'
    +   '<span class="k">Uq V</span></div>'
    + '</div>'
    + '<div class="ctl">'
    + '<span>转速</span><input id="' + p + '_v" type="number" step="0.1" value="3">'
    + '<button class="pri" data-k="' + k + '" data-a="run">运行</button>'
    + '<span>位置</span><input id="' + p + '_p" type="number" step="0.1" value="1"'
    +   ' title="定位 = 在「位置 rad」这个坐标里的绝对位置，不是相对当前走多少">'
    + '<button data-k="' + k + '" data-a="pos">定位</button>'
    + '<button data-k="' + k + '" data-a="sync">同步</button>'
    + '<button class="s" data-k="' + k + '" data-a="stop">停止</button>'
    + '</div>';
}
$('axA').innerHTML = axisHtml('A', 'A 轴');
$('axB').innerHTML = axisHtml('B', 'B 轴');

for (const k of ['A','B']){
  document.querySelectorAll('button[data-k="' + k + '"]').forEach(b => {
    b.onclick = () => cmd(k, b.dataset.a);
  });
}

/* ---------------- 实时刷新 ---------------- */
function setBits(k, x){
  const f = [['ARM', x.armed, false], ['ENC', x.enc_live, false],
             ['POS', x.pos_valid, false], ['到位', x.arrived, false],
             ['保护', x.trip, x.trip]];
  $('ax' + k + '_bits').innerHTML = f.map(([n, on, bad]) =>
    '<i class="' + (bad ? 'bad' : (on ? 'on' : '')) + '">' + n + '</i>').join('');
}

function upd(d){
  $('conn').textContent = '已连接';
  $('conn').className = '';

  let rt = d.hz + ' Hz · ' + d.lat_ms + ' ms · 主循环 ' + d.loop_khz + ' kHz';
  if (d.temp) rt += ' · 板温 ' + (d.temp * 0.01).toFixed(1) + ' °C';
  if (d.lost > 0) rt += ' · 丢失 ' + d.lost;
  $('rt').textContent = rt;

  for (const k of ['A','B']){
    const x = d[k], p = 'ax' + k;
    $(p + '_mode').textContent = MODE[x.mode] || ('?' + x.mode);

    if (lastMode[k] !== x.mode){ avgReset(k); lastMode[k] = x.mode; }

    $(p + '_vel').textContent = x.vel.toFixed(3);
    const av = avgSpeed(k, x.vel);
    $(p + '_avg').textContent = (av.full ? '' : '~') + av.v.toFixed(3);

    /* 位置 = 本轴这一次运行走了多少 rad（固件 dir*(total - pos_zero)）。
     * ★ 未武装时不出数：此时固件退回 dir*total（开机起的绝对角），长行程
     *   跑过的轴是上百 rad，跟另一根轴不同口径，拿去比同步必然读错。
     *   两根轴都在自己的武装里程内，这两个数才可比。 */
    $(p + '_pos').textContent = x.armed ? x.pos.toFixed(3) : '--';
    $(p + '_uq').textContent  = x.uq.toFixed(2);

    /* “读不到”和“真值为 0”必须分开显示：旧固件没有 0x1004 这四个寄存器，
     * 显示 0.000 A 会被读成“确实没有电流”，那是错误结论。 */
    if (x.iq_ok){
      $(p + '_iq').textContent  = x.iq.toFixed(3);
      $(p + '_iqr').textContent = x.iq_ref !== 0 ? x.iq_ref.toFixed(3) : '--';
      $(p + '_iq').title = '';
    } else {
      $(p + '_iq').textContent  = '--';
      $(p + '_iqr').textContent = '--';
      $(p + '_iq').title = '板端没有 0x1004 这四个寄存器（需烧新固件）';
    }
    setBits(k, x);
  }
}

/* ---------------- 轴命令 ---------------- */
async function cmd(k, a){
  const p = 'ax' + k;
  const body = {axis: k, mode: a === 'run' ? 1 : (a === 'pos' ? 2 : (a === 'sync' ? 3 : 0))};
  if (a === 'run')  body.vel = parseFloat($(p + '_v').value) || 0;
  if (a === 'pos')  body.pos = parseFloat($(p + '_p').value) || 0;
  /* 同步的主机轴 = 另一根轴。不给的话服务端虽会兜底，但“这条命令到底让谁跟谁”
   * 就藏在默认值里，界面上看不出来。 */
  if (a === 'sync') body.master = (k === 'A' ? 1 : 0);
  try {
    const r = await fetch('/api/cmd', {method:'POST',
      headers:{'Content-Type':'application/json'}, body: JSON.stringify(body)});
    const j = await r.json();
    log((j.ok ? '' : '失败：') + j.msg, !j.ok);
    if (j.ok) avgReset(k);          /* 换了目标，旧的 2s 平均值不再成立 */
  } catch (e){ log('失败：' + e, true); }
}

/* ---------------- 参数面板 ---------------- */
/* 默认值取自固件源码（foc_config.h 的 FOC_* 宏，见各行后面的注释）。
 * k = 'T' 的子键；p = 轴号（仅 'bf' 需要）；v = 顶层命令首字母（仅 'V'）。 */
const PARAMS = [
  {g:'速度环'},
  {k:'k',  l:'kp · ki · kd',              d:[0.4, 1.0, 0.0],       st:0.05},
  {k:'l',  l:'反馈低通 s',                d:[0.15],                st:0.01},
  {k:'a',  l:'指令加速度 rad/s²',         d:[20],                  st:1},

  {g:'位置环'},
  {k:'p',  l:'kp · 阻尼×100',             d:[5.0, 6],              st:0.5},
  {k:'j',  l:'轨迹 on · vmax · acc',      d:[1, 20, 100],          st:1},

  {g:'电流环（默认关，只作用于 RUN）'},
  {k:'c',  l:'启用 0=电压环 1=电流环',    d:[0],                   st:1},
  {k:'ck', l:'q: kp ki · d: kp ki',       d:[2.0, 25.0, 2.0, 200.0], st:0.5},
  {k:'i',  l:'Iq 限幅 A',                 d:[0.35],                st:0.01},
  {k:'ci', l:'Id 目标 A',                 d:[0],                   st:0.01},
  {k:'cq', l:'速度环 kp · ki',            d:[0.20, 0.0],           st:0.01},
  {k:'cl', l:'反馈低通 ms',               d:[10],                  st:1},

  {g:'同步'},
  {k:'s',  l:'前馈 · i_pos · i_sync',     d:[0.12, 0.5, 0.0],      st:0.01},
  {k:'b',  l:'死区 rad · vfade',          d:[0.03, 0.30],          st:0.01},
  {k:'h',  l:'前馈缩放 0=关',             d:[0.8],                 st:0.05},

  {g:'前馈与补偿'},
  {k:'r',  l:'摩擦 fc · wsign · wfade',   d:[0.30, 0.15, 2.75],    st:0.05},
  {k:'g',  l:'齿槽 scale · gate',         d:[7.5, 3.0],            st:0.1},
  {k:'bf', p:'A', l:'反电动势 A · k1 k2 b', d:[0.021016, 0.000631, 0.2095], st:0.001},
  {k:'bf', p:'B', l:'反电动势 B · k1 k2 b', d:[0.019891, 0.000610, 0.2294], st:0.001},

  {g:'输出'},
  {v:'V',  l:'Uq 上限 V',                 d:[4.0],                 st:0.1},
  {k:'y',  l:'斜率上限 V/s',              d:[80],                  st:5},
  {k:'m',  l:'调制 0=SVPWM 1=SPWM',       d:[0],                   st:1}
];

const PFLAT = [];

/* 固件的文本命令缓冲上限：0x0020..0x002E = 15 个寄存器 × 2 字符 = 30 字符。
 * 超了会被固件当"空或太长"拒掉，而回执里看不出是哪个原因 —— 所以在界面上
 * 先算长度，能收缩的就收缩，实在放不下就明说，不把问题丢给固件。 */
const CMD_MAXLEN = 30;

function joinLine(p, strs){
  if (p.v) return p.v + ' ' + strs.join(' ');
  return 'T ' + p.k + (p.p ? ' ' + p.p : '') + ' ' + strs.join(' ');
}

function trimFixed(v, dp){
  let s = v.toFixed(dp);
  if (s.indexOf('.') >= 0) s = s.replace(/0+$/, '').replace(/\.$/, '');
  if (s === '' || s === '-0') s = '0';
  return s;
}

function buildParams(){
  let h = '';
  for (const p of PARAMS){
    if (p.g){ h += '<div class="g">' + p.g + '</div>'; continue; }
    const i = PFLAT.push(p) - 1;
    h += '<div class="p" id="p' + i + '"><span class="l">' + p.l + '</span>'
      +  '<span class="f">';
    for (const v of p.d)
      h += '<input type="number" step="' + p.st + '" value="' + v + '">';
    h += '</span><button data-i="' + i + '">下发</button></div>';
  }
  $('plist').innerHTML = h;

  $('plist').querySelectorAll('button[data-i]').forEach(b => {
    b.onclick = () => sendParam(+b.dataset.i);
  });
  $('plist').querySelectorAll('input').forEach(el => {
    el.addEventListener('input', markChg);
  });
  markChg();
}

function markChg(){
  PFLAT.forEach((p, i) => {
    const row = $('p' + i);
    if (!row) return;
    const ins = row.querySelectorAll('input');
    let chg = false;
    for (let j = 0; j < ins.length; j++){
      const v = parseFloat(ins[j].value);
      if (!(Math.abs(v - p.d[j]) < 1e-9)) chg = true;
    }
    row.classList.toggle('on', chg);
  });
}

function sendParam(i){
  const p = PFLAT[i], row = $('p' + i);
  const raw = Array.prototype.map.call(row.querySelectorAll('input'),
    el => (el.value || '').trim() || '0');

  /* 先按人输入的原文拼：调参时打进去的位数就是他要的位数，不替他改。 */
  let line = joinLine(p, raw);
  let note = '';

  /* 放不下才收缩小数位。'T bf' 是最长的一条（三个六位小数），全精度 31 字符，
   * 差一个字符就进不去；缩到 5 位对前馈量的影响远小于 0.1%，但必须在日志里
   * 说清楚到底发了什么，否则"我改了却没生效"这种账没人算得清。 */
  if (line.length > CMD_MAXLEN){
    const vals = raw.map(Number);
    for (let dp = 5; dp >= 0; dp--){
      const l = joinLine(p, vals.map(v => trimFixed(v, dp)));
      if (l.length <= CMD_MAXLEN){ line = l; note = '（超 30 字符，小数位已收缩）'; break; }
    }
  }

  if (line.length > CMD_MAXLEN){
    log('失败：这一行 ' + line.length + ' 字符，固件缓冲上限 ' + CMD_MAXLEN
        + ' 字符，无法下发', true);
    return;
  }

  $('cline').value = line;
  sendLine(note);
}

$('btnReset').onclick = () => {
  PFLAT.forEach((p, i) => {
    const row = $('p' + i);
    if (!row) return;
    const ins = row.querySelectorAll('input');
    for (let j = 0; j < ins.length; j++) ins[j].value = p.d[j];
  });
  markChg();
};

/* ---------------- 原始命令行 ---------------- */
const QUICK = [['G','状态'], ['T','参数表'], ['H','帮助'],
               ['D A','录波 A'], ['D B','录波 B'], ['S','全停']];

$('quick').innerHTML = '快捷 '
  + QUICK.map(([, t], i) => '<a data-q="' + i + '">' + t + '</a>').join('');

$('quick').querySelectorAll('a').forEach(a => {
  a.onclick = () => { $('cline').value = QUICK[+a.dataset.q][0]; sendLine(); };
});

async function sendLine(note){
  const el = $('cline');
  const line = (el.value || '').trim();
  if (!line) return;
  if (line.length > CMD_MAXLEN){
    log('失败：这一行 ' + line.length + ' 字符，固件缓冲上限 ' + CMD_MAXLEN
        + ' 字符，无法下发', true);
    return;
  }
  try {
    const r = await fetch('/api/cmdline', {method:'POST',
      headers:{'Content-Type':'application/json'}, body: JSON.stringify({line})});
    const j = await r.json();
    log((j.ok ? '' : '失败：') + j.msg + (note || ''), !j.ok);
  } catch (e){ log('失败：' + e, true); }
}

/* ---------------- 日志 ---------------- */
function log(msg, bad){
  const el = $('log');
  const d = document.createElement('div');
  if (bad) d.className = 'e';
  d.textContent = new Date().toLocaleTimeString('zh-CN', {hour12:false}) + '  ' + msg;
  el.prepend(d);
  while (el.childNodes.length > 80) el.removeChild(el.lastChild);
  $('logr').textContent = el.childNodes.length + ' 条';
}

/* ---------------- 事件流 ---------------- */
buildParams();

const es = new EventSource('/api/stream');
es.onopen = () => { $('conn').textContent = '已连接'; $('conn').className = ''; };
es.onerror = () => { $('conn').textContent = '断线'; $('conn').className = 'bad'; };
es.onmessage = e => {
  const d = JSON.parse(e.data);
  if (d.t === 'tele') upd(d);
  else if (d.t === 'log') log(d.msg);
};
</script>
</body></html>
"""


def make_handler():
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                b = PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
                return
            if path == "/api/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                q = HUB.subscribe()
                try:
                    while True:
                        try:
                            line = q.get(timeout=10.0)
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                            continue
                        self.wfile.write(line.encode("utf-8"))
                        self.wfile.flush()
                except Exception:
                    pass
                finally:
                    HUB.unsubscribe(q)
                return
            self.send_response(404)
            self.end_headers()

        def do_POST(self):
            path = self.path.split("?")[0]
            if path not in ("/api/cmd", "/api/cmdline"):
                self.send_response(404)
                self.end_headers()
                return
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n).decode("utf-8"))
                if path == "/api/cmdline":
                    ok, msg = CMD.send_line(str(body.get("line", "")))
                else:
                    ax = body.get("axis", "A")
                    mode = int(body.get("mode", 0))
                    # ★ 主机轴默认 = 另一根轴, 而不是写死的 1(=B)。
                    #   写死 1 会让 "B 同步" 变成 "B 跟随 B", 被固件按
                    #   slave==master 拒掉 —— 现场现象就是"只有 A 轴能同步"。
                    default_master = 1 if ax == "A" else 0
                    ok, msg = CMD.set_axis(ax, mode,
                                           float(body.get("vel", 0)),
                                           float(body.get("pos", 0)),
                                           int(body.get("master", default_master)))
            except Exception as e:
                ok, msg = False, "参数错误: %r" % (e,)
            b = json.dumps({"ok": ok, "msg": msg}, ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

    return H


class SimPipe(object):
    """--sim：没有硬件时产生形状正确的假数据，走同一条组帧/页面路径。"""

    PUSH_HZ = 20.0

    def __init__(self, publish):
        self.publish = publish
        self.run_flag = True
        self.n = 0
        self.t0 = time.time()

    def stop(self):
        self.run_flag = False

    def run(self):
        while self.run_flag:
            self.n += 1
            t = time.time() - self.t0
            import math
            d = {"t": "tele", "hz": 20.0, "lat_ms": 42, "done": self.n,
                 "lost": 0, "loop_khz": 118,
                 "flags": 0x03 if int(t) % 2 else 0x01,
                 "temp": 4200 + int(40 * math.sin(t)),
                 "A": {"mode": 1, "vel": 3.0 + 0.02 * math.sin(t * 7),
                       "pos": 3.0 * t % 6.28, "uq": 0.45, "armed": True,
                       "pos_valid": True, "enc_live": True, "arrived": False,
                       "trip": False, "enc_ok": 1000 + self.n,
                       "iq": 0.12 + 0.03 * math.sin(t * 5), "iq_ref": 0.15,
                       "iq_ok": True},
                 "B": {"mode": 3, "vel": 3.0, "pos": 3.0 * t % 6.28, "uq": 0.31,
                       "armed": True, "pos_valid": True, "enc_live": True,
                       "arrived": False, "trip": False, "enc_ok": 900 + self.n,
                       "iq": 0.08 + 0.02 * math.cos(t * 3), "iq_ref": 0.0,
                       "iq_ok": True}}
            self.publish(d)
            time.sleep(1.0 / self.PUSH_HZ)


class SimCmd(object):
    def set_axis(self, ax, mode, vel=0.0, pos=0.0, master=1):
        return True, "[sim] %s 轴 模式%d vel=%.2f pos=%.2f" % (ax, mode, vel, pos)

    def send_line(self, line):
        if not line or len(line) > 30:
            return False, "[sim] 命令为空或太长"
        return True, "[sim] 已下发: %s" % line


CMD = None


def publish_url(url, name="foc_monitor.url"):
    """把真实监听地址写进 %TEMP%，由 .bat 用 start 打开浏览器。

    ★ 为什么不让 python 自己开：本机实测 webbrowser.open / os.startfile /
      subprocess 调 cmd start 全都"返回成功但浏览器进程没起来"，
      而 .bat 里的 start 一开就活。所以把这件事交给 .bat，
      python 只负责把端口告诉它（--port 改过端口时也不会开错页）。
    """
    try:
        # .bat 用环境变量给出确切路径；没给就落在脚本旁边。
        # ★ 不用 tempfile.gettempdir()：某些环境下它连一个可写临时目录都找不到，
        #   会直接抛 FileNotFoundError，而这个函数是"顺手通知一下"，不该因此失败。
        p = os.environ.get("FOC_UI_URL_FILE")
        if not p:
            p = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
        with open(p, "w", encoding="utf-8") as f:
            f.write(url)
    except Exception as e:
        print("  [warn] 写 URL 通知文件失败: %s" % e)


def open_browser(url):
    """把浏览器拉起来。返回 True 表示至少发出了一条能用的启动命令。

    ★ 不要用 python 自带的 webbrowser.open / os.startfile。
      本机实测：它返回 True，却一个浏览器进程都没有起来（ShellExecute 的
      激活被系统静默挡掉，异常还被 webbrowser 自己吞了）。表现就是
      "双击了 bat，控制台说已打开，但网页窗口根本不出现"。
      cmd /c start 走的是 cmd 自己的激活路径，实测可用。
    """
    if os.name == "nt":
        try:
            subprocess.Popen(["cmd", "/c", "start", "", url],
                             creationflags=0x08000000)   # CREATE_NO_WINDOW
            return True
        except Exception as e:
            print("  [warn] cmd start 失败: %s" % e)
    try:
        import webbrowser
        if webbrowser.open(url):
            return True
    except Exception:
        pass
    return False


def port_busy(port):
    """端口上是不是已经有一个本工具在跑了。"""
    try:
        with socket.create_connection(("127.0.0.1", port), 0.3):
            return True
    except OSError:
        return False


def main():
    global CMD
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="没有硬件时用模拟数据")
    ap.add_argument("--port", type=int, default=8771)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--hz", type=float, default=None,
                    help="遥测推送频率（默认 20）")
    args = ap.parse_args()

    if args.hz:
        Pipe.PUSH_HZ = float(args.hz)

    port = args.port
    url = "http://127.0.0.1:%d/" % port

    # ★ 已经有一个实例在跑：直接开浏览器，别再抢 CAN 设备和端口。
    #   否则第二次双击会在 bus.open() 就失败（CANalyst-II 只允许一个进程打开），
    #   控制台报"CAN 适配器打不开"，浏览器当然不会出现。
    if port_busy(port):
        print("\n 端口 %d 上已经有一个 FOC 调试台在运行，直接打开它。" % port)
        print(" 地址: %s" % url)
        publish_url(url)                 # 让 .bat 把已在跑的那个实例顶到前面
        if not args.no_browser and open_browser(url):
            print(" 已在浏览器中打开（若窗口没弹出，请手动粘贴上面的地址）")
        return 0

    threads = []
    if args.sim:
        pipe = SimPipe(HUB.publish)
        CMD = SimCmd()
    else:
        try:
            bus = F.CanBus()
            bus.open()
        except Exception as e:
            print("CAN 适配器打不开: %s" % e)
            print("  - ControlCAN.dll 是 x86 的，必须用 32 位 python"
                  "（请用 启动监视.bat，别双击 .py）")
            print("  - CANalyst-II 同一时刻只能被一个程序打开："
                  "先关掉 CANTest / CANalyst.exe / 另一个本工具")
            print("  - 想先看界面: 启动监视.bat --sim")
            return 2
        gw = F.Gateway(bus, HUB.publish)     # 只用来读 0x180 状态帧
        pipe = Pipe(bus, HUB.publish)
        CMD = Commander(HUB.publish)
        pipe.cmd = CMD                        # ★ 由 Pipe 驱动，不开独立线程
        print("CAN: %s" % bus.path)

    threads.append(threading.Thread(target=pipe.run, daemon=True))
    for th in threads:
        th.start()

    try:
        httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler())
    except OSError as e:
        print("\n 监听 %s 失败: %s" % (url, e))
        print(" 换个端口试试: 启动监视.bat --port 8772")
        return 2
    print("\n FOC 调试台 v2  %s" % ("（模拟）" if args.sim else "（真实硬件）"))
    print(" 打开: %s" % url)
    print(" 流水线深度 %d，推送上限 %.0f Hz"
          % (Pipe.Z_PIPE, Pipe.PUSH_HZ))
    print(" Ctrl+C 退出\n")
    publish_url(url)                     # 交给 .bat 去开浏览器
    if not args.no_browser:
        if not open_browser(url):
            print(" [warn] 没能自动拉起浏览器，请手动复制上面的地址到浏览器打开")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        pipe.stop()
        try:
            httpd.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
