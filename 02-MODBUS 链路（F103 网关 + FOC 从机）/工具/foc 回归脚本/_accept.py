# -*- coding: utf-8 -*-
"""Acceptance run for the dual-FOC firmware: one port open, all four requirements.

Why one open: the CH340 pulses DTR/RTS on open() and resets the board, so
re-opening the port between checks would silently reset the state each check
depends on (armed, sync pairing, position zero).

Requirement map
  1  two motors fully independent                                       -> check_independent
  2  per-axis start/stop, FREE mode switch, arrive = output off        -> check_run_stop_position
  3  sync: slave follows the master's position (master untouched)       -> check_sync (part 2)
  4  unified cmd names + state transitions (SYNC needs explicit exit)   -> check_sync (part 1, 3)

★ Mode-switch rule (2026-10-22, replaces "POS only from STOP"):
  OFF / VEL / POS switch freely in any order -- a command is enough, no S first.
  SYNC is the only exception: it is a *pair* (slave + master), so leaving it must
  be explicit (`S` / `Y OFF`); R/P while in SYNC are refused and say so.
  Entering SYNC from any mode is free (the offset settles when the slave arms).

Why the sections are ordered 4-2-3-1 rather than 1-2-3-4
  Each 'R'/'P'/'Y' that leaves STOP re-arms the axis, and arming is a 3x1s
  alignment. Ordering by *state dependency* instead of by number lets steps
  share one alignment and ends the run already stopped:
      4 then 3 share B's sync alignment (stop-leaves-sync has to happen AFTER
      the motion test, so both halves of req 4 wrap req 3's motion);
      2 ends with both axes stopped, which is req 3's precondition;
      1 ends with both axes stopped, so no teardown is needed.
  Net: 6 alignments instead of 8, and no redundant boot/stop cycles.

Speed model (see README section 8)
  The old script polled on fixed sleeps sized for the worst case and cost 139 s.
  Every wait here is now driven by something the firmware actually emits on
  that transition, plus a short-status poll where the thing being waited for
  is a *physical* outcome (rotor reaches speed, error converges):

      [A0] armed (encoder ok + aligned) -> loop active   foc_axis.c ax_arm_done
      [A0] pos reached (err=...) -> output off           foc_axis.c pos_arrive
      [A0] SYNC: slave follows A1 (offset settles ...)   foc_axis.c StartSync
      [A1] sync mode left                                foc_axis.c AxisStop
      OK ... / REJECT ...                                foc_cmd.c ack paths

  ★ This is not "shortening a timeout and hoping". A marker is proof the board
  finished; the deadline is unchanged (9 s for something that takes 3 s), so a
  broken run still fails loudly instead of quietly passing. The gain comes from
  returning at 3.1 s instead of always sleeping 9.

  ★ The one thing that must NOT be sped up by a marker is the velocity ramp.
  FOC_TARGET_ACCEL = 2 rad/s^2, so a 3 rad/s command takes 1.5 s to arrive no
  matter how fast the serial link is. That is polled at 0.1 s (was 1.0 s) so we
  catch it just after it happens instead of up to a second late.

Usage
  python _accept.py COM12          # full run
  python _accept.py COM12 -v       # also dump the whole serial transcript
"""
import re
import sys
import time

import serial
import serial.tools.list_ports

sys.path.insert(0, ".")
from _serial import Link  # noqa: E402


def _port_names():
    """Port list for the error message. `import serial` alone does not pull in
    serial.tools (a gotcha: the except below hid a missing import once)."""
    try:
        return [p.device for p in serial.tools.list_ports.comports()]
    except Exception:
        return []

PORT = "COM12"
VERBOSE = False

FAILS = []
PASSES = []
TIMINGS = []


# ==========================================================================
#  Result bookkeeping
# ==========================================================================

def ok(name, cond, detail=""):
    (PASSES if cond else FAILS).append(name)
    print("  [%s] %-52s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def section(title):
    print("\n== %s ==" % title)


def warn(name, cond, detail=""):
    """A diagnostic observation: never fails the run, always visible."""
    print("  [%s] %-52s %s" % ("ok  " if cond else "WARN", name, detail))
    return cond


def timed(label, t0):
    """Record how long a step took; the summary prints the slowest ones."""
    el = time.time() - t0
    TIMINGS.append((el, label))
    return el


def note(msg):
    print("  -- %s" % msg)


def _ab_note(n):
    """Suffix for 'the alignment needed N retries' -- silence when N==0.

    Worth surfacing rather than hiding: an abort means one I2C read of the
    AS5600 did not report a magnet, and the firmware recovered by itself. That
    is the difference between "the board is healthy" and "the board got lucky
    within a 500 ms retry", and only the count tells them apart.
    """
    return ("  (%d transient abort%s, firmware retried)"
            % (n, "" if n == 1 else "s")) if n else ""


# ==========================================================================
#  Status parsing
# ==========================================================================

def parse(out):
    """Pull per-axis fields out of the status block.

    The status line packs several `key= value` pairs, and the value is
    right-aligned (`pos=   0.000` / `pos=  -1.234`), so a naive split on '='
    yields an empty string for negatives. Regex handles both.

    ★ Only complete lines are parsed (see Link._status_ready). A half-received
    line would otherwise parse into plausible-looking wrong numbers -- exactly
    the failure mode that makes a status snapshot untrustworthy.
    """
    res = {}
    for line in out.splitlines():
        m = re.match(r"^(A[01])\s", line)
        if not m:
            continue
        d = {k: v for k, v in
             re.findall(r"(\w+)=\s*(-?[\d.]+)", line)}
        # dc is three numbers joined by '/', which the numeric regex would split
        # into just the first one -- capture it explicitly.
        dc = re.search(r"dc=(\d\.\d+/\d\.\d+/\d\.\d+)", line)
        d["dc"] = dc.group(1) if dc else "?"
        lv = re.search(r"live=(\w)", line)
        d["live"] = lv.group(1) if lv else "?"
        d["mode"] = line.split()[1]
        res[m.group(1)] = d
    sm = re.search(r"sync:\s*(\S+)", out)
    res["_sync"] = sm.group(1) if sm else "?"
    lm = re.search(r"loop=(\d+) Hz", out)
    res["_loop"] = int(lm.group(1)) if lm else 0
    tm = re.search(r"Ts_max=(\d+)", out)
    res["_ts_max"] = int(tm.group(1)) if tm else 0
    return res


def num(d, key, default=9.0):
    """Float out of a parsed dict, defaulting to a value that fails checks."""
    try:
        return float(d.get(key, default))
    except (TypeError, ValueError):
        return default


# ==========================================================================
#  Board
# ==========================================================================

class Board:
    def __init__(self, link):
        self.l = link

    def st(self, timeout=2.0):
        return parse(self.l.status(timeout))

    def run(self, axis, vel, timeout=10.0):
        """'R A 3' -- acks at once, then aligns (3x1s) without blocking.

        Returns (armed, elapsed_until_armed, aborts). The caller still has to
        wait for the ramp; see wait_speed().
        """
        ax = 0 if axis.upper() == "A" else 1
        nd, txt = self.l.cmd("R %s %g" % (axis, vel),
                             "mode STOP -> RUN", "REJECT", timeout=3.0)
        if nd != "mode STOP -> RUN":
            return False, 0.0, 0
        return self.l.arm(ax, timeout=timeout)

    def wait_speed(self, axis, pred, timeout=6.0, interval=0.1):
        """Poll status until the axis physically reaches the asked-for speed.

        ★ This is a real wait, not a lazy sleep: the ramp is 2 rad/s^2, so the
        rotor genuinely takes over a second to arrive. Polling at 0.1 s instead
        of the old 1.0 s is what makes it cheap -- same deadline, tighter catch.
        """
        key = "A0" if axis.upper() == "A" else "A1"
        return self.poll_until(
            lambda s: pred(num(s.get(key, {}), "w", 0)),
            timeout=timeout, interval=interval)

    def poll_until(self, pred, timeout=8.0, interval=0.1):
        """Sample status until `pred(status)` holds. Returns (status, ok, elapsed).

        Every physical wait in this run (speed reached, position advanced,
        error converged) goes through here, so each one has the same shape:
        keep the full deadline, return as soon as reality says so, and hand the
        triggering snapshot back to the caller instead of re-polling for it
        (a second read is a second chance to sample a different moment than
        the one you judged on).
        """
        t0 = time.time()
        s = self.st()
        while not pred(s):
            if time.time() - t0 >= timeout:
                return s, False, time.time() - t0
            time.sleep(interval)
            s = self.st()
        return s, True, time.time() - t0

    def settle(self, axis, timeout=6.0):
        """'S <axis>' + wait for the done line, then let one 1kHz tick land."""
        self.l.cmd("S %s" % axis, "output off, not locked",
                   "sync mode left", "OK STOP", timeout=timeout)
        self.l._drain(0.04)

    def stop_all(self, timeout=6.0):
        self.l.cmd("S", "OK STOP both", timeout=timeout)
        self.l._drain(0.04)

    def move_to(self, axis, rad, timeout=12.0):
        """'P A 1.0' then wait for the arrival marker instead of sleeping 12 s.

        ★ Entering POS from STOP re-arms the axis, so the first move pays a 3 s
        alignment; a move that is already in POS does not. Both cases are
        handled by racing the two markers, so we never guess which one applies.

        Returns (arrived, elapsed).
        """
        ax = 0 if axis.upper() == "A" else 1
        self.l.clear()
        self.l.send("P %s %g" % (axis, rad))
        nd, _ = self.l.wait_for(("REJECT", "OK POS"), 3.0, quiet=0.02)
        if nd != "OK POS":
            return False, 0.0

        # Optional alignment phase: whichever comes first tells us where we are.
        nd, _ = self.l.wait_for(("[A%d] %s" % (ax, self.l.MARK_ARMED),
                                 "[A%d] %s" % (ax, self.l.MARK_POS)), timeout)
        if nd is None:
            return False, timeout
        if nd.endswith(self.l.MARK_POS):
            return True, 0.0

        nd, el = self.l.wait_for(("[A%d] %s" % (ax, self.l.MARK_POS),),
                                 timeout, quiet=0.04)
        return (nd is not None), el


# ==========================================================================
#  Checks
# ==========================================================================

def check_sync(b):
    """Requirements 3 and 4 -- one sync session, shared alignment.

    ★ req 4 = "unified names + state transitions (SYNC needs explicit exit)".
      req 3 = "slave tracks the master's position".
      The pairing is established once (Y B A -> 3 s alignment), then:
          enter sync              <- req 4 (from any mode, no stop needed)
          R/P refused while in sync <- req 4 (only SYNC cannot be left implicitly)
          master moves            <- req 3
          stop leaves sync        <- req 4 (explicit exit)
      Doing stop-leaves-sync BEFORE the motion test would force a second
      alignment for req 3; doing it after costs nothing.
    """
    section("req 4: unified cmd names + state transitions")

    nd, txt = b.l.cmd("Y B A", "SYNC: slave follows", "REJECT", timeout=3.0)
    last = [ln for ln in txt.strip().splitlines() if ln.strip()]
    ok("Y B A accepted (slave B, master A)",
       nd == "SYNC: slave follows", last[-1][:48] if last else "")

    t = time.time()
    armed, align_s, aborts = b.l.arm(1, timeout=10.0)
    note("B aligned as sync slave in %.1f s%s"
         % (timed("sync: B align", t),
            (" (%d transient abort%s)" % (aborts, "" if aborts == 1 else "s"))
            if aborts else ""))
    ok("B armed as sync slave", armed, "%.1f s" % align_s)

    s = b.st()
    ok("Y B A enters sync (B follows A)", s.get("_sync") == "A1", s.get("_sync"))

    # ★★ 同步是唯一"必须显式退出"的模式 ★★
    #   直接给 R / P 必须被拒绝(并提示先 S / Y OFF), 而不是悄悄把配对拆掉。
    #   这两条是本次规则变更的核心: 进同步不用先停, 但【出】同步必须显式。
    _, r = b.l.cmd("R B 2", "REJECT", "OK RUN", timeout=2.0)
    ok("RUN refused while in SYNC (exit sync first)", "REJECT" in r, r.strip()[:60])
    _, r = b.l.cmd("P B 0.5", "REJECT", "OK POS", timeout=2.0)
    ok("POS refused while in SYNC (exit sync first)", "REJECT" in r, r.strip()[:60])
    s = b.st()
    ok("B still in SYNC after both refusals (no half state)",
       s.get("A1", {}).get("mode") == "SYNC", s.get("A1", {}).get("mode"))

    # ---------------- requirement 3: follow the master ----------------
    section("req 3: sync -- slave tracks the master's position")

    # ★★ 顺序: 先让主机武装并转起来, 再武装从机 ★★
    #   两个理由, 都是实测出来的:
    #   (1) 武装会把 pos 清零(pos_zero = total), 所以基线必须在主机武装
    #       【之后】取。在之前取, |dA| 量到的是这次坐标重设的跳变而不是真实
    #       位移 —— 旧脚本正是这样报出 |dA|=20 rad 的"通过"。
    #   (2) 主机武装时会短暂动一下(静止矢量台阶), 若从机已经武装, 它会把
    #       这一下跟着走掉, 于是"从机动了多少"里混进了主机的对齐动作。
    #       先转主机、再从机加入, 从机的基线是在主机已经在动的时候建立的,
    #       之后就只反映真跟随。
    t = time.time()
    armed_a, _, _ab = b.run("A", 2.5)
    note("master A armed in %.1f s" % timed("req3: master arm", t))

    s, spinning, _ = b.wait_speed("A", lambda w: abs(w) > 2.0, timeout=8.0)
    if not spinning:
        ok("master A reached commanded speed", False,
           "w=%s (ramp incomplete, |dA| check below would be unfair)"
           % s.get("A0", {}).get("w"))

    # B is already in SYNC but its slave offset was taken before A armed, so it
    # has been idle; it now tracks A from wherever it is. Take the baseline at
    # this instant -- both axes live, no further re-alignment will happen.
    s0 = b.st()
    a0 = num(s0.get("A0", {}), "pos", 0)
    b0 = num(s0.get("A1", {}), "pos", 0)

    # Turn A (the master). B must track, and A must be unaffected by the sync.
    # ★ 直接等【位移】够大, 而不是等某个固定时刻: 2.5 rad/s 下 0.6 s 就走 1.5 rad。
    #   轮询 pos 差值既不会早采(读到 w≈0 的假"没动"), 也不会白等。
    t = time.time()
    s, moved, _ = b.poll_until(
        lambda st: abs(num(st.get("A0", {}), "pos", a0) - a0) > 1.5, timeout=6.0)
    note("master A travelled >1.5 rad in %.1f s"
         % timed("req3: master motion", t))

    da = num(s.get("A0", {}), "pos", a0) - a0
    db = num(s.get("A1", {}), "pos", b0) - b0
    e_now = num(s.get("A1", {}), "err", 9)

    ok("master A actually moved (test is meaningful)", moved and abs(da) > 1.0,
       "dA=%+.2f rad" % da)
    ok("slave B followed the master's motion", abs(db) > 1.0,
       "dB=%+.2f rad" % db)

    # ★ 这里【不】用瞬态的 |err| 峰值当"跑飞"判据。
    #   同步从机跟的是一个【在动的】目标, 稳定匀速跟踪时纯 P 天然有滞后
    #   err ≈ v/Kp(主机 2.5 rad/s、Kp=5 时约 0.5 rad); 而刚起步那一段滞后
    #   更大。把"起步滞后"当成"跑飞"是判据用错了 —— 真正要排除的是【发散】:
    #   误差应当有界、并在主机停后收敛。所以下面两条才是有效判据。
    ok("B tracked with bounded error (no divergence)", abs(e_now) < 3.0,
       "|err|=%.2f rad while master at speed" % abs(e_now))

    b.settle("A")

    # After A stops, B must settle (not oscillate, not keep driving).
    # ★ Wait for convergence rather than sampling at a fixed instant: right
    #   after the master stops the slave is still carrying the tracking error
    #   it accumulated while the master was moving. Sampling too early measures
    #   "still converging", not "did it settle".
    # ★ 0.4 s 轮询而不是 1 s: 实测 err 在 1~2 秒内就落到 0.03 以下, 循环本来
    #   就是"到了就 break", 缩短只降低失败代价, 不改变成功路径的判据。
    e2, s2 = 9.0, None
    t = time.time()
    for _ in range(8):
        time.sleep(0.35)
        s2 = b.st()
        e2 = abs(num(s2.get("A1", {}), "err", 9))
        if e2 < 0.1:
            break
    waited = timed("req3: slave settle", t)
    ok("after master stops, slave settles (|err| small)", e2 < 0.2,
       "err=%.3f rad after %.1f s" % (e2, waited))

    if s2:
        ok("master A left in STOP and untouched", s2["A0"]["mode"] == "STOP")
        ok("slave holds position with output ~0 (not driving hard)",
           abs(num(s2["A1"], "uq", 9)) < 0.5, "uq=%s" % s2["A1"]["uq"])

    # ---------------- back to requirement 4: stop leaves sync ----------------
    section("req 4: stop leaves sync mode")

    b.l.cmd("S B", "sync mode left", "OK STOP", timeout=4.0)
    s = b.st()
    ok("stop LEAVES sync mode (req 4)", s.get("_sync") == "none",
       "sync=%s" % s.get("_sync"))
    ok("B back to STOP after leaving sync",
       s.get("A1", {}).get("mode") == "STOP")


def check_run_stop_position(b):
    """Requirement 2 -- separate start/stop, free mode switching, arrive = off."""
    section("req 2: run / stop / position (stop = unpowered, unlocked)")

    s = b.st()
    ok("after S: both axes report STOP",
       s.get("A0", {}).get("mode") == "STOP" and
       s.get("A1", {}).get("mode") == "STOP")
    ok("after S: output is off (uq=0 on both)",
       abs(num(s.get("A0", {}), "uq", 9)) < 0.05 and
       abs(num(s.get("A1", {}), "uq", 9)) < 0.05)
    ok("after S: duty returns to 0.50/0.50/0.50 (no DC excitation)",
       s.get("A0", {}).get("dc", "?") == "0.50/0.50/0.50")

    t = time.time()
    armed, _, _ab = b.run("A", 2)
    note("A re-aligned in %.1f s%s"
         % (timed("req2: A align", t), _ab_note(_ab)))

    # ★★ 新模式规则: RUN 中直接给 P 必须被接受 ★★
    #   原脚本断言的是"POS 在 RUN 下被拒绝"(需求 2 的门控); 现在需求是
    #   "除同步外自由切换", 所以断言相反的行为。
    #   ★ 这里只验【模式层】该负责的部分: ack 接受 + 真的重新武装(能出力)。
    #     "收敛到 +1.0 并撤压"由下面两条 POS 检查覆盖 —— POS 到位判据本身有
    #     一个【既有】的粘滑极限环问题(见 AGENT-交接.md §14.6), 在一条
    #     "验证模式切换"的检查里重复踩它, 只会把两个问题混成一个。
    t = time.time()
    _, r = b.l.cmd("P A 1.0", "REJECT", "OK POS", timeout=2.0)
    ok("POS accepted while RUN (free mode switch)", "OK POS" in r, r.strip()[:48])

    nd, _ = b.l.wait_for(("[A0] %s" % b.l.MARK_ARMED,), 6.0, quiet=0.04)
    ok("RUN -> POS re-arms after the switch (not just an ack)", nd is not None,
       "armed marker %s" % ("seen" if nd else "MISSING"))
    note("RUN -> POS switched in %.1f s" % timed("req2: run->pos", t))
    b.settle("A")

    # position from STOP: this re-arms A, so the move includes a 3 s alignment
    t = time.time()
    arrived, _ = b.move_to("A", 1.0)
    el = timed("req2: A -> +1.0", t)
    note("A -> +1.0 rad in %.1f s (arrival marker incl. %.0f s alignment)"
         % (el, 3.0 if arrived else 0))

    s = b.st()
    a = s.get("A0", {})
    err = abs(num(a, "err"))
    ok("POS accepted from STOP and converges to +1.0 rad",
       arrived and a.get("mode") == "POS" and err < 0.15,
       "pos=%s err=%s%s"
       % (a.get("pos"), a.get("err"),
          "" if arrived else "  [no arrival marker: known stick-slip, "
                             "AGENT-交接.md 14.6]"))
    ok("POS arrival leaves output OFF (not locked)",
       abs(num(a, "uq", 9)) < 0.05, "uq=%s" % a.get("uq"))

    t = time.time()
    arrived, _ = b.move_to("A", -1.0)
    note("A -> -1.0 rad in %.1f s (already armed, no re-alignment)"
         % timed("req2: A -> -1.0", t))

    s = b.st()
    a = s.get("A0", {})
    ok("POS negative target converges (-1.0 rad)",
       arrived and abs(num(a, "err")) < 0.15,
       "pos=%s err=%s%s"
       % (a.get("pos"), a.get("err"),
          "" if arrived else "  [no arrival marker: known stick-slip, "
                             "AGENT-交接.md 14.6]"))
    b.settle("A")


def check_independent(b):
    """Requirement 1 -- neither axis may be slaved to the other."""
    section("req 1: two motors fully independent")

    t = time.time()
    armed, _, _ab = b.run("A", 3)
    note("A armed in %.1f s%s"
         % (timed("req1: A align", t), _ab_note(_ab)))

    # ★ 必须等转速爬上来: 目标 3 rad/s、斜率 2 rad/s^2 -> 1.5 s 才到。原脚本
    #   用 6 次 x 1 秒盲等; 这里 0.1 s 轮询, 到位立刻返回, 判据不变。
    s, moving, ramp_s = b.wait_speed("A", lambda w: abs(w) > 1.5, timeout=8.0)
    a, bb = s.get("A0", {}), s.get("A1", {})
    ok("A armed and turning (+3 rad/s)",
       armed and moving and a.get("mode") == "RUN",
       "w=%s after %.1f s ramp" % (a.get("w"), ramp_s))

    # ★ 阈值用 0.2 rad/s 而不是 0.05: 停止态的转子"不通电、自由", 台架上的气流/
    #   振动/磁阻力矩都会让它轻微晃。12 位编码器 1 码 = 0.077 rad/s, 所以 0.05
    #   这个阈值本身就在量化噪声以下, 会偶尔误报。
    #   真正要证明的是"B 没有被 A 带动" —— 那表现为 B 完全不出力(uq=0)、
    #   速度与 A 差一个数量级, 用 0.2 判足够, 也更贴合物理。
    ok("B untouched while A runs (still STOP)",
       bb.get("mode") == "STOP" and abs(num(bb, "w", 0)) < 0.2,
       "mode=%s w=%s uq=%s" % (bb.get("mode"), bb.get("w"), bb.get("uq")))
    b.stop_all()

    # B alone, reverse -- proves neither axis is slaved to the other
    t = time.time()
    armed, _, _ab = b.run("B", -2)
    note("B armed in %.1f s%s"
         % (timed("req1: B align", t), _ab_note(_ab)))

    # ★ 阈值取 -1.0 而不是"刚过字面值就判": 实测 B 稳态在 -1.60..-1.92 之间
    #   (均值 -1.65, 带载/摩擦差异), 斜率 2 rad/s^2 下 0.6~1.0 秒到位。
    #   原脚本用 1.0 s 盲等, 恰好卡在斜坡末端 —— 一次实测读到 -1.009, 差
    #   0.009 就判失败, 那是判据卡在噪声边缘, 不是固件的问题。
    #   这里等它真的进到 -1.2 以内(仍在斜坡上, 但已明确越过"没转"的界线),
    #   判据本身反而更贴近"它在按 -2 rad/s 方向转"这件事。
    s, moving, ramp_s = b.wait_speed("B", lambda w: w < -1.2, timeout=8.0)
    a, bb = s.get("A0", {}), s.get("A1", {})
    ok("B armed and turning (-2 rad/s, reverse)",
       armed and moving and bb.get("mode") == "RUN",
       "w=%s after %.1f s ramp" % (bb.get("w"), ramp_s))
    ok("A stays stopped while B runs",
       a.get("mode") == "STOP" and abs(num(a, "w", 0)) < 0.2,
       "mode=%s w=%s" % (a.get("mode"), a.get("w")))
    b.stop_all()


def check_health(b, boot_ok):
    """Diagnostics only -- shapes the report, deliberately does NOT gate the exit code.

    These are properties of the firmware's self-reporting, not of the four
    requirements. Mixing them into PASS/FAIL would make the acceptance run
    flaky (they are non-deterministic) and would also let a diagnostic failure
    masquerade as a requirement failure. They are printed separately instead.

    loop    g_loop_hz sits in front of every "is the control loop alive" claim
            in the README, which says 40-75 kHz is normal and "几 kHz 说明有东西
            在阻塞主循环". The board reports 1.5-7.6 kHz, i.e. its own documented
            "blocked" range, while Ts_max on the same line is 0.5-1.9 ms. The
            two cannot both be true, and a separately instrumented build showed
            the counter wraps: s_win_cnt * 1000000u is uint32 and a 300 ms
            window overflows it above 4294 Hz (this loop really runs 32-250 kHz).
            So the reported number is an artifact, not a measurement.

    jmp     enc_jump_drop counts samples discarded as physically impossible
            (|delta| > 1 rad in one 1 kHz tick). Non-zero means the guard fired,
            which is the guard doing its job -- but it also means the control
            loop was handed a wrong angle at that instant, so it is worth
            seeing rather than hiding. Observed 0-2 per run.
    """
    section("diagnostics (does not affect PASS/FAIL)")

    s = b.st()
    loop, ts = s.get("_loop", 0), s.get("_ts_max", 0)
    reported_ok = loop >= 8000
    warn("loop rate self-report is plausible", reported_ok,
         "loop=%s Hz, Ts_max=%d us -- below the firmware's own documented "
         "40-75 kHz normal range" % (loop, ts))

    jmp = 0
    aborts = getattr(b.l, "aborts", 0)
    for ax in ("A0", "A1"):
        jmp += int(num(s.get(ax, {}), "jmp", 0))
    warn("no encoder samples discarded as impossible", jmp == 0,
         "A0+A1 jmp=%d (guard fired; each one was a wrong angle into the loop)"
         % jmp)

    warn("all alignments succeeded first try", aborts == 0,
         "%d transient abort(s) across the run (firmware retried and "
         "recovered)" % aborts)

    if not boot_ok:
        warn("boot banner seen", False, "no banner -- see message above")


# ==========================================================================
#  Main
# ==========================================================================

def main():
    global PORT, VERBOSE
    argv = [a for a in sys.argv[1:] if not a.startswith("-")]
    if argv:
        PORT = argv[0]
    VERBOSE = "-v" in sys.argv or "--verbose" in sys.argv

    t_start = time.time()
    try:
        l = Link(PORT)
    except serial.SerialException as e:
        # A wrong/absent port must fail in one line, not a traceback: this is
        # the most common way to run the script wrong (board unplugged, or the
        # CH340 re-enumerated to a different COM number).
        print("!! cannot open %s: %s" % (PORT, e))
        print("   available ports: %s"
              % (", ".join(_port_names()) or "none"))
        return 2
    print("boot ok: %s  (%.1f s)" % (l.boot_ok, l.boot_seconds))
    if not l.boot_ok:
        print("\n!! no banner -- wrong port / board not running / bootloader stuck")
        print(l.buf[-400:])
        l.close()
        return 2

    b = Board(l)
    try:
        check_sync(b)               # req 4 + 3: shares B's sync alignment
        check_run_stop_position(b)  # req 2: ends with both axes stopped
        check_independent(b)        # req 1: also ends stopped
        check_health(b, l.boot_ok)
    finally:
        b.stop_all()
        if VERBOSE:
            print("\n---- full serial transcript ----")
            print(l.all_text)
        l.close()

    total = time.time() - t_start

    print("\n" + "=" * 62)
    print("PASS %d / FAIL %d   (%.1f s)" % (len(PASSES), len(FAILS), total))
    if FAILS:
        for f in FAILS:
            print("  FAILED: %s" % f)
    print("=" * 62)

    if TIMINGS:
        print("\nslowest steps:")
        for el, label in sorted(TIMINGS, reverse=True)[:8]:
            print("  %6.2f s  %s" % (el, label))

    # ★ 输出被静默丢弃会让"没看到那一行"被误判成"固件没走到那一步"。
    if "TX truncated" in l.all_text:
        print("\n!! firmware reported TX truncation -- some lines were dropped")
        return 1
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
