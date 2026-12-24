# -*- coding: utf-8 -*-
"""Shared COM helpers for the dual-FOC board (manual poking + acceptance run).

Two access patterns, and they are NOT interchangeable:

  collect(ser, seconds)   read for the FULL window, never return early.
                          For the manual CLI (`python _serial.py COM12 --cmd ...`),
                          where nobody knows what "done" looks like.

  Link                    return the moment the firmware prints the marker you
                          are waiting for. For `_accept.py`.

Why Link is safe AND fast
-------------------------
collect()'s docstring warns that early-returning silently truncates the wait.
That warning is about *guessing* a short timeout -- a quiet gap says nothing
about whether the board is finished. Link does not guess: every state
transition the acceptance run depends on already prints a UNIQUE line from
firmware:

    [A0] armed (encoder ok + aligned) -> loop active    alignment finished
    [A0] pos reached (err=0.0100 rad) -> output off     move converged
    [A0] SYNC: slave follows A1 (offset settles ...)    sync pair formed
    [A1] sync mode left                                 sync released
    OK STOP both  /  OK RUN A0 v=3.00  /  REJECT ...    command ack

So "wait for the marker" is both faster than a fixed budget (no need to cover
the worst case) and stricter (there is no way to move on before the firmware
actually reported the transition).

Reset shape (verified on this hardware, see AGENT-烧录复位说明.md):
    DTR and RTS must be raised *together*, then released *together*.
    Pulsing either one alone does nothing.

Read with read_avail(): ser.read(n) blocks until n bytes arrive, which makes a
"wait and see" loop hang for the full timeout on every quiet poll.
"""
import argparse
import re
import time

import serial


def read_avail(ser, maxlen=8192):
    n = ser.in_waiting
    return ser.read(min(n, maxlen)) if n else b""


def complete_lines(text):
    """Drop a trailing partial line from a transcript.

    ★ A partial status line is DANGEROUS, not merely incomplete: it still
      starts with ``A0``/``A1`` and its leading fields parse fine, so a parser
      silently receives a truncated record instead of an error.  The sync-only
      fields (``src=`` / ``ff=`` / ``i=``) live at the END of the line, so they
      are exactly what gets lost -- and ``i=`` is the very number
      ``_synchold.py`` scores.  Measured: ``i=+nan`` with the verdict flipping
      PASS <-> WARNING on identical runs.

    Keep every line that ends in a newline; drop the rest.
    """
    if not text:
        return text
    if text.endswith("\n"):
        return text
    cut = text.rfind("\n")
    return text[:cut + 1] if cut >= 0 else ""


def reset_board(ser):
    # ★ open() 本身会拨一次 DTR/RTS, CH340 需要一点时间稳定下来才认后面的
    #   复位脉冲 —— 不等的话, 大约每五次就有一次复位不生效, 表现为
    #   "!! no banner -- wrong port / board not running", 而对同一块板重试
    #   一次又好了。那不是板子的问题, 是打开后立刻打脉冲的问题。
    ser.dtr = False
    ser.rts = False
    time.sleep(1.5)
    ser.reset_input_buffer()       # must happen BEFORE the pulse
    ser.reset_output_buffer()
    ser.setDTR(True)
    ser.setRTS(True)
    time.sleep(0.15)
    ser.setDTR(False)
    ser.setRTS(False)


def collect(ser, seconds):
    """Read for the FULL `seconds`, never returning early.

    Early-returning on a quiet gap looks convenient but silently truncates the
    wait: the caller then issues the next command while the board is still
    booting, the byte is consumed by the BootLoader's 2 s 'w' window, and the
    command is simply lost -- which reads exactly like "the firmware ignores
    commands". Always spend the whole budget.
    """
    buf = b""
    end = time.time() + seconds
    while time.time() < end:
        d = read_avail(ser)
        if d:
            buf += d
        else:
            time.sleep(0.02)
    return buf.decode("utf-8", "replace")


# ==========================================================================
#  Link -- event-driven talker, used by _accept.py
# ==========================================================================

class Link:
    """One open port, marker-driven reads.

    Only ever opened once per run: the CH340 pulses DTR/RTS on open() and
    resets the board, so re-opening would silently reset the state (armed /
    sync pairing / position zero) that each later check depends on.
    """

    #: transition lines the firmware emits (grep these in foc_axis.c / foc_cmd.c)
    MARK_BANNER = "dual-FOC"
    MARK_ARMED  = "armed (encoder ok"
    MARK_ABORT  = "align ABORT"
    MARK_POS    = "pos reached"
    MARK_SYNC   = "SYNC: slave follows"
    MARK_UNSYNC = "sync mode left"

    def __init__(self, port, baud=115200, boot_timeout=12.0):
        self.s = serial.Serial(port, baud, timeout=0.02,
                               bytesize=serial.EIGHTBITS,
                               parity=serial.PARITY_NONE,
                               stopbits=serial.STOPBITS_ONE)
        self.buf = ""           # transcript of the current step
        self.all_text = ""      # transcript of the whole run (truncation check)
        self.boot_seconds = 0.0
        self.boot_ok = False
        self.aborts = 0         # alignment retries absorbed during this run

        self.s.dtr = False
        self.s.rts = False
        time.sleep(0.05)
        self._boot(boot_timeout)

    # ---------------- plumbing ----------------
    def _pump(self, timeout):
        """Append whatever is available; False if nothing arrived in `timeout`."""
        end = time.time() + timeout
        while True:
            n = self.s.in_waiting
            if n:
                d = self.s.read(n).decode("utf-8", "replace")
                self.buf += d
                self.all_text += d
                return True
            if time.time() >= end:
                return False
            time.sleep(0.004)

    def _drain(self, seconds):
        """Keep reading for `seconds` so trailing lines land in .buf."""
        end = time.time() + seconds
        while time.time() < end:
            self._pump(0.01)

    def clear(self):
        self.buf = ""

    def send(self, line):
        self.s.write((line + "\n").encode())
        self.s.flush()

    def wait_for(self, needles, timeout, quiet=0.0):
        """Block until any needle appears. Returns (needle_or_None, elapsed)."""
        t0 = time.time()
        while True:
            for nd in needles:
                if nd in self.buf:
                    if quiet:
                        self._drain(quiet)
                    return nd, time.time() - t0
            if time.time() - t0 >= timeout:
                return None, time.time() - t0
            self._pump(0.02)

    def cmd(self, line, *needles, **kw):
        """Send one line, wait for any of `needles`. Returns (matched, text)."""
        timeout = kw.pop("timeout", 3.0)
        quiet = kw.pop("quiet", 0.03)
        self.clear()
        self.send(line)
        if not needles:
            self._drain(min(timeout, 0.15))
            return None, self.buf
        nd, _ = self.wait_for(needles, timeout, quiet)
        return nd, self.buf

    # ---------------- board-specific ----------------
    def _boot(self, timeout):
        reset_board(self.s)
        t0 = time.time()
        nd, _ = self.wait_for((self.MARK_BANNER,), timeout)
        self.boot_seconds = time.time() - t0
        self.boot_ok = nd is not None

    def arm(self, axis, timeout=10.0):
        """Wait for axis `axis` (0=A, 1=B) to finish its 3x1s alignment.

        ★ An `align ABORT` is NOT fatal, and treating it as fatal made the
        acceptance run flaky (roughly 1 in 5 failed on B). Both abort reasons
        -- "encoder no reply" and "no magnet" -- come from a single I2C read of
        the AS5600 (STATUS 0x0B, MD bit). The firmware does not give up on that
        either: ax_acquire() re-probes every FOC_ENC_PROBE_US (500 ms) and
        simply aligns on the next attempt that reads cleanly.

        So this mirrors the firmware: keep waiting through aborts until the
        overall deadline, and report how many attempts it took. A genuinely
        absent magnet never arms, so it still fails -- at the same deadline,
        with the abort count as evidence about why.

        Returns (ok, elapsed, aborts).
        """
        armed = "[A%d] %s" % (axis, self.MARK_ARMED)
        abort = "[A%d] %s" % (axis, self.MARK_ABORT)
        t0 = time.time()
        aborts = 0
        while True:
            left = timeout - (time.time() - t0)
            if left <= 0:
                return False, time.time() - t0, aborts
            nd, _ = self.wait_for((armed, abort), left, quiet=0.06)
            if nd == armed:
                return True, time.time() - t0, aborts
            if nd is None:
                return False, time.time() - t0, aborts
            aborts += 1            # firmware retries on its own: count and wait
            self.aborts = aborts
            self._drain(0.05)

    def _status_ready(self):
        """True once both A0 and A1 status lines are completely in .buf.

        Only lines that end in a newline count: a half-received line would
        parse to garbage and, worse, look like a real (wrong) reading.
        """
        seen = set()
        for ln in self.buf.splitlines(keepends=True):
            if not ln.endswith("\n"):
                continue
            m = re.match(r"^(A[01])\s", ln)
            if m and "live=" in ln:
                seen.add(m.group(1))
        return len(seen) >= 2

    def status(self, timeout=3.0):
        """Send 'G' and return the text once both axis lines are complete.

        ★ The returned text is trimmed to COMPLETE lines only.
          Without this the tail can hold a half-received status line: it still
          matches ``^A[01]`` and parses fine, so callers get a *plausible but
          truncated* record rather than an obvious error.  Measured symptom:
          ``i=`` (the last field group of a SYNC line) silently falls off, so
          ``_synchold.py`` reported ``i=+nan`` and its verdict flipped between
          PASS/WARNING on otherwise identical runs.

          This is the measurement-side twin of the firmware pitfall documented
          as "the diagnostic field itself lies": a partial line is not a
          reading, so it must never be handed to a parser.
        """
        self.clear()
        self.send("G")
        t0 = time.time()
        while not self._status_ready():
            if time.time() - t0 >= timeout:
                break
            self._pump(0.02)
        return complete_lines(self.buf)

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


# ==========================================================================
#  Manual CLI
# ==========================================================================

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--cmd", action="append", default=[],
                    help="send a line, then wait --wait seconds")
    ap.add_argument("--wait", type=float, default=1.0)
    ap.add_argument("--reset", action="store_true", help="pulse reset first")
    ap.add_argument("--boot-wait", type=float, default=2.0)
    ap.add_argument("--passive", type=float, default=0.0,
                    help="just listen for N seconds, send nothing")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.1,
                        bytesize=serial.EIGHTBITS,
                        parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE)
    try:
        ser.dtr = False
        ser.rts = False
        time.sleep(0.2)
        if args.reset:
            reset_board(ser)
            print("---- after reset ----")
            print(collect(ser, args.boot_wait))
        else:
            # Opening the port already toggled DTR/RTS on most CH340 setups and
            # reset the board, so the firmware is (re)booting right now. Drain
            # the banner before sending anything, otherwise the first command
            # lands while App/motor init still owns the main loop.
            time.sleep(0.05)
            print("---- boot ----")
            print(collect(ser, args.boot_wait))

        if args.passive:
            print(collect(ser, args.passive))
            return

        for c in args.cmd:
            ser.write((c + "\n").encode())
            ser.flush()
            print("---- > %s ----" % c)
            print(collect(ser, args.wait))
    finally:
        ser.close()


if __name__ == "__main__":
    main()
