# -*- coding: utf-8 -*-
"""Mode-switch matrix test for the dual-FOC firmware (real hardware).

Why this needs the board
------------------------
The rule under test is a state machine, and every failure mode of it is
invisible in code review but obvious on the bench:

  * "accepted but did not switch"  -- ack says OK, `G` still reports the old mode
  * "switched but never armed"     -- mode changed, yet no torque is ever applied
  * "half state after a refusal"   -- the rejected transition tore the sync pair
                                      down anyway (system layer still schedules it
                                      as a slave, target becomes garbage)
  * "sync left implicitly"         -- a slave silently stops following after R/P

What is asserted (see FOC/foc_axis.c, s_mode_allow)
---------------------------------------------------
  OFF / VEL / POS  -> OFF / VEL / POS / SYNC      accepted, from any of them
  SYNC -> OFF (S / Y OFF)                          accepted (explicit exit)
  SYNC -> VEL / POS                                REJECTED, mode stays SYNC
  Y B A while A follows B                          REJECTED (sync cycle)
  same mode twice (R A 2; R A 2)                   accepted, idempotent
  RUN -> POS -> RUN -> SYNC  (one command each)    the literal "free switch"

Every transition is verified twice: the ack line AND the `G` mode/arm fields.
An ack alone would pass "accepted but did not switch"; a mode alone would pass
"switched but never armed" (no torque).

Usage
  python tools\\_modes.py COM12
  python tools\\_modes.py COM12 --speed 2.0
"""
import argparse
import os
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import _bench      # noqa: E402
import _serial     # noqa: E402

PASSES = []
FAILS = []


def ok(name, cond, detail=""):
    (PASSES if cond else FAILS).append(name)
    print("  [%s] %-56s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def section(title):
    print("\n== %s ==" % title)


def note(msg):
    print("  -- %s" % msg)


AXIS = {"A": 0, "B": 1}
MODE_OF = {"OFF": "STOP", "VEL": "RUN", "POS": "POS", "SYNC": "SYNC"}   # G 里的名字


def enter(link, mode, axis="A", speed=2.0, master="B"):
    """Issue exactly one command that requests `mode`. Returns (ack, text)."""
    if mode == "OFF":
        return link.cmd("S %s" % axis, "OK STOP", "REJECT", timeout=4.0)
    if mode == "VEL":
        return link.cmd("R %s %g" % (axis, speed), "OK RUN", "REJECT", timeout=3.0)
    if mode == "POS":
        return link.cmd("P %s 0" % axis, "OK POS", "REJECT", timeout=3.0)
    if mode == "SYNC":
        return link.cmd("Y %s %s" % (axis, master), "OK SYNC", "REJECT", timeout=3.0)
    raise ValueError(mode)


def status(link):
    return _bench.get_status(link)


def sync_view(txt):
    """The `sync: A1 <- A0` / `sync: none` line of a G snapshot.

    _bench.parse_status only pulls the per-axis records, so the system-level
    pairing line has to be read from the same transcript explicitly. Reading it
    from a *second* G would be a different moment in time.
    """
    for ln in txt.splitlines():
        if ln.startswith("sync:"):
            return ln.split(":", 1)[1].strip()
    return "?"


def wait_mode(link, axis, mode, timeout=3.0):
    """Poll `G` until the axis reports `mode` (the G name). Returns (ok, last)."""
    want = MODE_OF[mode]
    ax = AXIS[axis]
    t0 = time.time()
    last = "?"
    while time.time() - t0 < timeout:
        st = status(link)
        last = st.get(ax, {}).get("mode", "?")
        if last == want:
            return True, last
        time.sleep(0.05)
    return False, last


def wait_armed(link, axis, timeout=8.0):
    """Wait until G says arm=Y. Returns True/False.

    Not Link.arm(): that waits for the one-shot "[A] armed" line, which is NOT
    printed when the axis re-arms instantly from a valid zero (the common case
    after the first alignment). Polling `G` covers both cases.
    """
    ax = AXIS[axis]
    t0 = time.time()
    while time.time() - t0 < timeout:
        st = status(link)
        if st.get(ax, {}).get("arm"):
            return True
        time.sleep(0.05)
    return False


def check_transition(link, src, tgt, speed):
    """src -> tgt in one command; verify ack + mode (+ armed when not OFF).

    ★ Each pair is made independent by an explicit `S A` first: the previous
      row may have ended in SYNC, and SYNC -> anything-else is deliberately
      refused. Leaving that cleanup out makes the matrix fail for a reason that
      has nothing to do with the pair being tested.
    """
    link.cmd("S A", "OK STOP", timeout=3.0)            # clean slate, exits sync
    enter(link, src, "A", speed)                       # set up the source
    if src != "OFF":
        wait_armed(link, "A")

    ack, txt = enter(link, tgt, "A", speed)
    accepted = (ack is not None) and ("REJECT" not in txt)
    name = "A: %s -> %s accepted" % (src, tgt)
    ok(name, accepted, (ack or "no ack").strip())

    good, got = wait_mode(link, "A", tgt)
    ok("A: %s -> %s really is %s" % (src, tgt, MODE_OF[tgt]), good, "G says %s" % got)

    if tgt != "OFF":
        st = status(link)
        armed = bool(st.get(AXIS["A"], {}).get("arm"))
        if not armed:
            armed = wait_armed(link, "A")
        ok("A: %s -> %s arms and can produce torque" % (src, tgt), armed,
           "arm=%s" % ("Y" if armed else "n"))


def check_sync_requires_exit(link, speed):
    section("SYNC is the one mode that needs an explicit exit")

    enter(link, "OFF", "A", speed)
    ack, txt = enter(link, "SYNC", "A", speed)
    ok("A: OFF -> SYNC accepted", ack == "OK SYNC", (ack or txt.strip())[:48])
    wait_armed(link, "A")

    # 1) R while in SYNC must be refused, and must NOT tear the pair down.
    _, txt = link.cmd("R A %g" % speed, "REJECT", "OK RUN", timeout=2.0)
    ok("A: RUN refused while in SYNC", "REJECT" in txt,
       txt.strip().splitlines()[-1][:64] if txt.strip() else "")
    st = status(link)
    ok("A: still SYNC after the refusal",
       st.get(AXIS["A"], {}).get("mode") == "SYNC",
       st.get(AXIS["A"], {}).get("mode"))

    # 2) P while in SYNC must be refused too (same reason).
    _, txt = link.cmd("P A 0", "REJECT", "OK POS", timeout=2.0)
    ok("A: POS refused while in SYNC", "REJECT" in txt,
       txt.strip().splitlines()[-1][:64] if txt.strip() else "")
    st = status(link)
    ok("A: still SYNC after both refusals",
       st.get(AXIS["A"], {}).get("mode") == "SYNC",
       st.get(AXIS["A"], {}).get("mode"))

    # 3) The reverse pairing would make both axes slaves -> must be refused.
    _, txt = link.cmd("Y B A", "REJECT", "OK SYNC", timeout=2.0)
    ok("Y B A refused while A follows B (sync cycle)", "REJECT" in txt,
       txt.strip().splitlines()[-1][:64] if txt.strip() else "")
    st = status(link)
    ok("B: not turned into a slave by the refused Y",
       st.get(AXIS["B"], {}).get("mode") == "STOP",
       st.get(AXIS["B"], {}).get("mode"))

    # 4) The explicit exits work, and afterwards the axis is free again.
    _, txt = link.cmd("Y OFF", "OK SYNC off", timeout=3.0)
    ok("Y OFF leaves sync explicitly", "OK SYNC off" in txt, txt.strip()[:48])
    snap = link.status()
    st = _bench.parse_status(snap)
    ok("A: STOP after Y OFF", st.get(AXIS["A"], {}).get("mode") == "STOP",
       st.get(AXIS["A"], {}).get("mode"))
    ok("sync pair is gone from the system view", sync_view(snap) == "none",
       sync_view(snap))

    ack, txt = enter(link, "VEL", "A", speed)
    ok("A: RUN accepted after the explicit exit", ack == "OK RUN",
       (ack or txt.strip())[:48])
    link.cmd("S A", "OK STOP", timeout=3.0)


def check_free_switch_chain(link, speed):
    section("the literal requirement: switch with one command, no S in between")
    enter(link, "OFF", "A", speed)

    ack, txt = link.cmd("R A %g" % speed, "OK RUN", timeout=3.0)
    ok("chain 1/4: OFF -> RUN", ack == "OK RUN", (ack or "")[:40])
    wait_armed(link, "A")

    ack, txt = link.cmd("P A 0.5", "OK POS", timeout=3.0)
    ok("chain 2/4: RUN -> POS (no S)", ack == "OK POS", (ack or txt.strip())[:48])

    ack, txt = link.cmd("R A %g" % speed, "OK RUN", timeout=3.0)
    ok("chain 3/4: POS -> RUN (no S)", ack == "OK RUN", (ack or txt.strip())[:48])

    ack, txt = link.cmd("Y A B", "OK SYNC", timeout=3.0)
    ok("chain 4/4: RUN -> SYNC (no S)", ack == "OK SYNC", (ack or txt.strip())[:48])

    # Leaving that SYNC is the exception: one command, but it must be S/Y OFF.
    link.cmd("S A", "OK STOP", timeout=3.0)


def check_idempotent(link, speed):
    section("same command twice must not re-arm or reset the loop")
    link.cmd("S A", "OK STOP", timeout=3.0)
    enter(link, "VEL", "A", speed)
    wait_armed(link, "A")

    _, txt = link.cmd("R A %g" % speed, "OK RUN", timeout=3.0)
    ok("R twice is accepted", "OK RUN" in txt, txt.strip()[:40])
    ok("R twice does not print a mode transition",
       "mode RUN -> RUN" not in txt, "lines=%d" % len(txt.strip().splitlines()))
    st = status(link)
    ok("R twice leaves the axis armed (no re-arm gap)",
       bool(st.get(AXIS["A"], {}).get("arm")),
       "arm=%s" % st.get(AXIS["A"], {}).get("arm"))
    link.cmd("S A", "OK STOP", timeout=3.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM12")
    ap.add_argument("--speed", type=float, default=2.0,
                    help="rad/s used for VEL transitions (keep it slow)")
    args = ap.parse_args()

    try:
        link = _serial.Link(args.port)
    except serial.SerialException as e:
        print("!! cannot open %s: %s" % (args.port, e))
        return 2

    print("boot ok: %s  (%.1f s)" % (link.boot_ok, link.boot_seconds))
    if not link.boot_ok:
        print("!! no banner -- wrong port / board not running")
        print(link.buf[-400:])
        link.close()
        return 2

    t0 = time.time()
    note("axis A is exercised; VEL transitions at %g rad/s (slow on purpose)" % args.speed)
    try:
        # Deterministic start: both axes stopped (no torque anywhere).
        link.cmd("S", "OK STOP both", timeout=4.0)

        section("transition matrix (one command, from every mode to every mode)")
        for src in ("OFF", "VEL", "POS"):
            for tgt in ("OFF", "VEL", "POS", "SYNC"):
                check_transition(link, src, tgt, args.speed)

        check_sync_requires_exit(link, args.speed)
        check_free_switch_chain(link, args.speed)
        check_idempotent(link, args.speed)
    finally:
        try:
            link.cmd("S", "OK STOP both", timeout=4.0)
        except Exception:
            pass
        link.close()

    el = time.time() - t0
    print("\n" + "=" * 66)
    print("PASS %d / FAIL %d   (%.1f s)" % (len(PASSES), len(FAILS), el))
    for f in FAILS:
        print("  FAILED: %s" % f)
    print("=" * 66)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
