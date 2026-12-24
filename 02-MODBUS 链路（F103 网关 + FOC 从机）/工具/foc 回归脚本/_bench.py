# -*- coding: utf-8 -*-
"""Quantify the two reported symptoms on the real board.

Symptom 1: "R 设定大速度和小速度，加减速有实际秒" -> measure ramp time.
Symptom 2: "R<9 出现跳跃式前进，R 越小越明显"      -> measure low-speed smoothness.

Why these exact measurements
----------------------------
* Ramp time is measured on the FIRMWARE clock, not ours: ax_ramp() integrates
  real Ts, so the duration does not depend on how fast the host polls. Polling
  G every 150 ms is therefore honest at ~+-0.15 s on a multi-second ramp.

* "Jumping" is a TIME-DOMAIN phenomenon. A single status snapshot lands either
  before or after the jump and says nothing. Two firmware-side views are used
  instead, both samplerate-correct:
    - the 'D' capture ring (64 samples on the 1 kHz encoder tick = 64 ms),
      reporting Uq peak-to-peak: a P-only voltage loop fighting encoder
      quantisation produces a square-ish Uq (pp large), a healthy loop does not.
    - slow G polling of pos: at 1 rad/s the rotor covers 42 encoder codes per
      64 ms, so a multi-second pos trace shows whether motion is uniform or
      arrives in bursts.

Safety: only axis A is driven, and every run ends with an explicit 'S A'.
"""
import argparse
import re
import sys
import time

import _serial


AX = 0  # only drive axis A


def parse_status(txt):
    """Pull every A0/A1 status line out of a transcript."""
    out = {}
    for ln in txt.splitlines():
        ln = ln.rstrip("\r")
        m = re.match(r"^A([01])\s+(\S+)\s+arm=(\S)", ln)
        if not m:
            continue
        rec = {"mode": m.group(2), "arm": m.group(3) == "Y"}
        for key in ("pos", "tgt", "err", "w", "wraw", "uq"):
            mm = re.search(r"\b%s=\s*(-?[\d.]+)" % key, ln)
            if mm:
                rec[key] = float(mm.group(1))
        mm = re.search(r"\bloop=(\d+)", txt)
        out[int(m.group(1))] = rec
    return out


def get_status(link, timeout=1.5):
    return parse_status(link.status(timeout))


def wait_armed(link, axis=AX, timeout=15.0):
    """Time from now until the axis reports armed (marker or arm=Y)."""
    t0 = time.time()
    marker = "[A%d] %s" % (axis, link.MARK_ARMED)
    link.clear()
    while time.time() - t0 < timeout:
        st = get_status(link, 0.5)
        if axis in st and st[axis].get("arm"):
            return time.time() - t0
        if marker in link.buf:
            return time.time() - t0
    return None


def trace_w(link, seconds, period=0.15):
    """Sample w over `seconds`. Returns [(t, w, pos)]."""
    rows = []
    t0 = time.time()
    while time.time() - t0 < seconds:
        st = get_status(link, 0.35)
        if AX in st:
            rows.append((time.time() - t0, st[AX].get("w", 0.0),
                         st[AX].get("pos", 0.0)))
        time.sleep(max(0.0, period - 0.05))
    return rows


def time_to_reach(rows, target, tol=0.08):
    """First time |w - target| <= tol*|target| (or None)."""
    band = abs(target) * tol
    for t, w, _ in rows:
        if abs(w - target) <= band:
            return t
    return None


def set_speed(link, v):
    link.clear()
    link.send("R A %g" % v)
    time.sleep(0.35)


def drive_profile(link, name):
    """R 0 -> 9 -> 1 -> 9 -> 1, reporting both symptoms."""
    res = {}

    # ---- 1. first R from STOP: how long until it is even allowed to produce torque
    link.clear()
    t_cmd = time.time()
    link.send("R A 9")
    t_arm = wait_armed(link, AX, 20.0)
    res["first_arm_s"] = t_arm
    print("  [%s] cmd->armed               : %s s" % (name, fmt(t_arm)))

    rows = trace_w(link, 8.0)
    t9 = time_to_reach(rows, 9.0)
    wmax = max((w for _, w, _ in rows), default=0.0)
    res["t_to_9"] = t9
    res["wmax_after_9"] = wmax
    print("  [%s] armed->9 rad/s           : %s s   (wmax %.2f)"
          % (name, fmt(t9), wmax))

    # ---- 2. 9 -> 1 : decel time, and smoothness at low speed
    link.clear()
    link.send("R A 1")
    rows = trace_w(link, 8.0)
    t1 = time_to_reach(rows, 1.0)
    res["t_9_to_1"] = t1
    print("  [%s] 9 -> 1 rad/s             : %s s" % (name, fmt(t1)))

    # ---- 3. low-speed smoothness via the firmware's own 1 kHz capture
    time.sleep(1.5)                      # let it settle at 1 rad/s
    w_rows = trace_w(link, 2.0)
    ws = [w for _, w, _ in w_rows]
    res["w1_mean"] = sum(ws) / len(ws) if ws else 0.0
    res["w1_pp"] = (max(ws) - min(ws)) if ws else 0.0
    print("  [%s] hold @1 rad/s: w mean %.2f pp %.2f"
          % (name, res["w1_mean"], res["w1_pp"]))

    link.clear()
    link.send("D A")
    d = wait_dump(link)
    res.update(d)
    print("  [%s] D capture: %s" % (name, summarize(d)))

    # ---- 4. STOP -> RUN again: re-arm latency (the 3 s realignment question)
    link.clear()
    link.send("S A")
    time.sleep(0.6)
    link.clear()
    link.send("R A 9")
    t_rearm = wait_armed(link, AX, 20.0)
    res["rearm_s"] = t_rearm
    print("  [%s] STOP->RUN cmd->armed     : %s s  <== symptom 1 part 2"
          % (name, fmt(t_rearm)))

    link.clear()
    link.send("S A")
    time.sleep(0.5)
    return res


def wait_dump(link, timeout=6.0):
    """Wait for the automatic 'D' dump, parse the summary + samples."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if "[A0 dbg] n=" in link.buf:
            link._drain(0.35)
            break
        link._pump(0.05)
    return parse_dump(link.buf)


def parse_dump(txt):
    d = {}
    m = re.search(r"\[A0 dbg\] n=(\d+)\s+w pp=([\d.]+) \((-?[\d.]+)\.\.(-?[\d.]+)\)"
                  r"\s+pos span=([\d.]+)\s+uq pp=([\d.]+) \((-?[\d.]+)\.\.(-?[\d.]+)\)",
                  txt)
    if not m:
        return d
    d["dbg_n"] = int(m.group(1))
    d["dbg_w_pp"] = float(m.group(2))
    d["dbg_pos_span"] = float(m.group(5))
    d["dbg_uq_pp"] = float(m.group(6))
    d["dbg_uq_lo"] = float(m.group(7))
    d["dbg_uq_hi"] = float(m.group(8))

    # pos samples: measure how many distinct code plateaus and the largest step
    poss, uqs = [], []
    for ln in txt.splitlines():
        mm = re.match(r"^(\d+):(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)", ln.rstrip("\r"))
        if mm:
            poss.append(float(mm.group(3)))
            uqs.append(float(mm.group(4)))
    if poss:
        steps = [poss[i + 1] - poss[i] for i in range(len(poss) - 1)]
        d["dbg_pos_moved"] = poss[-1] - poss[0]
        # encoder code size in rad; a healthy trace steps by 0 or ~1 code
        d["dbg_max_step_codes"] = round(max(abs(s) for s in steps) / 0.001534, 2)
        d["dbg_zero_frac"] = round(
            sum(1 for s in steps if abs(s) < 1e-6) / float(len(steps)), 2)
    return d


def summarize(d):
    if not d:
        return "no capture"
    return ("uq pp=%.2f (%.2f..%.2f)  w pp=%.2f  pos span=%.4f  "
            "moved=%.4f  max step=%.1f codes  stalled=%d%%"
            % (d.get("dbg_uq_pp", 0), d.get("dbg_uq_lo", 0), d.get("dbg_uq_hi", 0),
               d.get("dbg_w_pp", 0), d.get("dbg_pos_span", 0),
               d.get("dbg_pos_moved", 0), d.get("dbg_max_step_codes", 0),
               int(100 * d.get("dbg_zero_frac", 0))))


def fmt(x):
    return "n/a" if x is None else "%.2f" % x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--name", default="run")
    ap.add_argument("--boot-wait", type=float, default=3.0)
    args = ap.parse_args()

    link = _serial.Link(args.port)
    try:
        if not link.boot_ok:
            print("BOARD DID NOT BOOT")
            return 2
        time.sleep(args.boot_wait)

        st = get_status(link)
        for a in (0, 1):
            if a in st:
                print("axis A%d: mode=%s arm=%s pos=%.3f ok-live=%s"
                      % (a, st[a]["mode"], st[a]["arm"],
                         st[a].get("pos", 0), "y"))

        res = drive_profile(link, args.name)
        print("\n==== %s ====" % args.name)
        for k in ("first_arm_s", "t_to_9", "t_9_to_1", "w1_mean", "w1_pp",
                  "dbg_uq_pp", "dbg_max_step_codes", "rearm_s"):
            if k in res:
                print("  %-22s %s" % (k, res[k]))
        return 0
    finally:
        try:
            link.send("S A")
            link.send("S B")
            time.sleep(0.2)
        except Exception:
            pass
        link.close()


if __name__ == "__main__":
    sys.exit(main())
