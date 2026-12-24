# -*- coding: utf-8 -*-
"""measure_bench.py —— 双电机 FOC 从机一次性实测台架（速度 / 互相同步跟随 / 定位 / 链路）

这一份脚本只做「测量」，不做 PASS/FAIL 判据，也不改任何固件参数（只在开始时把
S / Y OFF 收干净）。产物：一份 JSON 摘要 + 一份压缩的 1 kHz 原始环，供报告引用。

测什么
------
1. 不同转速（速度环 R）
   轴 A / 轴 B 各扫一组转速（含负向）。每个转速记录：
     - 位置差分真值 v_true（1 kHz 环的 pos 列，0.319 s 窗口）
     - 固件速度估计 w 的均值 / 峰峰值
     - 50 ms 窗速度 p95-p05、变异系数、低速"顿"比例
     - uq / iq 输出、控制环 loop Hz / Ts_max
2. 互相同步跟随（SYNC，两个方向都测：B 跟 A、A 跟 B）
   主机在速度环里匀速转，从机跟随主机位置。每个速度记录：
     - 从机 err（位置误差）的均值 / |err| p95 / 最大 / 峰峰值
     - |Δerr| 每毫秒（码/ms）95 分位、单环 lurch 拍数
     - 主/从位置差分真值、从机 uq / iq
   最后停主机，测从机静止保持：pos 峰峰、err 峰峰、uq 峰峰。
3. 定位（POS，P A/B <rad>）
   轴 A / 轴 B，多档距离、正反两向、重复多次：
     - 固件 1 kHz 环里的 w 峰值、3 ms 窗加速度峰值、过冲、入带时间
     - 主机侧从发命令到 `[A0] pos reached` 的到位时间、到位率
     - 到位后 `G` 的最终位置误差、ARRIVED 标志
4. 其它（控制环频率、链路计数、固件版本 / 当前参数）

为什么用 1 kHz 环而不是 G 轮询
-----------------------------
`G` 一帧约 0.06 s，采样频率 ~16 Hz，对"起步加速度 / 低速纹波 / 同步误差抖动"
这类毫秒级现象会混叠。`D` 环在编码器节拍（1 kHz）上记录 320 拍，硬、可复现。
`G` 只用来取主机侧到位时间和最终位置。

用法（必须 32 位解释器：ControlCAN/CH340 工具链那份 _py32 带 pyserial）
    ..\\_py32\\python.exe measure_bench.py COM13
    ..\\_py32\\python.exe measure_bench.py COM13 --quick      # 快速冒烟
    ..\\_py32\\python.exe measure_bench.py COM13 --out ..\\..\\说明\\测量数据
"""
import argparse
import gzip
import json
import math
import os
import re
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _serial      # noqa: E402

CODE = 2.0 * math.pi / 4096.0        # AS5600 一个码 = 1.534e-3 rad

STATUS_AXIS_RE = re.compile(r"^(A([01]))\s+(\S+)\s+arm=([Yn])\s+(.*)$")
KV_RE = re.compile(r"([A-Za-z_]+)=\s*([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)")
ROW_RE = re.compile(
    r"(\d+):(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)")
LOOP_RE = re.compile(r"loop=(\d+)\s+Hz\s+Ts_max=(\d+)\s+us")
SYNC_RE = re.compile(r"sync:\s*(\S+)")


def pct(vals, q):
    """Linear-interpolated percentile. vals need not be sorted."""
    if not vals:
        return 0.0
    s = sorted(vals)
    if len(s) == 1:
        return s[0]
    x = q * (len(s) - 1)
    lo = int(math.floor(x))
    hi = min(len(s) - 1, lo + 1)
    return s[lo] + (s[hi] - s[lo]) * (x - lo)


def rnd(x, n=4):
    return None if x is None else round(float(x), n)


# ==========================================================================
#  状态 / 环 解析
# ==========================================================================
def parse_status(txt):
    st = {"_axes": {}, "_sync": "none", "_loop": None, "_tsmax": None, "_text": txt}
    for ln in txt.splitlines():
        ln = ln.rstrip("\r")
        m = SYNC_RE.search(ln)
        if m:
            st["_sync"] = m.group(1)
        m = LOOP_RE.search(ln)
        if m:
            st["_loop"] = int(m.group(1))
            st["_tsmax"] = int(m.group(2))
        m = STATUS_AXIS_RE.match(ln)
        if not m:
            continue
        d = {"mode": m.group(3), "arm": m.group(4) == "Y",
             "arrived": "ARRIVED" in ln, "_line": ln}
        for k, v in KV_RE.findall(m.group(5)):
            d[k] = float(v)
        st["_axes"][m.group(2)] = d
    return st


def axd(st, i):
    return st["_axes"].get(str(i), {})


def get_status(link, timeout=1.8):
    last = ""
    for _ in range(3):
        last = link.status(timeout)
        st = parse_status(last)
        if "0" in st["_axes"] and "1" in st["_axes"]:
            return st
        time.sleep(0.05)
    raise RuntimeError("get_status: incomplete status: %r" % last[-160:])


def cmd_ok(link, line, needles=("OK",), timeout=4.0):
    nd, txt = link.cmd(line, *(list(needles) + ["REJECT"]), timeout=timeout)
    if nd is None or nd == "REJECT":
        raise RuntimeError("cmd %r failed (nd=%r): %s"
                           % (line, nd, txt.strip().splitlines()[-1:]))
    return txt


def arm_axis(link, axis, timeout=15.0):
    ok, el, ab = link.arm(axis, timeout=timeout)
    if not ok:
        raise RuntimeError("arm A%d failed after %.1f s (aborts=%d)"
                           % (axis, el, ab))
    return el, ab


def wait_marker(link, marker, timeout=5.0):
    """在 link.buf 里等一个固件 marker（不清 buf）。返回 (found, elapsed)。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if marker in link.buf:
            return True, time.time() - t0
        link._pump(0.008)
    return (marker in link.buf), time.time() - t0


def parse_rows(txt):
    """★ 行必须用 finditer 而不是锚定行首：D 环吐数据期间，`[A0] pos reached`
    这种状态行会被挤进同一 TX 环；实测它的结尾 "\\r\\n" 会被截掉，于是下一行变成
    `[A0] pos reached ... locked104:3.099,0.3206,...` —— 104 号样本被粘在
    文本后面。锚定 ^ 的解析会把这行整条丢掉（固定缺 1/320），进而误判"环没收齐"。
    finditer 在行内任意位置找 6 列样本，粘行也能取回。"""
    got = {}
    for ln in txt.splitlines():
        for m in ROW_RE.finditer(ln):
            got[int(m.group(1))] = tuple(float(m.group(k)) for k in range(2, 8))
    return got


def capture_ring(link, axis, timeout=6.0):
    """D <axis>: 320 拍 × 6 列 (w, pos, uq, err, id, iq)，收齐才返回。"""
    nm = "A" if axis == 0 else "B"
    link.clear()
    link.send("D %s" % nm)
    t0 = time.time()
    n = None
    got = {}
    while time.time() - t0 < timeout:
        link._pump(0.01)
        txt = link.buf
        if n is None:
            m = re.search(r"\[A%d dbg\] n=(\d+)" % axis, txt)
            if m:
                n = int(m.group(1))
        got = parse_rows(txt)
        if n is not None and len(got) >= n:
            break
    if n is None:
        raise RuntimeError("D A%d: no header (rows=%d)" % (axis, len(got)))
    missing = [i for i in range(n) if i not in got]
    if missing:
        # 再给 0.4 s 补漏（串口偶发少一行时不要整轮作废，但记录下来）
        t1 = time.time()
        while time.time() - t1 < 0.4 and missing:
            link._pump(0.02)
            got = parse_rows(link.buf)
            missing = [i for i in range(n) if i not in got]
    if missing:
        raise RuntimeError("D A%d: ring incomplete %d/%d (missing first=%s)"
                           % (axis, len(got), n, missing[:4]))
    link._drain(0.06)
    return [got[i] for i in range(n)]


def ring_cols(ring):
    w = [r[0] for r in ring]
    pos = [r[1] for r in ring]
    uq = [r[2] for r in ring]
    err = [r[3] for r in ring]
    iq = [r[5] for r in ring]
    return w, pos, uq, err, iq


# ==========================================================================
#  指标计算
# ==========================================================================
def win_speeds(pos, k):
    return [(pos[i + k] - pos[i]) / (k * 0.001) for i in range(len(pos) - k)]


def analyse_ring_speed(ring, target, ax_id, st0, st1, st_after, dt):
    w, pos, uq, err, iq = ring_cols(ring)
    n = len(ring)
    dur = (n - 1) * 0.001
    v_true = (pos[-1] - pos[0]) / dur
    v8 = win_speeds(pos, 8)
    v50 = win_speeds(pos, 50)
    sgn = 1.0 if target >= 0 else -1.0
    stall50 = (sum(1 for x in v50 if sgn * x < 0.4 * abs(target)) / float(len(v50))
               if v50 else 0.0)
    a0, a1 = axd(st0, ax_id), axd(st1, ax_id)
    v_host = ((a1.get("pos", 0.0) - a0.get("pos", 0.0)) / dt) if dt > 0 else 0.0
    return {
        "target": target,
        "dur_s": dur,
        "v_true": v_true,
        "v_host": v_host,
        "err_pct_host": 100.0 * (v_host - target) / target if target else 0.0,
        "err_pct_ring": 100.0 * (v_true - target) / target if target else 0.0,
        "w_mean": statistics.fmean(w),
        "w_pp": max(w) - min(w),
        "w_sd": statistics.pstdev(w),
        "v8_p05": pct(v8, 0.05), "v8_p95": pct(v8, 0.95),
        "v8_pp": pct(v8, 0.95) - pct(v8, 0.05),
        "v50_p05": pct(v50, 0.05), "v50_p95": pct(v50, 0.95),
        "v50_pp": pct(v50, 0.95) - pct(v50, 0.05),
        "v50_cv_pct": 100.0 * (statistics.pstdev(v50) / abs(v_true)) if v_true else 0.0,
        "stall50_pct": 100.0 * stall50,
        "uq_mean": statistics.fmean(uq),
        "uq_pp": max(uq) - min(uq),
        "uq_min": min(uq), "uq_max": max(uq),
        "iq_mean_abs": statistics.fmean(abs(x) for x in iq),
        "iq_pp": max(iq) - min(iq),
        "pos_span": pos[-1] - pos[0],
        "loop_hz": st_after.get("_loop"), "ts_max_us": st_after.get("_tsmax"),
        "mode": axd(st_after, ax_id).get("mode"),
        "arm": axd(st_after, ax_id).get("arm"),
        "live": axd(st_after, ax_id).get("live"),
        "age_ms": axd(st_after, ax_id).get("age"),
        "bad": axd(st_after, ax_id).get("bad"),
    }


def analyse_ring_sync(ring, target, slave, master, st0, st1, st_after, dt):
    w, pos, uq, err, iq = ring_cols(ring)
    n = len(ring)
    dur = (n - 1) * 0.001
    v_slave = (pos[-1] - pos[0]) / dur
    a0s, a1s = axd(st0, slave), axd(st1, slave)
    a0m, a1m = axd(st0, master), axd(st1, master)
    v_s = ((a1s.get("pos", 0.0) - a0s.get("pos", 0.0)) / dt) if dt > 0 else 0.0
    v_m = ((a1m.get("pos", 0.0) - a0m.get("pos", 0.0)) / dt) if dt > 0 else 0.0
    ae = sorted(abs(x) for x in err)
    de = [(err[i + 1] - err[i]) / CODE for i in range(n - 1)]
    ade = sorted(abs(x) for x in de)
    lurch = sum(1 for x in de if abs(x) >= 3.0)
    return {
        "target": target,
        "dur_s": dur,
        "v_master_host": v_m,
        "v_slave_host": v_s,
        "v_slave_ring": v_slave,
        "speed_err_pct": (100.0 * (v_slave - target) / target) if target else 0.0,
        "err_mean": statistics.fmean(err),
        "err_abs_mean": statistics.fmean(ae),
        "err_p95": pct(ae, 0.95),
        "err_max": max(ae) if ae else 0.0,
        "err_pp": max(err) - min(err),
        "err_rate_p95_codes": pct(ade, 0.95),
        "lurch_per_ring": lurch,
        "uq_mean_abs": statistics.fmean(abs(x) for x in uq),
        "uq_min": min(uq), "uq_max": max(uq),
        "uq_pp": max(uq) - min(uq),
        "iq_mean_abs": statistics.fmean(abs(x) for x in iq),
        "iq_max_abs": max(abs(x) for x in iq),
        "w_pp": max(w) - min(w),
        "loop_hz": st_after.get("_loop"), "ts_max_us": st_after.get("_tsmax"),
        "slave_mode": axd(st_after, slave).get("mode"),
        "slave_arm": axd(st_after, slave).get("arm"),
        "sync": st_after.get("_sync"),
    }


def analyse_ring_sync_rest(ring, slave, st):
    w, pos, uq, err, iq = ring_cols(ring)
    ae = [abs(x) for x in err]
    a = axd(st, slave)
    return {
        "pos_pp": max(pos) - min(pos),
        "err_mean": statistics.fmean(err),
        "err_abs_mean": statistics.fmean(ae),
        "err_p95": pct(ae, 0.95),
        "err_max": max(ae) if ae else 0.0,
        "err_pp": max(err) - min(err),
        "uq_absmax": max(abs(x) for x in uq),
        "uq_pp": max(uq) - min(uq),
        "iq_absmax": max(abs(x) for x in iq),
        "w_absmax": max(abs(x) for x in w),
        "status_err": a.get("err"),
        "status_uq": a.get("uq"),
        "status_w": a.get("w"),
        "loop_hz": st.get("_loop"), "ts_max_us": st.get("_tsmax"),
    }


def analyse_ring_pos(ring, tgt):
    """定位过程的 1 kHz 环指标（不含到位后的自由滑行/齿槽回弹）。"""
    w, pos, uq, err, iq = ring_cols(ring)
    n = len(ring)
    start = pos[0]
    sgn = 1.0 if (tgt - start) >= 0.0 else -1.0
    # 起步时刻：第一次明显离开起点
    i0 = 0
    for i in range(1, n):
        if abs(pos[i] - start) > 0.004 or abs(w[i]) > 0.15:
            i0 = i
            break
    wpk = max(abs(x) for x in w)
    # 控制有效段：arrived 后 uq_cmd 被固件置 0（此后转子只受齿槽/摩擦，位置回弹不算控制过冲）
    arr_idx = None
    for i in range(n):
        if all(abs(u) < 1e-6 for u in uq[i:]):
            arr_idx = i
            break
    ctrl_end = arr_idx if arr_idx is not None else n
    wc = w[:ctrl_end]
    posc = pos[:ctrl_end]
    uqc = uq[:ctrl_end]
    wpk_c = max(abs(x) for x in wc) if wc else 0.0
    v8 = win_speeds(pos, 8)
    vpk8 = max(abs(x) for x in v8) if v8 else 0.0
    acc3 = 0.0
    for i in range(max(0, ctrl_end - 3)):
        a = abs(w[i + 3] - w[i]) / 0.003
        if a > acc3:
            acc3 = a
    ovs = max(0.0, max(sgn * (p - tgt) for p in posc)) if posc else 0.0
    idx05 = [i for i, p in enumerate(posc) if abs(p - tgt) > 0.05]
    idx03 = [i for i, p in enumerate(posc) if abs(p - tgt) > 0.03]
    # 运动段：起步 -> 首次进入到位带 |err|<=0.03（之后还要连续 200 拍才判到位）
    i_enter = next((i for i, p in enumerate(posc) if abs(p - tgt) <= 0.03), None)
    t_motion = ((i_enter - i0) * 0.001) if (i_enter is not None and i_enter >= i0) else None
    # 环是否完整覆盖控制动作：到位（uq 全零后缀）或 320ms 末已停在目标附近。
    # 注意不能只看 |pos[-1]-target|：到位撤压后转子可能被齿槽/负载带走。
    # 末拍仍在距目标 >0.06 rad 处 = 320 ms 窗没装下运动段（3 rad 典型：尾速 3~8 rad/s）。
    # 0.5~1 rad 在保持段有 ~0.5-1.3 rad/s 的残余摆动但位置已到，不能按速度误判截断。
    motion_in_ring = (arr_idx is not None) or (abs(pos[-1] - tgt) <= 0.06)
    truncated = not motion_in_ring
    return {
        "target": tgt,
        "start": start,
        "dist": tgt - start,
        "i_start": i0,
        "t_start_ms": i0,
        "w_pk": wpk,
        "w_pk_ctrl": wpk_c,
        "v_pk8": vpk8,
        "acc3": acc3,
        "cruise_pct": (100.0 * sum(1 for x in wc if abs(x) > 0.85 * wpk_c) / len(wc)) if (wc and wpk_c > 0.05) else 0.0,
        "overshoot": ovs,
        "t_enter_03": t_motion,
        "t_lock_05": (idx05[-1] + 1) * 0.001 if idx05 else 0.0,
        "t_settle_03": (idx03[-1] + 1) * 0.001 if idx03 else 0.0,
        "arr_idx_ring": arr_idx,
        "arrived_in_ring": arr_idx is not None,
        "truncated": truncated,
        "ring_end_err": abs(pos[-1] - tgt),
        "tail_w": abs(w[-1]),
        "uq_peak": max(abs(x) for x in uqc) if uqc else 0.0,
        "iq_absmax": max(abs(x) for x in iq),
    }


# ==========================================================================
#  业务：速度扫
# ==========================================================================
def part_speed(link, speeds, settle, base_s, raw, key_prefix, axes=(0, 1)):
    out = {"A": [], "B": []}
    res_by_ax = {}
    for ai, ax in enumerate(axes):
        letter = "A" if ax == 0 else "B"
        if ai == 0:
            cmd_ok(link, "S", ("OK STOP",))
            time.sleep(0.4)
            cmd_ok(link, "R %s %g" % (letter, speeds[0]), ("OK RUN",))
        else:
            # 保留上一轴在 1 rad/s 转着：既测双轴闭环 loop，又不浪费一次对齐
            cmd_ok(link, "R A 1", ("OK RUN",))
            cmd_ok(link, "R %s %g" % (letter, speeds[0]), ("OK RUN",))
        el, ab = arm_axis(link, ax, timeout=15.0)
        print("  [speed] A%d armed in %.2f s (aborts=%d)" % (ax, el, ab))
        rows = []
        for i, v in enumerate(speeds):
            if i > 0:
                cmd_ok(link, "R %s %g" % (letter, v), ("OK RUN",))
            time.sleep(settle)
            st0 = get_status(link)
            t0 = time.time()
            time.sleep(base_s)
            st1 = get_status(link)
            t1 = time.time()
            dt = t1 - t0
            ring = capture_ring(link, ax)
            st2 = get_status(link)
            m = analyse_ring_speed(ring, v, ax, st0, st1, st2, dt)
            m["speed_settle_s"] = settle
            m["baseline_s"] = base_s
            rows.append(m)
            raw["%s_A%d_%+g" % (key_prefix, ax, v)] = ring
            print("  [speed] A%d tgt=%+5.2f  v_ring=%+7.3f  v_mean=%+7.3f  "
                  "w_pp=%.2f  v50_pp=%.3f cc=%.1f%%  uq=%.2f..%.2f V  loop=%s"
                  % (ax, v, m["v_true"], m["v_host"], m["w_pp"], m["v50_pp"],
                     m["v50_cv_pct"], m["uq_min"], m["uq_max"], m["loop_hz"]))
        res_by_ax["A%d" % ax] = rows
    out = res_by_ax
    return out


# ==========================================================================
#  业务：同步跟随
# ==========================================================================
def part_sync(link, speeds, settle, base_s, raw):
    out = {}
    # 两个方向：B<-A（A 当主机）与 A<-B（B 当主机）
    for tag, slave, master in (("B_follows_A", 1, 0), ("A_follows_B", 0, 1)):
        sl = "A" if slave == 0 else "B"
        ml = "A" if master == 0 else "B"
        cmd_ok(link, "S", ("OK STOP",))
        time.sleep(0.4)
        # 先把主机转起来并结束对齐，再挂从机（避免从机把主机的对齐动作跟进去）
        cmd_ok(link, "R %s %g" % (ml, speeds[0]), ("OK RUN",))
        el, ab = arm_axis(link, master, timeout=15.0)
        print("  [sync %s] master %s armed %.2f s" % (tag, ml, el))
        time.sleep(0.8)
        cmd_ok(link, "Y %s %s" % (sl, ml), ("OK SYNC",))
        el, ab = arm_axis(link, slave, timeout=15.0)
        print("  [sync %s] slave %s armed %.2f s (aborts=%d)" % (tag, sl, el, ab))
        time.sleep(0.8)
        rows = []
        for i, v in enumerate(speeds):
            if i > 0:
                cmd_ok(link, "R %s %g" % (ml, v), ("OK RUN",))
            time.sleep(settle)
            st0 = get_status(link)
            t0 = time.time()
            time.sleep(base_s)
            st1 = get_status(link)
            t1 = time.time()
            dt = t1 - t0
            ring = capture_ring(link, slave)
            st2 = get_status(link)
            m = analyse_ring_sync(ring, v, slave, master, st0, st1, st2, dt)
            m["settle_s"] = settle
            rows.append(m)
            raw["sync_%s_%+g" % (tag, v)] = ring
            print("  [sync %s] v=%+4.1f  vM=%.3f vS=%.3f  err=%+.3f "
                  "(|p95| %.3f max %.3f pp %.3f)  d95=%.1fcode/ms lurch=%d  uq=%.2f..%.2f"
                  % (tag, v, m["v_master_host"], m["v_slave_host"], m["err_mean"],
                     m["err_p95"], m["err_max"], m["err_pp"],
                     m["err_rate_p95_codes"], m["lurch_per_ring"],
                     m["uq_min"], m["uq_max"]))
        # 停主机，测从机静止保持（主机 STOP 仍被 1 kHz 跟踪）
        cmd_ok(link, "S %s" % ml, ("OK STOP",))
        time.sleep(2.5)
        st_r0 = get_status(link)
        ring_rest = capture_ring(link, slave)
        st_r1 = get_status(link)
        rest = analyse_ring_sync_rest(ring_rest, slave, st_r1)
        rest["master_mode"] = axd(st_r1, master).get("mode")
        rest["slave_mode"] = axd(st_r1, slave).get("mode")
        rest["sync"] = st_r1.get("_sync")
        raw["sync_%s_rest" % tag] = ring_rest
        print("  [sync %s] REST  pos_pp=%.4f  err_pp=%.4f max=%.4f  uq_pp=%.3f "
              "iq_max=%.3f  (master=%s slave=%s sync=%s)"
              % (tag, rest["pos_pp"], rest["err_pp"], rest["err_max"],
                 rest["uq_pp"], rest["iq_absmax"], rest["master_mode"],
                 rest["slave_mode"], rest["sync"]))
        out[tag] = {"speeds": rows, "standstill": rest}
        # 清配对，继续下一个方向
        cmd_ok(link, "Y OFF", ("OK SYNC",))
        cmd_ok(link, "S", ("OK STOP",))
        time.sleep(0.6)
    return out


# ==========================================================================
#  业务：定位
# ==========================================================================
def goto_zero(link, ax, timeout=6.0):
    letter = "A" if ax == 0 else "B"
    marker = "[A%d] pos reached" % ax
    link.clear()
    link.send("P %s 0" % letter)
    found, _ = wait_marker(link, marker, timeout)
    if found:
        link._drain(0.06)
        return True
    # 兜底：G 轮询到连续两次 |pos|<0.05（与 _posstep.goto_zero 同一判据）
    good = 0
    t0 = time.time()
    while time.time() - t0 < timeout:
        st = get_status(link)
        p = axd(st, ax).get("pos", 99.0)
        good = good + 1 if abs(p) < 0.05 else 0
        if good >= 2:
            return True
    return False


def capture_move_ring(link, ax, tgt, timeout=6.0):
    """发 D -> 发 P -> 收整环。用于看起步/加速/过冲的 1 kHz 剖面。
    ★ 这里的到位时间不能信：D 自动吐出 320 行(≈14KB) 会把 `pos reached` 一行
      堵在发送缓冲里，主机看到的时间是"轮到它发"的时间（0.5 rad 会被拖到 0.7s）。
      准确的到位时间由 timed_move()（不带 D）单独测。"""
    letter = "A" if ax == 0 else "B"
    link.clear()
    link.send("D %s" % letter)
    time.sleep(0.006)
    link.send("P %s %g" % (letter, tgt))
    t0 = time.time()
    n = None
    got = {}
    while time.time() - t0 < timeout:
        link._pump(0.008)
        if n is None:
            m = re.search(r"\[A%d dbg\] n=(\d+)" % ax, link.buf)
            if m:
                n = int(m.group(1))
        got = parse_rows(link.buf)
        if n is not None and len(got) >= n:
            break
    if n is None:
        raise RuntimeError("pos: no D header (ax=%d tgt=%g)" % (ax, tgt))
    if len(got) < n:
        t1 = time.time()
        while time.time() - t1 < 0.4 and len(got) < n:
            link._pump(0.02)
            got = parse_rows(link.buf)
    missing = [i for i in range(n) if i not in got]
    if missing:
        raise RuntimeError("pos: ring incomplete %d/%d for target %g (missing %s)"
                           % (len(got), n, tgt, missing[:5]))
    link._drain(0.05)
    return [got[i] for i in range(n)]


def timed_move(link, ax, tgt, timeout=5.0):
    """不带 D 的定位：从发出 P 到 `pos reached` 的准确主机时间 + 到位瞬间误差。
    没有环吐数据堵路，marker 立即发出。"""
    letter = "A" if ax == 0 else "B"
    marker = "[A%d] pos reached" % ax
    link.clear()
    t0 = time.time()
    link.send("P %s %g" % (letter, tgt))
    while time.time() - t0 < timeout:
        link._pump(0.003)
        if marker in link.buf:
            el = time.time() - t0
            link._drain(0.04)
            mm = re.search(r"\[A%d\] pos reached \(err=([+-]?[\d.]+) rad\)" % ax,
                           link.buf)
            return el, (float(mm.group(1)) if mm else None)
    return None, None


def part_position(link, dists, reps_a, reps_b, raw):
    out = {}
    for ax, reps in ((0, reps_a), (1, reps_b)):
        letter = "A" if ax == 0 else "B"
        marker = "[A%d] pos reached" % ax
        cmd_ok(link, "S", ("OK STOP",))
        time.sleep(0.4)
        # P 0：切到位置模式并完成 3 s 对齐；此刻零点是脚下位置
        cmd_ok(link, "P %s 0" % letter, ("OK POS",))
        el, ab = arm_axis(link, ax, timeout=15.0)
        found, _ = wait_marker(link, marker, 4.0)
        print("  [pos] A%d armed in %.2f s (aborts=%d, zero marker=%s)"
              % (ax, el, ab, found))
        groups = []
        for d in dists:
            for sgn in (+1.0, -1.0):
                tgt = d * sgn
                sgn_s = "+" if sgn > 0 else "-"
                grp = {"dist": d, "sign": sgn, "target": tgt,
                       "profile": [], "timing": {}}
                # ---------- A. 1 kHz 剖面（带 D 环，重复 reps 次） ----------
                for rep in range(reps):
                    if not goto_zero(link, ax, timeout=6.0):
                        grp["profile"].append({"rep": rep,
                                               "error": "goto_zero failed"})
                        print("  [pos] A%d goto_zero failed tgt=%+g" % (ax, tgt))
                        continue
                    try:
                        ring = capture_move_ring(link, ax, tgt, timeout=6.0)
                    except Exception as e:
                        grp["profile"].append({"rep": rep, "error": str(e)})
                        print("  [pos] A%d capture failed tgt=%+g: %s"
                              % (ax, tgt, e))
                        continue
                    m = analyse_ring_pos(ring, tgt)
                    m["rep"] = rep
                    grp["profile"].append(m)
                    raw["pos_A%d_%s%g_r%d" % (ax, sgn_s, d, rep)] = {
                        "ring": ring,
                        "note": "t = ring index ms; P sent ~6ms after D",
                    }
                    print("  [pos] A%d d=%4.2f%s r%d  w_pk=%5.2f  acc3=%3.0f  "
                          "ovs=%.4f  t_enter=%s  arr_in_ring=%s  trunc=%s"
                          % (ax, d, sgn_s, rep, m["w_pk_ctrl"], m["acc3"],
                             m["overshoot"],
                             ("%.3f" % m["t_enter_03"]) if m["t_enter_03"] is not None else " n/a",
                             m["arrived_in_ring"], m["truncated"]))
                # ---------- B. 准确到位时间 + 释放后停靠（不带 D） ----------
                if not goto_zero(link, ax, timeout=6.0):
                    grp["timing"] = {"error": "goto_zero failed"}
                    print("  [pos] A%d goto_zero failed (timing) tgt=%+g" % (ax, tgt))
                else:
                    t_arr, m_err = timed_move(link, ax, tgt, timeout=5.0)
                    time.sleep(1.0)          # 等释放后齿槽/负载把它停住
                    st = get_status(link)
                    a = axd(st, ax)
                    final_pos = a.get("pos")
                    pos_at_arr = (tgt - m_err) if m_err is not None else None
                    tm = {
                        "t_arrive": t_arr,
                        "marker_err": m_err,
                        "pos_at_arrive": pos_at_arr,
                        "final_pos": final_pos,
                        "final_err": (final_pos - tgt) if final_pos is not None else None,
                        "detent_shift": (final_pos - pos_at_arr)
                                        if (final_pos is not None and pos_at_arr is not None) else None,
                        "arrived_flag": bool(a.get("arrived")),
                        "ok": bool(t_arr is not None),
                    }
                    grp["timing"] = tm
                    print("  [pos] A%d d=%4.2f%s timing  t_arr=%s  err_arr=%s  "
                          "final_err=%s  detent=%s  ok=%s"
                          % (ax, d, sgn_s,
                             ("%.3f" % t_arr) if t_arr is not None else " n/a",
                             ("%+.4f" % m_err) if m_err is not None else "  n/a",
                             ("%+.4f" % tm["final_err"]) if tm["final_err"] is not None else "  n/a",
                             ("%+.4f" % tm["detent_shift"]) if tm["detent_shift"] is not None else "  n/a",
                             tm["ok"]))
                    if t_arr is None:
                        # 兜底恢复：重新切一次 POS 0
                        try:
                            cmd_ok(link, "S", ("OK STOP",))
                            cmd_ok(link, "P %s 0" % letter, ("OK POS",))
                            arm_axis(link, ax, timeout=15.0)
                            wait_marker(link, marker, 4.0)
                        except Exception:
                            pass
                groups.append(grp)
        out["A%d" % ax] = groups
    return out


# ==========================================================================
#  业务：其它数据
# ==========================================================================
def part_misc(link):
    out = {}
    cmd_ok(link, "S", ("OK STOP",))
    time.sleep(0.6)
    st_idle = get_status(link)
    out["loop_idle"] = {"loop_hz": st_idle.get("_loop"),
                        "ts_max_us": st_idle.get("_tsmax"),
                        "sync": st_idle.get("_sync")}
    # Modbus 从机计数（Q）
    link.clear()
    link.send("Q")
    link._drain(0.5)
    out["modbus_q"] = link.buf.strip()
    # bl? 版本
    link.clear()
    link.send("bl?")
    link._drain(0.35)
    out["app_version"] = link.buf.strip()
    # 当前参数快照（T）
    link.clear()
    link.send("T")
    link._drain(1.0)
    out["tuning_T"] = link.buf.strip()
    # 控制环频率：双轴独立闭环（同步部分另有记录）
    cmd_ok(link, "R A 1", ("OK RUN",))
    arm_axis(link, 0, timeout=15.0)
    cmd_ok(link, "R B 1", ("OK RUN",))
    arm_axis(link, 1, timeout=15.0)
    time.sleep(1.2)
    st_ii = get_status(link)
    out["loop_dual_independent"] = {"loop_hz": st_ii.get("_loop"),
                                    "ts_max_us": st_ii.get("_tsmax")}
    cmd_ok(link, "S", ("OK STOP",))
    time.sleep(0.4)
    return out


# ==========================================================================
#  main
# ==========================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM13")
    ap.add_argument("--out", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "..", "说明", "测量数据"))
    ap.add_argument("--parts", default="speed,sync,pos,misc")
    ap.add_argument("--speeds", default="-3,-1,0.5,1,2,3,5")
    ap.add_argument("--sync-speeds", default="0.5,1,2,3,5")
    ap.add_argument("--dists", default="0.1,0.2,0.5,1,2,3")
    ap.add_argument("--reps-a", type=int, default=2)
    ap.add_argument("--reps-b", type=int, default=2)
    ap.add_argument("--settle", type=float, default=1.8)
    ap.add_argument("--sync-settle", type=float, default=2.2)
    ap.add_argument("--base", type=float, default=2.5)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--tag", default="")
    args = ap.parse_args()

    if args.quick:
        args.parts = "speed,sync,pos"
        args.speeds = "1"
        args.sync_speeds = "1"
        args.dists = "0.2"
        args.reps_a = 1
        args.reps_b = 1
        args.base = 0.5
        args.settle = 1.2
        args.sync_settle = 1.5

    speeds = [float(x) for x in args.speeds.split(",")]
    sync_speeds = [float(x) for x in args.sync_speeds.split(",")]
    dists = [float(x) for x in args.dists.split(",")]
    parts = [p.strip() for p in args.parts.split(",") if p.strip()]

    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)

    link = _serial.Link(args.port, boot_timeout=12.0)
    if not link.boot_ok:
        print("!! board did not boot on %s" % args.port)
        try:
            link.close()
        except Exception:
            pass
        return 2

    stamp = time.strftime("%Y%m%d_%H%M%S")
    result = {"meta": {
        "stamp": stamp, "port": args.port,
        "quick": args.quick,
        "speeds": speeds, "sync_speeds": sync_speeds, "dists": dists,
        "reps_a": args.reps_a, "reps_b": args.reps_b,
        "settle": args.settle, "sync_settle": args.sync_settle,
        "base": args.base,
        "firmware_banner": link.all_text.split("=== STM32F407")[-1][:200],
    }}
    raw = {}
    ok = False
    t_all = time.time()
    try:
        time.sleep(2.0)
        cmd_ok(link, "S", ("OK STOP",))
        time.sleep(0.4)
        print("== board up, run %s ==" % stamp)

        if "misc" in parts:
            print("-- misc --")
            try:
                result["misc"] = part_misc(link)
            except Exception as e:
                result["misc"] = {"error": str(e)}
                print("  [misc] error: %s" % e)
                cmd_ok(link, "S", ("OK STOP",))

        if "speed" in parts:
            print("-- speed sweep --")
            result["speed"] = part_speed(link, speeds, args.settle, args.base,
                                         raw, "run")
            cmd_ok(link, "S", ("OK STOP",))
            time.sleep(0.4)

        if "sync" in parts:
            print("-- sync follow --")
            result["sync"] = part_sync(link, sync_speeds, args.sync_settle,
                                       args.base, raw)
            cmd_ok(link, "S", ("OK STOP",))
            time.sleep(0.4)

        if "pos" in parts:
            print("-- position --")
            result["pos"] = part_position(link, dists, args.reps_a,
                                          args.reps_b, raw)
            cmd_ok(link, "S", ("OK STOP",))
        ok = True
    finally:
        try:
            link.send("S")
            link.send("Y OFF")
            link.send("S")
            time.sleep(0.4)
            link._drain(0.2)
        except Exception:
            pass
        try:
            link.close()
        except Exception:
            pass

    result["meta"]["elapsed_s"] = round(time.time() - t_all, 1)

    # ---------- 写文件 ----------
    suffix = ("_" + args.tag) if args.tag else ""
    json_path = os.path.join(out_dir, "measure_%s%s.json" % (stamp, suffix))
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    gz_path = os.path.join(out_dir, "rings_%s%s.json.gz" % (stamp, suffix))
    def _round_ring(ring):
        if isinstance(ring, dict):
            return {k: [[round(v, 4) for v in row] for row in ring["ring"]]
                    if k == "ring" else ring[k] for k in ring}
        return [[round(v, 4) for v in row] for row in ring]
    with gzip.open(gz_path, "wt", encoding="utf-8") as f:
        json.dump({k: _round_ring(v) for k, v in raw.items()}, f,
                  ensure_ascii=False, separators=(",", ":"))

    # ---------- 终端汇总 ----------
    print("\n================ SUMMARY ================")
    if "speed" in result:
        for axk, rows in result.get("speed", {}).items():
            print("speed %s:" % axk)
            for r in rows:
                print("  tgt=%+5.2f  v_mean=%+7.3f (%+5.1f%%)  v_ring=%+7.3f  "
                      "w_pp=%5.2f  v50_pp=%5.3f  uq=%5.2f..%5.2f  loop=%s"
                      % (r["target"], r["v_host"], r["err_pct_host"], r["v_true"],
                         r["w_pp"], r["v50_pp"], r["uq_min"], r["uq_max"],
                         r["loop_hz"]))
    if "sync" in result:
        for tag, blk in result.get("sync", {}).items():
            print("sync %s:" % tag)
            for r in blk["speeds"]:
                print("  v=%+4.1f  vM=%6.3f  vS=%6.3f  err_mean=%+6.3f  "
                      "err_p95=%.3f  err_max=%.3f  err_pp=%.3f  d95=%.1f lurch=%d"
                      % (r["target"], r["v_master_host"], r["v_slave_host"],
                         r["err_mean"], r["err_p95"], r["err_max"], r["err_pp"],
                         r["err_rate_p95_codes"], r["lurch_per_ring"]))
            x = blk["standstill"]
            print("  REST pos_pp=%.4f err_pp=%.4f err_max=%.4f uq_pp=%.3f iq_max=%.3f"
                  % (x["pos_pp"], x["err_pp"], x["err_max"], x["uq_pp"], x["iq_absmax"]))
    if "pos" in result:
        for axk, groups in result.get("pos", {}).items():
            print("pos %s: %d groups" % (axk, len(groups)))
            for g in groups:
                tm = g.get("timing", {})
                prof = [p for p in g.get("profile", []) if "error" not in p]
                print("  d=%4.2f%s  t_arr=%s err_arr=%s final_err=%s detent=%s "
                      "| profile n=%d w_pk~%.1f acc3~%.0f ovs~%.4f"
                      % (g["dist"], "+" if g["sign"] > 0 else "-",
                         ("%.3f" % tm["t_arrive"]) if tm.get("t_arrive") is not None else "n/a",
                         ("%+.4f" % tm["marker_err"]) if tm.get("marker_err") is not None else "n/a",
                         ("%+.4f" % tm["final_err"]) if tm.get("final_err") is not None else "n/a",
                         ("%+.4f" % tm["detent_shift"]) if tm.get("detent_shift") is not None else "n/a",
                         len(prof),
                         statistics.median([p["w_pk_ctrl"] for p in prof]) if prof else 0,
                         statistics.median([p["acc3"] for p in prof]) if prof else 0,
                         statistics.median([p["overshoot"] for p in prof]) if prof else 0))
    print("\nwritten: %s\n         %s" % (json_path, gz_path))
    print("elapsed %.1f s, ok=%s" % (result["meta"]["elapsed_s"], ok))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
