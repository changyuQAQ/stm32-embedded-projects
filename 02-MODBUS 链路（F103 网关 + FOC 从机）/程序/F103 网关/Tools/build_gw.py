# -*- coding: utf-8 -*-
r"""
Build the STM32F103C8T6 CAN<->RS485 gateway with armcc directly.

Why not Keil
------------
UV4.exe on this machine is broken (exits immediately, writes no log even with
-b), so the ARM toolchain is driven by hand.

Why not the old build_f103.py
-----------------------------
That script only compares the .o mtime against the .c. Change a HEADER and it
silently links stale objects - the image then does not match the source. This
one also compares against every project header (see _auto_ota/armcc_build.py,
where that exact bug produced a 2 KB size difference).

Layout expected
---------------
    <root>/Libraries/CMSIS/*.c, *.h
    <root>/Libraries/CMSIS/startup/startup_stm32f10x_md.s
    <root>/Libraries/FWlib/{inc,src}
    <root>/User/**/*.c  (sub dirs auto-added to the include path)
    <root>/Output/GW.sct

Usage
-----
    python build_gw.py "<project root>"        # incremental
    python build_gw.py "<project root>" -r     # full rebuild (ALWAYS use for delivery)
"""
import argparse
import os
import subprocess
import sys
import time

# Chinese paths + GBK console: echoing a command must never abort the build.
for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(errors="replace")
    except Exception:
        pass

KEIL = r"D:\yingyong\MDK"
BIN = os.path.join(KEIL, "ARM", "ARMCC", "bin")
ARMCC = os.path.join(BIN, "armcc.exe")
ARMASM = os.path.join(BIN, "armasm.exe")
ARMLINK = os.path.join(BIN, "armlink.exe")
FROMELF = os.path.join(BIN, "fromelf.exe")

CPU = "Cortex-M3"
DEFINES = ["STM32F10X_MD", "USE_STDPERIPH_DRIVER", "__MICROLIB"]

# F103 medium-density: ONLY startup_stm32f10x_md.s. Pulling in _md_vl/_hd/_cl
# as well would emit duplicate vector tables and fail to link.
STARTUP = "startup_stm32f10x_md.s"


def log(msg=""):
    print(msg, flush=True)


def run(cmd, cwd):
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True,
                       errors="replace")
    out = (p.stdout or "") + (p.stderr or "")
    if out.strip():
        print(out.rstrip(), flush=True)
    return p.returncode, out


def discover(root):
    """Return (c_sources, asm_sources, include_dirs) mirroring the uvprojx."""
    incs = [
        os.path.join(root, "Libraries", "CMSIS"),
        os.path.join(root, "Libraries", "FWlib", "inc"),
    ]
    csrc = []
    asm = []

    cmsis = os.path.join(root, "Libraries", "CMSIS")
    fwlib = os.path.join(root, "Libraries", "FWlib", "src")
    start = os.path.join(cmsis, "startup")

    if os.path.isdir(cmsis):
        for fn in sorted(os.listdir(cmsis)):
            if fn.lower().endswith(".c"):
                csrc.append(os.path.join(cmsis, fn))

    if os.path.isdir(fwlib):
        for fn in sorted(os.listdir(fwlib)):
            if fn.lower().endswith(".c"):
                csrc.append(os.path.join(fwlib, fn))

    user_dir = os.path.join(root, "User")
    incs.append(user_dir)
    for dirpath, dirnames, filenames in os.walk(user_dir):
        dirnames.sort()
        for fn in sorted(filenames):
            if fn.lower().endswith(".c"):
                csrc.append(os.path.join(dirpath, fn))
        if dirpath != user_dir:
            incs.append(dirpath)

    s = os.path.join(start, STARTUP)
    if os.path.isfile(s):
        asm.append(s)
    else:
        # fall back: pick the single md startup wherever it is
        for dirpath, _, filenames in os.walk(cmsis):
            for fn in filenames:
                if fn.lower() == STARTUP:
                    asm.append(os.path.join(dirpath, fn))

    seen, uniq = set(), []
    for d in incs:
        if d not in seen and os.path.isdir(d):
            seen.add(d)
            uniq.append(d)
    return csrc, asm, uniq


def newest_header(root):
    newest = 0.0
    for sub in ("User", os.path.join("Libraries", "CMSIS"),
                os.path.join("Libraries", "FWlib", "inc")):
        d = os.path.join(root, sub)
        if not os.path.isdir(d):
            continue
        for dirpath, _, filenames in os.walk(d):
            for fn in filenames:
                if not fn.lower().endswith(".h"):
                    continue
                try:
                    t = os.path.getmtime(os.path.join(dirpath, fn))
                except OSError:
                    continue
                if t > newest:
                    newest = t
    return newest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="project root directory")
    ap.add_argument("-r", "--rebuild", action="store_true")
    args = ap.parse_args()

    root = os.path.abspath(args.root)
    if not os.path.isdir(root):
        log("not a directory: %s" % root)
        return 2

    name = "F103_网关"
    out = os.path.join(root, "Output")
    lst = os.path.join(root, "Listing")
    os.makedirs(out, exist_ok=True)
    os.makedirs(lst, exist_ok=True)

    csrc, asm, incs = discover(root)
    if not csrc:
        log("no C sources found under %s" % root)
        return 2

    log("=" * 74)
    log("BUILD F103 gateway")
    log("  root : %s" % root)
    log("  C=%d  ASM=%d  INC=%d" % (len(csrc), len(asm), len(incs)))
    log("=" * 74)

    for tool in (ARMCC, ARMASM, ARMLINK, FROMELF):
        if not os.path.isfile(tool):
            log("MISSING %s" % tool)
            return 2

    cflags = ["--cpu=%s" % CPU]
    cflags += ["-D%s" % d for d in DEFINES]
    cflags += ["-I%s" % i for i in incs]
    cflags += ["--c99", "-O2", "-Otime", "--apcs=interwork", "-c"]

    hdr_t = 0.0 if args.rebuild else newest_header(root)

    def stale(obj, src):
        if args.rebuild:
            return True
        if not os.path.isfile(obj):
            return True
        ot = os.path.getmtime(obj)
        return ot <= os.path.getmtime(src) or ot <= hdr_t

    errors, objs = [], []
    t0 = time.time()

    for src in csrc:
        base = os.path.splitext(os.path.basename(src))[0]
        obj = os.path.join(out, base + ".o")
        objs.append(obj)
        if not stale(obj, src):
            log("  (up to date) %s" % base)
            continue
        log("  CC  %s" % os.path.basename(src))
        rc, _ = run([ARMCC] + cflags + ["-o", obj, src], root)
        if rc != 0:
            errors.append(os.path.basename(src))

    for src in asm:
        base = os.path.splitext(os.path.basename(src))[0]
        obj = os.path.join(out, base + ".o")
        objs.append(obj)
        if not stale(obj, src):
            log("  (up to date) %s" % base)
            continue
        log("  AS  %s" % os.path.basename(src))
        rc, _ = run([ARMASM, "--cpu=%s" % CPU, "-g", "--apcs=interwork",
                     "--pd", "__MICROLIB SETA 1", "-o", obj, src], root)
        if rc != 0:
            rc, _ = run([ARMASM, "--cpu=%s" % CPU, "-g", "--apcs=interwork",
                         "-o", obj, src], root)
        if rc != 0:
            errors.append(os.path.basename(src))

    if errors:
        log("\n==== COMPILE FAILED ====")
        for e in errors:
            log("  " + e)
        return 1

    axf = os.path.join(out, name + ".axf")
    hexf = os.path.join(out, name + ".hex")
    # 链接脚本优先取 Tools/GW.sct（入库的源文件），
    # 回退到 Output/GW.sct（旧布局，Output 被 .gitignore 忽略，换机器就没）。
    sct = os.path.join(root, "Tools", "GW.sct")
    if not os.path.isfile(sct):
        sct = os.path.join(out, "GW.sct")
    if not os.path.isfile(sct):
        log("missing scatter file: %s" % os.path.join(root, "Tools", "GW.sct"))
        return 2

    log("\n  LD  -> %s" % os.path.basename(axf))
    rc, out_txt = run([ARMLINK, "--cpu=%s" % CPU, "--library_type=microlib",
                       "--scatter", sct, "--entry", "Reset_Handler",
                       "--info", "sizes", "--strict", "--summary_stderr",
                       "--map", "--list", os.path.join(lst, name + ".map"),
                       "--output", axf] + objs, root)
    if rc != 0:
        log("LINK FAILED rc=%d" % rc)
        return 1

    log("\n  HEX -> %s" % os.path.basename(hexf))
    run([FROMELF, "--i32", "--output", hexf, axf], root)

    log("\nbuild ok in %.1fs" % (time.time() - t0))
    for line in (out_txt or "").splitlines():
        if "Total RO" in line or "Total RW" in line or "Total ROM" in line:
            log("  " + line.strip())
    return 0


if __name__ == "__main__":
    sys.exit(main())
