# -*- coding: utf-8 -*-
"""同时监听多路串口，并可选地先脉冲 DTR/RTS 复位板子或走 SWD 复位。

用法：
    python capture.py 8 COM12 COM19          # 只听，不动板子
    python capture.py 8 COM12 --swd-reset    # 先用 pyocd 复位再听
    python capture.py 8 COM12 --dtr-reset    # 用 DTR+RTS 同时拉高再放（见烧录手册 §2.3）
"""
import sys
import time
import serial

secs = float(sys.argv[1])
ports = []
do_swd = "--swd-reset" in sys.argv
do_dtr = "--dtr-reset" in sys.argv
for a in sys.argv[2:]:
    if not a.startswith("--"):
        ports.append(a)

sers = {}
for p in ports:
    s = serial.Serial()
    s.port = p
    s.baudrate = 115200
    s.timeout = 0.02
    s.dtr = False
    s.rts = False
    try:
        s.open()
        s.dtr = False
        s.rts = False
        sers[p] = s
        print(f"[open] {p}")
    except Exception as e:
        print(f"[skip] {p}: {e}")

time.sleep(0.2)
for s in sers.values():
    s.reset_input_buffer()

if do_swd:
    from pyocd.core.helpers import ConnectHelper as C
    session = C.session_with_chosen_probe(unique_id="WK-56-103",
                                          target_override="stm32f429xg",
                                          auto_open=False,
                                          options={"frequency": 1000000})
    session.open()
    t = session.target
    t.reset_and_halt()
    time.sleep(0.05)
    t.resume()
    session.close()
    print("[swd] reset issued")

if do_dtr:
    for s in sers.values():
        s.dtr = True
        s.rts = True
    time.sleep(0.1)
    for s in sers.values():
        s.dtr = False
        s.rts = False
    print("[dtr] pulse issued")

bufs = {p: b"" for p in sers}
end = time.time() + secs
while time.time() < end:
    for p, s in sers.items():
        n = s.in_waiting
        if n:
            bufs[p] += s.read(min(n, 8192))
    time.sleep(0.01)

for p, s in sers.items():
    s.close()
for p in ports:
    b = bufs.get(p, b"")
    print(f"\n===== {p}: {len(b)} bytes =====")
    sys.stdout.write(b.decode("utf-8", "replace"))
print("\n===== end =====")
