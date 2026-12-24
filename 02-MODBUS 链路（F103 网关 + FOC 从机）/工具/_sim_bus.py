# -*- coding: utf-8 -*-
"""验证 SimBus（无硬件模拟从机）在 ISO-TP 下真的在跑数据。"""
import sys
import threading
import time

sys.path.insert(0, ".")
import foc_debug as F
import foc_monitor as M

logs = []
bus = F.SimBus()
pipe = M.Pipe(bus, lambda e: logs.append(e))
cmd = M.Commander(lambda e: logs.append(e))
pipe.cmd = cmd
threading.Thread(target=pipe.run, daemon=True).start()

time.sleep(1.5)
print("空转 frames_done=%d lost=%d  %.1f Hz"
      % (pipe.frames_done, pipe.frames_lost, pipe.hz()), flush=True)

# ★ 闭环：下发"A 轴运行 8 rad/s"，然后从遥测里读到转速真的跟上去了
print(cmd.set_axis("A", 1, vel=8.0), flush=True)
time.sleep(2.0)

regs = pipe.regs
vel = F.join_i32(regs.get(0x1011, 0), regs.get(0x1012, 0)) / 1000.0
print("A 转速(0x1011/0x1012) = %.3f rad/s" % vel, flush=True)
print("A 模式(0x1010) = %r" % regs.get(0x1010), flush=True)
print("公共温度(0x1000) = %r" % regs.get(0x1000), flush=True)

bad = [e for e in logs if e.get("level") in ("err", "warn")]
print("warn/err = %d" % len(bad))
for e in bad[:4]:
    print("   ", e.get("msg"))

ok = pipe.frames_done > 20 and not bad and vel > 1.0
print(">>> %s" % ("PASS" if ok else "FAIL"))
import os; os._exit(0 if ok else 1)
