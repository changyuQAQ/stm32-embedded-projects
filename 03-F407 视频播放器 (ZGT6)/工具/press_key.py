# -*- coding: utf-8 -*-
"""通过 SWD 模拟按一下板子上的按键 —— 不复位、不打断播放。

原理：按键是 PE2/PE3/PE4 上拉输入（低有效，10 ms 扫一次、连续 3 次算数）。
      把对应引脚的 MODER 临时改成输出，往 ODR 写 0 就等于"按住"，写 1 等于"松开"，
      松手后把 MODER 改回输入即可。固件只是读 IDR，察觉不到区别。

★ pyOCD 连上来默认 halt，写完必须 resume，否则固件根本没在扫按键。

用法：
    python press_key.py next [hold_ms]     # KEY2 = PE2 = 下一个
    python press_key.py replay             # KEY1 = PE3 = 重播
    python press_key.py pause              # KEY0 = PE4 = 暂停/继续
    python press_key.py resume             # 只把核放起来（修上次遗留的 halt）
"""
import sys
import time

from pyocd.core.helpers import ConnectHelper

GPIOE_BASE = 0x40021000
MODER = GPIOE_BASE + 0x00
IDR = GPIOE_BASE + 0x10
BSRR = GPIOE_BASE + 0x18

PINS = {"pause": 4, "replay": 3, "next": 2}
name = sys.argv[1] if len(sys.argv) > 1 else "next"
hold_ms = float(sys.argv[2]) if len(sys.argv) > 2 else 150.0

session = ConnectHelper.session_with_chosen_probe(
    unique_id="WK-56-103",
    target_override="stm32f429xg",
    auto_open=False,
    options={"frequency": 1000000},
)
session.open()
t = session.target

if name == "resume":
    t.resume()
    print("[key] core resumed")
    session.close()
    sys.exit(0)

pin = PINS[name]
t.halt()
moder = t.read32(MODER)
print(f"[key] {name} = PE{pin}, IDR = 0x{t.read32(IDR):04X}")

new_moder = (moder & ~(3 << (pin * 2))) | (1 << (pin * 2))
t.write32(MODER, new_moder)
t.write32(BSRR, 1 << (pin + 16))          # ODR = 0 -> 按住
t.resume()                                # ★ 让固件去扫这个电平

time.sleep(hold_ms / 1000.0)

t.halt()
down = (t.read32(IDR) >> pin) & 1
t.write32(BSRR, 1 << pin)                 # ODR = 1 -> 松开
t.write32(MODER, moder)                   # 恢复输入 + 上拉
t.resume()

print(f"[key] 按住时 IDR bit{pin} = {down} (期望 0)；已松开并恢复 MODER，核已 resume")
session.close()
