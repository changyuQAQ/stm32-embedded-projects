# -*- coding: utf-8 -*-
"""不拉 DTR 打开串口，只听几秒。判断是哪个固件在跑。"""
import sys
import time
import serial

port = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0

ser = serial.Serial()
ser.port = port
ser.baudrate = 115200
ser.timeout = 0.1
ser.dtr = False
ser.rts = False
try:
    ser.open()
except Exception as e:
    print(f"{port}: open fail {e}")
    sys.exit(1)

ser.dtr = False
ser.rts = False
time.sleep(0.2)
ser.reset_input_buffer()

buf = b""
end = time.time() + secs
while time.time() < end:
    n = ser.in_waiting
    if n:
        buf += ser.read(min(n, 4096))
    else:
        time.sleep(0.02)
ser.close()

print(f"--- {port}: {len(buf)} bytes ---")
sys.stdout.write(buf.decode("utf-8", "replace"))
print("\n--- end ---")
