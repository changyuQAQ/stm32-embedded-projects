
import can
import isotp
import time

# ================= 配置区 =================
PCAN_CHANNEL = 'PCAN_USBBUS1'
BITRATE = 500000

# 对应 STM32 过滤器里的 0x123456
# 注意：PC 发什么 ID，板子就收什么 ID。板子回什么 ID，PC 就收什么 ID。
TX_ID = 0x7E8   # PC 发给板子的扩展帧 ID
RX_ID = 0x7E0   # 板子回给 PC 的扩展帧 ID（随便定一个不同的，只要在板子发送代码里对应即可）
# ==========================================

bus = can.interface.Bus(channel=PCAN_CHANNEL, interface='pcan', bitrate=BITRATE)

try:
    # 因为是 29 位扩展帧，这里必须是 Normal_11bits！
    addr = isotp.Address(isotp.AddressingMode.Normal_29bits, txid=TX_ID, rxid=RX_ID)
    stack = isotp.CanStack(bus, address=addr)

    stack.send(b'\x22\xF1\x90')
    
    timeout = 5.0
    start_time = time.time()
    while time.time() - start_time < timeout:
        stack.process()
        if stack.available():
            data = stack.recv()
            print(f"✅ 收到 {len(data)} 字节: {data.hex()}")
            break
    else:
        print("❌ 超时未收到响应")
finally:
    bus.shutdown()