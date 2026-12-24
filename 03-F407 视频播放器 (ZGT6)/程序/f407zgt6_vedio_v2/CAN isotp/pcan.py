# -*- coding: utf-8 -*-
import can
import isotp
import time
import sys
import os

# ================= 配置区 =================
CAN_INTERFACE = 'pcan'
CAN_CHANNEL = 'PCAN_USBBUS1'
BITRATE = 500000

# 方向：PC的TX = STM32的RX；PC的RX = STM32的TX
# 匹配固件多通道中的 Ch1：板子收 0x7EA、板子发 0x7E2，标准帧
TX_ID = 0x102   # PC 发给 STM32 (对应STM32代码里的 Ch1 RX_ID)
RX_ID = 0x101   # STM32 回给 PC (对应STM32代码里的 Ch1 TX_ID)
# ==========================================


def read_txt_as_bytes(file_path, is_hex_mode=False):
    """读取 txt 文件并转换为 bytes"""
    if not os.path.exists(file_path):
        print(f"❌ 找不到文件: {file_path}")
        sys.exit(1)

    with open(file_path, 'r', encoding='utf-8') as f:
        content = f.read().strip()

    if is_hex_mode:
        hex_str = content.replace(' ', '').replace('\n', '')
        return bytes.fromhex(hex_str)
    else:
        return content.encode('utf-8')


def can_link_probe(bus, payload_len):
    """
    链路预检：发一个 ISO-TP 首帧(FF)，1 秒内等 STM32 回 Flow Control(FC)。
    能收到 FC => 板子在线上、能收能发，问题才可能出在脚本/协议层；
    收不到 FC => 链路问题（固件没烧对/板子bus-off/接线/终端电阻），与脚本无关。
    """
    print("[1/2] 链路预检：发送 ISO-TP 首帧，等待板子回 FC ...")
    ff = [0x10 | ((payload_len >> 8) & 0x0F), payload_len & 0xFF,
          0x48, 0x65, 0x6C, 0x6C, 0x6F, 0x20]  # FF + "Hello "
    bus.send(can.Message(arbitration_id=TX_ID, data=ff, is_extended_id=False))

    end = time.time() + 1.0
    while time.time() < end:
        m = bus.recv(timeout=0.1)
        if m is not None and m.arbitration_id == RX_ID \
                and not m.is_extended_id and m.data \
                and (m.data[0] & 0xF0) == 0x30:   # PCI == 0x3x (Flow Control)
            print(f"  ✅ 收到板子回传的 FC: {m.data.hex()} -> 链路正常")
            return True
    print("  ❌ 1 秒内未收到 FC")
    print("     =》 板子没有收到首帧。这不是脚本/ISO-TP 问题，请检查：")
    print("        1) 固件是否为最新源码编译并重新烧录（当前 main.c 比上次构建新）")
    print("        2) 复位板子（若之前总线异常，CAN_ABOM 关闭时板子会一直 bus-off）")
    print("        3) 接线：CANH-CANH、CANL-CANL、共地；P11 终端电阻；PCAN 终端开关")
    print("        4) 用 PCAN-View 确认总线 500k 且能看到帧")
    return False


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    txt_file = os.path.join(script_dir, "test_data.txt")

    if not os.path.exists(txt_file) or os.path.getsize(txt_file) == 0:
        try:
            with open(txt_file, 'w', encoding='utf-8') as f:
                f.write("Hello ISO-TP! This is a multi-frame test from PC to STM32.")
            print(f"ℹ️ 已自动生成测试文件: {txt_file}")
        except PermissionError:
            print(f"❌ 无权限写入: {txt_file}")
            sys.exit(1)

    IS_HEX_MODE = False
    tx_data = read_txt_as_bytes(txt_file, is_hex_mode=IS_HEX_MODE)

    print(f"📄 准备发送 {len(tx_data)} 字节:")
    print(f"   Hex: {tx_data.hex()}")
    print(f"   Raw: {tx_data}")
    print("-" * 40)

    # 初始化 CAN 和 ISO-TP
    try:
        bus = can.interface.Bus(channel=CAN_CHANNEL, interface=CAN_INTERFACE, bitrate=BITRATE)
    except Exception as e:
        print(f"❌ 无法打开 PCAN 总线: {e}")
        sys.exit(1)

    # ---- 链路预检 ----
    if not can_link_probe(bus, len(tx_data)):
        bus.shutdown()
        sys.exit(1)

    # ---- 正式 ISO-TP 发送 ----
    isotp_errors = []

    def on_error(err):
        isotp_errors.append(err)
        print(f"⚠️ ISO-TP 错误回调: {err}")

    addr = isotp.Address(isotp.AddressingMode.Normal_11bits, txid=TX_ID, rxid=RX_ID)

    # isotp 2.x 参数：stmin/blocksize 仍是合法键；默认 blocking_send=False（send 只入队）
    params = {
        'stmin': 10,       # 通知对端：本端接收时连续帧最小间隔 10ms
        'blocksize': 0     # 不限制块大小
    }

    stack = isotp.CanStack(bus, address=addr, params=params, error_handler=on_error)

    try:
        print("[2/2] 🚀 正在发送 %d 字节（多帧）..." % len(tx_data))
        stack.send(tx_data)

        timeout = 5.0
        start_time = time.time()
        rx_received = False

        while time.time() - start_time < timeout:
            stack.process()
            if stack.available():
                rx_data = stack.recv()
                print(f"📥 收到 STM32 回复 {len(rx_data)} 字节: {rx_data.hex()}")
                rx_received = True
                break
            time.sleep(0.001)

        if not rx_received:
            if isotp_errors:
                print(f"❌ 发送未完成，ISO-TP 报告错误: {isotp_errors[-1]}")
            elif stack.transmitting():
                print("⏳ 发送仍在进行中（可加大等待时间）")
            else:
                print("⏳ 发送已完成，但未收到 STM32 的回复数据")
                print("   （若板子已烧录最新固件，应能收到回显；否则请确认板子回复逻辑）")

    except Exception as e:
        print(f"❌ 发送过程中发生异常: {e}")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        pass
    except Exception as e:
        print(f"程序发生未处理异常: {e}")
    finally:
        input("\n🔚 程序运行结束，按回车键退出...")
