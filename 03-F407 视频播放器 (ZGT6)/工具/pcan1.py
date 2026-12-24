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

# 默认值：未在命令行/交互输入时使用
DEFAULT_TX_ID = 0x7EA   # PC -> STM32
DEFAULT_RX_ID = 0x7E2   # STM32 -> PC
# ==========================================


def parse_id(token):
    """
    解析 ID 字符串。
    - 支持 '0x7EA' 十六进制
    - 支持 '2026' 十进制
    - 支持 '7EA'（视为十六进制，因为含字母）
    """
    token = token.strip()
    if token.lower().startswith('0x'):
        return int(token, 16)
    # 尝试按十进制解析；如果含 a-f，按十六进制
    try:
        if any(c in 'abcdefABCDEF' for c in token):
            return int(token, 16)
        return int(token, 10)
    except ValueError:
        raise ValueError(f"非法 ID: {token}")


def get_can_config():
    """
    获取 TX_ID / RX_ID / 帧格式。
    用法：
        python pcan.py <TX_ID> <RX_ID> [帧格式]
        帧格式: 1=扩展帧, 0或省略=标准帧
    无参数时进入交互式输入。
    返回: (tx_id, rx_id, is_extended)
    """
    args = sys.argv[1:]

    if len(args) >= 2:
        try:
            tx_id = parse_id(args[0])
            rx_id = parse_id(args[1])
            frame_fmt = int(args[2]) if len(args) >= 3 else 0
        except (ValueError, IndexError) as e:
            print(f"❌ 参数错误: {e}")
            print("用法: python pcan.py <TX_ID> <RX_ID> [帧格式]")
            print("     帧格式: 1=扩展帧, 0或省略=标准帧")
            print("     ID 支持十进制、0x前缀十六进制、含a-f的十六进制")
            sys.exit(1)
    else:
        print("---- 配置 ISO-TP 通道 ----")
        print(f"默认: TX_ID=0x{DEFAULT_TX_ID:X}, RX_ID=0x{DEFAULT_RX_ID:X}, 标准帧")
        print("ID 支持十进制 / 0x 前缀十六进制 / 含 a-f 的十六进制")
        print("帧格式: 1=扩展帧, 0或省略=标准帧")
        raw = input("请输入 [TX_ID RX_ID [帧格式]] (回车用默认): ").strip()

        if not raw:
            tx_id, rx_id, frame_fmt = DEFAULT_TX_ID, DEFAULT_RX_ID, 0
        else:
            parts = raw.split()
            if len(parts) < 2:
                print("❌ 至少需要 TX_ID 和 RX_ID")
                sys.exit(1)
            try:
                tx_id = parse_id(parts[0])
                rx_id = parse_id(parts[1])
                frame_fmt = int(parts[2]) if len(parts) >= 3 else 0
            except ValueError as e:
                print(f"❌ 输入格式错误: {e}")
                sys.exit(1)

    is_extended = (frame_fmt == 1)

    # 简单合法性校验
    max_id = 0x1FFFFFFF if is_extended else 0x7FF
    if tx_id < 0 or tx_id > max_id:
        print(f"❌ TX_ID=0x{tx_id:X} 超出{'扩展' if is_extended else '标准'}帧范围")
        sys.exit(1)
    if rx_id < 0 or rx_id > max_id:
        print(f"❌ RX_ID=0x{rx_id:X} 超出{'扩展' if is_extended else '标准'}帧范围")
        sys.exit(1)

    print(f"✅ 使用配置: TX_ID=0x{tx_id:X}, RX_ID=0x{rx_id:X}, "
          f"{'扩展帧' if is_extended else '标准帧'}")
    return tx_id, rx_id, is_extended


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


def can_link_probe(bus, payload_len, tx_id, rx_id, is_extended):
    """
    链路预检：发一个 ISO-TP 首帧(FF)，1 秒内等板子回 Flow Control(FC)。
    """
    fmt = "扩展帧" if is_extended else "标准帧"
    print(f"[1/2] 链路预检：发送 ISO-TP 首帧(TX_ID=0x{tx_id:X}, {fmt})，等待板子回 FC ...")

    ff = [0x10 | ((payload_len >> 8) & 0x0F), payload_len & 0xFF,
          0x48, 0x65, 0x6C, 0x6C, 0x6F, 0x20]  # FF + "Hello "
    bus.send(can.Message(arbitration_id=tx_id, data=ff, is_extended_id=is_extended))

    end = time.time() + 1.0
    while time.time() < end:
        m = bus.recv(timeout=0.1)
        if (m is not None
                and m.arbitration_id == rx_id
                and m.is_extended_id == is_extended
                and m.data
                and (m.data[0] & 0xF0) == 0x30):   # PCI == 0x3x (Flow Control)
            print(f"  ✅ 收到板子回传的 FC: {m.data.hex()} -> 链路正常")
            return True

    print("  ❌ 1 秒内未收到 FC")
    print("     => 板子没有收到首帧。这不是脚本/ISO-TP 问题，请检查：")
    print("        1) 固件是否为最新源码编译并重新烧录")
    print("        2) 复位板子（若之前总线异常，CAN_ABOM 关闭时板子会一直 bus-off）")
    print("        3) 接线：CANH-CANH、CANL-CANL、共地；P11 终端电阻；PCAN 终端开关")
    print(f"        4) 用 PCAN-View 确认总线 500k 且能看到 TX_ID=0x{tx_id:X}（{fmt}）的帧")
    print("        5) 确认 STM32 固件里的 RX_ID 与本次脚本的 TX_ID 一致")
    return False


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    txt_file = os.path.join(script_dir, "test_data.txt")

    # ---- 先拿配置，方便提前把 TX/RX/帧格式打印清楚 ----
    tx_id, rx_id, is_extended = get_can_config()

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

    # 初始化 CAN
    try:
        bus = can.interface.Bus(channel=CAN_CHANNEL, interface=CAN_INTERFACE, bitrate=BITRATE)
    except Exception as e:
        print(f"❌ 无法打开 PCAN 总线: {e}")
        sys.exit(1)

    # ---- 链路预检 ----
    if not can_link_probe(bus, len(tx_data), tx_id, rx_id, is_extended):
        bus.shutdown()
        sys.exit(1)

    # ---- 正式 ISO-TP 发送 ----
    isotp_errors = []

    def on_error(err):
        isotp_errors.append(err)
        print(f"⚠️ ISO-TP 错误回调: {err}")

    # 按帧格式选择地址模式
    if is_extended:
        addr_mode = isotp.AddressingMode.Normal_29bits
    else:
        addr_mode = isotp.AddressingMode.Normal_11bits

    addr = isotp.Address(addr_mode, txid=tx_id, rxid=rx_id)

    params = {
        'stmin': 10,       # 通知对端：本端接收时连续帧最小间隔 10ms
        'blocksize': 0     # 不限制块大小
    }

    stack = isotp.CanStack(bus, address=addr, params=params, error_handler=on_error)

    try:
        print(f"[2/2] 🚀 正在发送 {len(tx_data)} 字节（多帧）... "
              f"TX=0x{tx_id:X} RX=0x{rx_id:X} "
              f"{'扩展帧' if is_extended else '标准帧'}")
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