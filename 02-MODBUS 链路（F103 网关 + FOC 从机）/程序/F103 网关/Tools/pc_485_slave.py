# -*- coding: utf-8 -*-
r"""
PC-side Modbus RTU SLAVE simulator on the RS485 test port (default COM19).

Why this exists
---------------
The F407 board is currently occupied by the FOC project, so there is no real
Modbus slave on the 485 bus. To prove the F103 gateway works end-to-end
(CAN request -> 485 transaction -> CAN response) we need *something* answering
on 485. This script is that something, and it speaks exactly the protocol the
real F407 FreeModbus slave will speak (see ``F407 从机``).

Wiring
------
    F103 PA2 (USART2_TX) -> USB-RS485 DI        (A/B is the differential pair)
    F103 PA3 (USART2_RX) <- USB-RS485 RO
    F103 PB10 (DE)       -> USB-RS485 DE        (if the adapter exposes it)
    GND must be common.

If the adapter is a plain TTL module (no A/B, no DE), just wire PA2->RX,
PA3->TX, GND->GND and pass ``--ttl``; the F103 drives DE itself and that pin
simply stays unconnected.

Register map (kept identical to the F407 slave)
-----------------------------------------------
    0x0000  holding  uptime_lo        seconds since SIM start (low 16 bits)
    0x0001  holding  uptime_hi
    0x0002  holding  req_count        number of valid requests received
    0x0003  holding  pattern          0xA5A5 constant, easy to eyeball
    0x0004  holding  scratch0         read/write
    0x0005  holding  scratch1         read/write
    0x0006...0x0F     scratch          read/write
    0x1000  input    temperature      never changes on its own
    0x1001  input    status_flags     0x00

Supported function codes: 03, 04, 06, 16. Everything else -> exception 01.
Bad CRC -> silently dropped (that is what a real slave does).

Usage
-----
    python pc_485_slave.py                 # COM19, addr 1, 115200 8N1
    python pc_485_slave.py -p COM19 -a 1 -b 115200
    python pc_485_slave.py --ttl           # plain TTL module, no DE control
    python pc_485_slave.py -v              # dump every frame as hex
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write("pyserial is required:  pip install pyserial\n")
    raise SystemExit(2)

# ------------------------------ register map ------------------------------
# Holding registers start at 0, input registers start at 0x1000.
# ★ The two banks use DIFFERENT bases. Getting this wrong is what made
#   "read input register 0x1000" return exception 02: the first version
#   used the raw address 0x1000 as a list index, which is out of range.
#   The real F407 slave (USER/mb_app.c) subtracts MB_INPUT_BASE, so this
#   simulator must do exactly the same or the two are not interchangeable.
HOLDING_BASE = 0x0000
INPUT_BASE = 0x1000

REG_HOLDING_N = 16
REG_INPUT_N = 4

holding = [0] * REG_HOLDING_N
input_regs = [0] * REG_INPUT_N

holding[3] = 0xA5A5          # pattern, constant, the joint-debug anchor
input_regs[0] = 0x01A5       # temperature (fixed, plausible looking)
input_regs[1] = 0x0001       # status flags: 1 = slave running
input_regs[2] = 0x0000       # hb counter, refreshed below
input_regs[3] = 0x0100       # version v1.0

t0 = time.time()
req_count = 0


def refresh_regs():
    """Values that move on their own."""
    up = int(time.time() - t0) & 0xFFFFFFFF
    holding[0] = up & 0xFFFF
    holding[1] = (up >> 16) & 0xFFFF
    holding[2] = req_count & 0xFFFF
    input_regs[2] = (up * 10) & 0xFFFF      # hb counter, 10 Hz


# ------------------------------ CRC16/MODBUS ------------------------------
def crc16(buf):
    crc = 0xFFFF
    for b in buf:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def with_crc(pdu):
    c = crc16(pdu)
    return bytes(pdu) + bytes([c & 0xFF, (c >> 8) & 0xFF])


# ------------------------------ frame handling ------------------------------
def build_exception(slave, fc, code):
    return with_crc([slave, fc | 0x80, code])


def handle_frame(frame, slave_addr, verbose):
    """Return the reply bytes, or None to stay silent.

    A real Modbus slave is silent when:
      * the address does not match
      * the CRC is wrong
      * the frame is too short
    Getting this right matters: the gateway distinguishes 'no answer' (timeout)
    from 'CRC wrong' and reports them as different status codes.
    """
    global req_count

    if len(frame) < 4:
        return None

    # CRC check over everything except the last two bytes
    crc_rx = frame[-2] | (frame[-1] << 8)
    crc_calc = crc16(frame[:-2])
    if crc_rx != crc_calc:
        if verbose:
            print("  CRC mismatch (rx=%04X calc=%04X) -> silent"
                  % (crc_rx, crc_calc), flush=True)
        return None

    addr = frame[0]
    if addr != slave_addr and addr != 0:
        return None                      # not for us, stay quiet

    fc = frame[1]

    # ---------------- 0x03 / 0x04 : read registers ----------------
    if fc in (0x03, 0x04):
        if len(frame) != 8:
            return build_exception(slave_addr, fc, 0x03)     # bad data value
        start = (frame[2] << 8) | frame[3]
        count = (frame[4] << 8) | frame[5]
        if count < 1 or count > 125:
            return build_exception(slave_addr, fc, 0x03)

        bank, base = (holding, HOLDING_BASE) if fc == 0x03 \
            else (input_regs, INPUT_BASE)
        nbank = len(bank)

        # Addresses below the bank base, or past its end, are illegal.
        if start < base or (start - base) + count > nbank:
            return build_exception(slave_addr, fc, 0x02)     # illegal address

        idx = start - base
        refresh_regs()
        body = [slave_addr, fc, count * 2]
        for i in range(count):
            v = bank[idx + i] & 0xFFFF
            body.append((v >> 8) & 0xFF)
            body.append(v & 0xFF)
        req_count += 1
        return with_crc(body)

    # ---------------- 0x06 : write single register ----------------
    if fc == 0x06:
        if len(frame) != 8:
            return build_exception(slave_addr, fc, 0x03)
        reg = (frame[2] << 8) | frame[3]
        val = (frame[4] << 8) | frame[5]
        if reg >= len(holding):
            return build_exception(slave_addr, fc, 0x02)
        # registers 0..2 are read-only telemetry in this sim
        if reg > 2:
            holding[reg] = val
        req_count += 1
        return with_crc(list(frame[:6]))      # echo the request

    # ---------------- 0x10 : write multiple registers ----------------
    if fc == 0x10:
        if len(frame) < 9:
            return build_exception(slave_addr, fc, 0x03)
        start = (frame[2] << 8) | frame[3]
        count = (frame[4] << 8) | frame[5]
        nbytes = frame[6]
        if count < 1 or count > 123 or nbytes != count * 2:
            return build_exception(slave_addr, fc, 0x03)
        if len(frame) != 9 + nbytes:
            return build_exception(slave_addr, fc, 0x03)
        if start + count > len(holding):
            return build_exception(slave_addr, fc, 0x02)

        for i in range(count):
            v = (frame[7 + i * 2] << 8) | frame[8 + i * 2]
            if (start + i) > 2:
                holding[start + i] = v
        req_count += 1
        return with_crc(list(frame[:6]))

    # ---------------- anything else ----------------
    return build_exception(slave_addr, fc, 0x01)


def main():
    ap = argparse.ArgumentParser(description="Modbus RTU slave simulator")
    ap.add_argument("-p", "--port", default="COM19")
    ap.add_argument("-a", "--addr", type=int, default=1)
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--ttl", action="store_true",
                    help="plain TTL adapter without DE/RTS direction control")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.02,
                            bytesize=serial.EIGHTBITS,
                            parity=serial.PARITY_NONE,
                            stopbits=serial.STOPBITS_ONE)
    except Exception as e:
        sys.stderr.write("cannot open %s: %r\n" % (args.port, e))
        return 2

    if not args.quiet:
        print("Modbus RTU slave sim | port=%s addr=%d baud=%d %s"
              % (args.port, args.addr, args.baud,
                 "TTL" if args.ttl else "485/DE"), flush=True)
        print("holding[0..%d], input[0..%d]; Ctrl+C to stop"
              % (REG_HOLDING_N - 1, REG_INPUT_N - 1), flush=True)

    buf = bytearray()
    last_rx = time.time()
    poll_deadline = None
    frames = 0

    try:
        while True:
            n = ser.in_waiting
            if n:
                chunk = ser.read(n)
                buf.extend(chunk)
                last_rx = time.time()

            # RTU frames are delimited by a 3.5-character idle gap.
            # At 115200 one char is ~87us, so 3.5 chars ~= 0.3ms; a couple of
            # ms is safe and still far below the gateway's 200ms timeout.
            if buf and (time.time() - last_rx) > 0.005:
                frame = bytes(buf)
                buf.clear()
                frames += 1

                if args.verbose:
                    print("  RX[%d] %s" % (frames, frame.hex(" ")), flush=True)

                reply = handle_frame(frame, args.addr, args.verbose)
                if reply:
                    ser.write(reply)
                    ser.flush()
                    if args.verbose:
                        print("  TX     %s" % reply.hex(" "), flush=True)
                elif args.verbose:
                    print("  (no reply)", flush=True)

            time.sleep(0.001)
    except KeyboardInterrupt:
        if not args.quiet:
            print("\nstopped after %d frames, %d requests served"
                  % (frames, req_count), flush=True)
    finally:
        try:
            ser.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
