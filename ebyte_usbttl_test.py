#!/usr/bin/env python3
"""Configure an Ebyte E28-2G4T20SX dev board over USB-TTL to match the Teensy board."""

import argparse
import sys
import time
import serial

DEFAULT_CONFIG_FRAME = bytes([0xC0, 0x00, 0x00, 0x2E, 0X18, 0x04])
READ_CMD = bytes([0xC1, 0xC1, 0xC1])

BAUD_CANDIDATES = [
    9600,
    115200,
    57600,
    38400,
    19200,
    4800,
    2400,
    1200,
]


def fmt_hex(data: bytes) -> str:
    return " ".join(f"0x{b:02X}" for b in data)


def parse_hex_frame(value: str) -> bytes:
    parts = [p.strip() for p in value.replace(",", " ").split() if p.strip()]
    frame = bytes(int(p, 0) for p in parts)
    if len(frame) != 6:
        raise argparse.ArgumentTypeError("Config frame must be exactly 6 bytes.")
    return frame


def open_uart(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.1,
        write_timeout=0.5,
        rtscts=False,
        dsrdtr=False,
    )
    # Keep USB-UART modem lines inactive so they don't disturb reset/mode pins
    ser.dtr = False
    ser.rts = False
    time.sleep(0.05)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser


def read_frame_with_gap(
    ser: serial.Serial,
    first_byte_timeout: float = 0.4,
    inter_byte_gap: float = 0.05,
    max_len: int = 64,
) -> bytes:
    deadline = time.monotonic() + first_byte_timeout
    while ser.in_waiting == 0:
        if time.monotonic() >= deadline:
            return b""
        time.sleep(0.005)

    buf = bytearray()
    last_rx = time.monotonic()
    while len(buf) < max_len:
        waiting = ser.in_waiting
        if waiting > 0:
            buf.extend(ser.read(min(waiting, max_len - len(buf))))
            last_rx = time.monotonic()
        elif (time.monotonic() - last_rx) >= inter_byte_gap:
            break
        else:
            time.sleep(0.002)
    return bytes(buf)


def probe_baud(port: str, baud: int) -> bytes | None:
    with open_uart(port, baud) as ser:
        ser.write(READ_CMD)
        ser.flush()
        rx = read_frame_with_gap(ser, first_byte_timeout=0.35, inter_byte_gap=0.05)
        print(f"[PROBE {baud:6d}] TX: {fmt_hex(READ_CMD)} -> RX: {fmt_hex(rx) if rx else '<timeout>'}")
        if rx and rx[0] in (0xC0, 0xC1):
            return rx
    return None


def configure_e28(port: str, config_frame: bytes, fallback_baud: int) -> bool:
    active_baud = None
    initial_params = None

    print(f"Probing {port} for E28 config mode response...")
    for baud in BAUD_CANDIDATES:
        rx = probe_baud(port, baud)
        if rx is not None:
            active_baud = baud
            initial_params = rx
            break

    if active_baud is None:
        print(f"[WARN] No 0xC0/0xC1 response during probe; falling back to {fallback_baud} baud.")
        active_baud = fallback_baud
    else:
        print(f"[OK] Detected config UART at {active_baud} baud (current: {fmt_hex(initial_params)})")

    with open_uart(port, active_baud) as ser:
        print(f"[WRITE @ {active_baud}] TX: {fmt_hex(config_frame)}")
        ser.write(config_frame)
        ser.flush()
        write_rx = read_frame_with_gap(ser, first_byte_timeout=0.5, inter_byte_gap=0.05)
        print(f"[WRITE RX] {fmt_hex(write_rx) if write_rx else '<timeout/no echo>'}")

        time.sleep(0.15)
        ser.reset_input_buffer()

        print(f"[CONFIRM @ {active_baud}] TX: {fmt_hex(READ_CMD)}")
        ser.write(READ_CMD)
        ser.flush()
        confirm_rx = read_frame_with_gap(ser, first_byte_timeout=0.5, inter_byte_gap=0.05)
        print(f"[CONFIRM RX] {fmt_hex(confirm_rx) if confirm_rx else '<timeout>'}")

        if len(confirm_rx) >= 6 and confirm_rx[0] in (0xC0, 0xC1):
            if confirm_rx[1:6] == config_frame[1:6]:
                print("[SUCCESS] E28 configuration confirmed and matches Teensy frame.")
                return True
            print("[WARN] E28 replied with config header, but bytes 1..5 differ from requested frame.")
            return False

        print("[FAIL] Invalid or missing confirmation frame.")
        return False


def main() -> None:
    parser = argparse.ArgumentParser(description="Configure E28-2G4T20SX dev board over USB-TTL.")
    parser.add_argument("--port", default="COM9", help="Serial port (default: COM9)")
    parser.add_argument("--config-baud", type=int, default=9600, help="Fallback/target UART baud (default: 9600)")
    parser.add_argument(
        "--frame",
        type=parse_hex_frame,
        default=DEFAULT_CONFIG_FRAME,
        help="6-byte E28 config frame (default: 0xC0 0x00 0x00 0x01 0x04 0x44)",
    )
    args = parser.parse_args()

    try:
        ok = configure_e28(args.port, args.frame, args.config_baud)
    except serial.SerialException as exc:
        print(f"[ERROR] Serial error on {args.port}: {exc}", file=sys.stderr)
        sys.exit(2)

    print("Reminder: Restore the mode jumper caps on the dev board for normal operation.")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()