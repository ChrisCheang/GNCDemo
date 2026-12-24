#!/usr/bin/env python3
"""Query E28 config (with Enter-to-continue on timeout) and run 2 Hz OTA TX."""

import argparse
from datetime import datetime
import sys
import time
import serial
from serial.tools import list_ports

DEFAULT_PORT = "COM10"
DEFAULT_BAUD = 57600
EXPECTED_FRAME = bytes([0xC0, 0x00, 0x00, 0x2E, 0x18, 0x04])
READ_CMD = bytes([0xC1, 0xC1, 0xC1])


def ts() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def fmt_hex(data: bytes) -> str:
    return " ".join(f"0x{b:02X}" for b in data)


def select_port(requested: str | None) -> str:
    ports = list(list_ports.comports())
    if requested:
        return requested
    if not ports:
        raise RuntimeError("No serial ports detected.")
    if len(ports) == 1:
        print(f"[{ts()}] Auto-selected {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("Available COM ports:")
    for i, p in enumerate(ports, start=1):
        print(f"  {i}. {p.device} — {p.description}")
    choice = input(f"Select port [1-{len(ports)}] or COM name (default {DEFAULT_PORT}): ").strip()
    if not choice:
        return DEFAULT_PORT
    if choice.isdigit() and 1 <= int(choice) <= len(ports):
        return ports[int(choice) - 1].device
    return choice


def open_serial(port: str, baud: int, timeout: float = 0.5) -> serial.Serial:
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=timeout,
        write_timeout=0.5,
        rtscts=False,
        dsrdtr=False,
    )
    ser.dtr = False
    ser.rts = False
    time.sleep(0.2)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser


def read_gap_frame(ser: serial.Serial, first_timeout: float = 0.5, gap: float = 0.05) -> bytes:
    deadline = time.monotonic() + first_timeout
    while ser.in_waiting == 0:
        if time.monotonic() >= deadline:
            return b""
        time.sleep(0.005)
    buf = bytearray()
    last_rx = time.monotonic()
    while True:
        n = ser.in_waiting
        if n > 0:
            buf.extend(ser.read(n))
            last_rx = time.monotonic()
        elif (time.monotonic() - last_rx) >= gap:
            break
        else:
            time.sleep(0.002)
    return bytes(buf)


def prompt_continue_or_abort(reason: str) -> None:
    if not sys.stdin.isatty():
        print(f"[{ts()}] [ABORT] {reason} (non-interactive stdin; exiting).")
        sys.exit(2)
    resp = input(f"[{ts()}] {reason} Press Enter to continue anyway, or type 'q' to quit: ").strip().lower()
    if resp in ("q", "quit", "exit"):
        print(f"[{ts()}] Aborted by user.")
        sys.exit(2)


def query_and_check_config(port: str, baud: int, expected: bytes) -> None:
    print(f"[{ts()}] Querying E28 config on {port} @ {baud} 8N1...")
    with open_serial(port, baud, timeout=0.25) as ser:
        ser.write(READ_CMD)
        ser.flush()
        rx = read_gap_frame(ser, first_timeout=0.5, gap=0.05)

    if not rx:
        print(f"[{ts()}] [CFG NONE] No response to 0xC1 query (board may not be in Config/Sleep mode).")
        prompt_continue_or_abort("No config response from E28.")
        return

    print(f"[{ts()}] [CFG READ] {fmt_hex(rx)}")
    if len(rx) >= 6:
        cmd, head, addh, addl, chan, opt = rx[:6]
        print(
            f"[{ts()}] [CFG PARSED] CMD=0x{cmd:02X} HEAD=0x{head:02X} "
            f"ADDH=0x{addh:02X} ADDL=0x{addl:02X} CHAN=0x{chan:02X} OPT=0x{opt:02X}"
        )

    matches = len(rx) >= 6 and rx[0] in (0xC0, 0xC1) and rx[1:6] == expected[1:6]
    if matches:
        print(f"[{ts()}] [CFG MATCH] YES — matches expected {fmt_hex(expected[1:6])}.")
    else:
        got_payload = fmt_hex(rx[1:6]) if len(rx) >= 6 else "<short>"
        print(f"[{ts()}] [CFG MATCH] NO — expected {fmt_hex(expected[1:6])}, got {got_payload}.")
        prompt_continue_or_abort("E28 configuration does not match expected.")


def main() -> None:
    parser = argparse.ArgumentParser(description="E28 OTA TX with config check and Enter-to-continue fallback.")
    parser.add_argument("--port", default=None, help=f"COM port (default: interactive/auto, fallback {DEFAULT_PORT})")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"UART baud (default: {DEFAULT_BAUD})")
    parser.add_argument("--rate-hz", type=float, default=2.0, help="Transmit rate in Hz (default: 2.0)")
    args = parser.parse_args()

    try:
        port = select_port(args.port)
        query_and_check_config(port, args.baud, EXPECTED_FRAME)

        period = 1.0 / args.rate_hz
        with open_serial(port, args.baud, timeout=1.0) as ser:
            print(f"[{ts()}] Transmitting on {port} @ {args.baud} 8N1 at {args.rate_hz:g} Hz (Ctrl+C to stop)...")
            counter = 1
            next_tx = time.monotonic()
            while True:
                ser.write(f"{counter}\r\n".encode("utf-8"))
                ser.flush()
                print(f"[{ts()}] TX -> {counter}")
                counter += 1
                next_tx += period
                delay = next_tx - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_tx = time.monotonic()
    except (serial.SerialException, RuntimeError) as exc:
        print(f"[{ts()}] [ERROR] {exc}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print(f"\n[{ts()}] Stopped.")


if __name__ == "__main__":
    main()