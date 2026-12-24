#!/usr/bin/env python3
"""Bridge SatRef NTRIP RTCM3 corrections and GNGGA telemetry over E28-2G4T20SX (57600 8N1)."""

import argparse
import base64
import csv
from datetime import datetime
import math
import socket
import sys
import time
import serial
from serial.tools import list_ports

# --- CONFIGURATION PARAMETERS ---
DEFAULT_PORT = "COM10"
BAUD_RATE = 57600

EXPECTED_FRAME = bytes([0xC0, 0x00, 0x00, 0x2E, 0x18, 0x04])
READ_CMD = bytes([0xC1, 0xC1, 0xC1])

NTRIP_CASTER = "www.geodetic.gov.hk"
NTRIP_PORT = 2101
MOUNTPOINT = "VRS32G"
USERNAME = "chrischeanghk"
PASSWORD = "hdbd6n"

# Default fallback GGA position until Teensy returns a live fix over E28
CURRENT_GGA = "$GNGGA,133733.70,2218.478535,N,11415.591232,E,1,14,2.19,60.1,M,-0.7,M,,*5E\r\n"

CSV_COLUMNS = [
    "System_Timestamp",
    "Raw_GNGGA",
    "Fix_Quality",
    "Latitude",
    "Longitude",
    "Altitude_m",
    "North_Dev_m",
    "West_Dev_m",
    "Up_Dev_m",
]

EARTH_RADIUS_M = 6378137.0


def fmt_hex(data: bytes) -> str:
    return " ".join(f"0x{b:02X}" for b in data)


def select_port(requested: str | None) -> str:
    ports = list(list_ports.comports())
    if requested:
        return requested
    if not ports:
        return DEFAULT_PORT
    if len(ports) == 1:
        print(f"[SERIAL] Auto-selected {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("Available COM ports:")
    for idx, p in enumerate(ports, start=1):
        print(f"  {idx}. {p.device} — {p.description}")
    choice = input(f"Select port [1-{len(ports)}] or COM name (default {DEFAULT_PORT}): ").strip()
    if not choice:
        return DEFAULT_PORT
    if choice.isdigit() and 1 <= int(choice) <= len(ports):
        return ports[int(choice) - 1].device
    return choice


def open_e28_serial(port: str, baud: int, timeout: float = 0.05) -> serial.Serial:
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
    time.sleep(0.15)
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
        print(f"[ABORT] {reason} (non-interactive stdin; exiting).")
        sys.exit(2)
    resp = input(f"{reason} Press Enter to continue in transparent mode, or 'q' to quit: ").strip().lower()
    if resp in ("q", "quit", "exit"):
        print("[INFO] Aborted by user.")
        sys.exit(2)


def query_and_verify_e28(port: str, baud: int, expected: bytes) -> None:
    print(f"[E28 CFG] Querying {port} @ {baud} 8N1...")
    with open_e28_serial(port, baud, timeout=0.25) as ser:
        ser.write(READ_CMD)
        ser.flush()
        rx = read_gap_frame(ser, first_timeout=0.5, gap=0.05)

    if not rx:
        print("[E28 CFG] No 0xC1 response (board may already be in Normal/Transparent mode).")
        prompt_continue_or_abort("[WARN] Could not confirm E28 config.")
        return

    print(f"[E28 CFG] Raw read: {fmt_hex(rx)}")
    if len(rx) >= 6:
        cmd, head, addh, addl, chan, opt = rx[:6]
        print(
            f"[E28 CFG] CMD=0x{cmd:02X} HEAD=0x{head:02X} ADDH=0x{addh:02X} "
            f"ADDL=0x{addl:02X} CHAN=0x{chan:02X} OPT=0x{opt:02X}"
        )

    matches = len(rx) >= 6 and rx[0] in (0xC0, 0xC1) and rx[1:6] == expected[1:6]
    if matches:
        print(f"[E28 CFG] MATCH: YES ({fmt_hex(expected[1:6])})")
    else:
        got = fmt_hex(rx[1:6]) if len(rx) >= 6 else "<short>"
        print(f"[E28 CFG] MATCH: NO (expected {fmt_hex(expected[1:6])}, got {got})")
        prompt_continue_or_abort("[WARN] E28 configuration mismatch.")


def create_ntrip_request(caster: str, port: int, mountpoint: str, username: str, password: str) -> bytes:
    """Builds the HTTP NTRIP v2 GET request with strict ASCII Basic Auth."""
    auth_str = f"{username}:{password}"
    auth_bytes = base64.b64encode(auth_str.encode("ascii")).decode("ascii")

    request = (
        f"GET /{mountpoint} HTTP/1.1\r\n"
        f"Host: {caster}:{port}\r\n"
        f"User-Agent: NTRIP PythonClient/1.0\r\n"
        f"Authorization: Basic {auth_bytes}\r\n"
        f"Ntrip-Version: Ntrip/2.0\r\n"
        f"Connection: close\r\n\r\n"
    )
    return request.encode("ascii")


def _nmea_to_deg(field: str, hemi: str) -> float | None:
    if not field or hemi not in ("N", "S", "E", "W"):
        return None
    try:
        val = float(field)
    except ValueError:
        return None
    deg = int(val // 100)
    minutes = val - deg * 100
    dec = deg + minutes / 60.0
    if hemi in ("S", "W"):
        dec = -dec
    return dec


def parse_gga_sentence(sentence: str) -> dict | None:
    """Parse NMEA GNGGA/GPGGA sentence into fields matching gngga_*.csv."""
    body = sentence.split("*", 1)[0].strip()
    parts = body.split(",")
    if len(parts) < 10 or parts[0] not in ("$GNGGA", "$GPGGA"):
        return None

    fix_q = parts[6].strip()
    lat = _nmea_to_deg(parts[2].strip(), parts[3].strip())
    lon = _nmea_to_deg(parts[4].strip(), parts[5].strip())
    try:
        alt = float(parts[9].strip()) if parts[9].strip() else None
    except ValueError:
        alt = None

    return {
        "fix_quality": fix_q,
        "lat": lat,
        "lon": lon,
        "alt": alt,
    }


def build_track_row(sentence: str, origin: tuple[float, float, float | None] | None) -> tuple[dict, tuple[float, float, float | None] | None]:
    ts_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    parsed = parse_gga_sentence(sentence)
    if parsed is None:
        row = {
            "System_Timestamp": ts_str,
            "Raw_GNGGA": sentence,
            "Fix_Quality": "",
            "Latitude": "",
            "Longitude": "",
            "Altitude_m": "",
            "North_Dev_m": "",
            "West_Dev_m": "",
            "Up_Dev_m": "",
        }
        return row, origin

    lat, lon, alt = parsed["lat"], parsed["lon"], parsed["alt"]
    north_dev = ""
    west_dev = ""
    up_dev = ""

    if lat is not None and lon is not None:
        if origin is None:
            origin = (lat, lon, alt)
            north_dev = "0.0"
            west_dev = "0.0"
            up_dev = "0.0" if alt is not None else ""
        else:
            lat0, lon0, alt0 = origin
            d_lat = math.radians(lat - lat0)
            d_lon = math.radians(lon - lon0)
            north_dev = str(d_lat * EARTH_RADIUS_M)
            west_dev = str(-(d_lon * EARTH_RADIUS_M * math.cos(math.radians(lat0))))
            if alt is not None and alt0 is not None:
                up_dev = str(alt - alt0)

    row = {
        "System_Timestamp": ts_str,
        "Raw_GNGGA": sentence,
        "Fix_Quality": parsed["fix_quality"],
        "Latitude": "" if lat is None else repr(lat),
        "Longitude": "" if lon is None else repr(lon),
        "Altitude_m": "" if alt is None else str(alt),
        "North_Dev_m": north_dev,
        "West_Dev_m": west_dev,
        "Up_Dev_m": up_dev,
    }
    return row, origin


def prompt_save_track_csv(rows: list[dict]) -> None:
    if not rows:
        print("[CSV] No GNGGA sentences recorded during this session; nothing to save.")
        return

    if not sys.stdin.isatty():
        default_name = f"gngga_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        with open(default_name, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
        print(f"[CSV] Non-interactive exit: saved {len(rows)} rows to {default_name}")
        return

    ans = input(f"\n[CSV] Save entire GNGGA track ({len(rows)} rows) to CSV? [Y/n]: ").strip().lower()
    if ans in ("n", "no"):
        print("[CSV] Discarded GNGGA track.")
        return

    default_name = f"gngga_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    custom = input(f"[CSV] Filename [default: {default_name}]: ").strip()
    out_path = custom if custom else default_name
    if not out_path.lower().endswith(".csv"):
        out_path += ".csv"

    with open(out_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"[CSV] Saved {len(rows)} GNGGA records to {out_path}")


def main() -> None:
    global CURRENT_GGA

    parser = argparse.ArgumentParser(description="NTRIP client over two-way E28 transparent link.")
    parser.add_argument("--port", default=None, help=f"E28 COM port (default: interactive/auto, fallback {DEFAULT_PORT})")
    parser.add_argument("--baud", type=int, default=BAUD_RATE, help=f"E28 UART baud (default: {BAUD_RATE})")
    parser.add_argument("--skip-cfg-check", action="store_true", help="Skip initial 0xC1 E28 query")
    args = parser.parse_args()

    serial_port = select_port(args.port)

    if not args.skip_cfg_check:
        try:
            query_and_verify_e28(serial_port, args.baud, EXPECTED_FRAME)
        except serial.SerialException as e:
            print(f"[ERROR] Failed to query E28 on {serial_port}: {e}")
            sys.exit(1)

    ser = None
    sock = None
    track_rows: list[dict] = []
    origin_lla: tuple[float, float, float | None] | None = None

    # 1. Open E28 UART Connection (Transparent Mode)
    try:
        ser = open_e28_serial(serial_port, args.baud, timeout=0.05)
        print(f"[E28 SERIAL] Successfully opened {serial_port} at {args.baud} 8N1.")
    except Exception as e:
        print(f"[ERROR] Failed to open serial port {serial_port}: {e}")
        sys.exit(1)

    # 2. Connect to SatRef NTRIP Caster
    print(f"[NTRIP] Connecting to {NTRIP_CASTER}:{NTRIP_PORT}/{MOUNTPOINT}...")
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.connect((NTRIP_CASTER, NTRIP_PORT))
        sock.settimeout(0.1)

        ntrip_req = create_ntrip_request(
            NTRIP_CASTER, NTRIP_PORT, MOUNTPOINT, USERNAME, PASSWORD
        )
        sock.sendall(ntrip_req)

        response = sock.recv(1024).decode("utf-8", errors="ignore")
        print(f"[NTRIP] Server Response Header:\n{response.strip()}\n" + "-" * 50)

        if "200 OK" not in response and "ICY 200 OK" not in response:
            print("[ERROR] Failed to authorize or connect to SatRef NTRIP server. Check your password.")
            sock.close()
            ser.close()
            sys.exit(1)

        print("[NTRIP] Connected successfully! Streaming RTCM3 corrections over E28...\n")

    except Exception as e:
        print(f"[ERROR] Socket error connecting to NTRIP Caster: {e}")
        ser.close()
        sys.exit(1)

    # 3. Main Dual-Direction Transfer Loop
    last_gga_sent_time = 0.0
    rx_line_buf = bytearray()

    try:
        while True:
            # A. Read incoming NTRIP RTCM3 data from socket -> Forward over E28 OTA to Teensy
            try:
                data = sock.recv(2048)
                if data:
                    ser.write(data)
                    ser.flush()
                    print(f"[NTRIP -> E28 TX] Forwarded {len(data)} RTCM3 correction bytes")
            except socket.timeout:
                pass

            # B. Read incoming bytes from E28 OTA -> Extract & log GNGGA/GPGGA sentences
            waiting = ser.in_waiting
            if waiting > 0:
                chunk = ser.read(waiting)
                for b in chunk:
                    if b == 0x0A:  # '\n'
                        line = bytes(rx_line_buf).decode("ascii", errors="ignore").strip()
                        rx_line_buf.clear()
                        if "$GNGGA" in line or "$GPGGA" in line:
                            start = line.find("$GNGGA")
                            if start == -1:
                                start = line.find("$GPGGA")
                            gga = line[start:].strip()
                            CURRENT_GGA = gga + "\r\n"
                            row, origin_lla = build_track_row(gga, origin_lla)
                            track_rows.append(row)
                            print(f"[E28 RX GNGGA] {gga}")
                    elif b != 0x0D:
                        rx_line_buf.append(b)
                        if len(rx_line_buf) > 256:
                            rx_line_buf.clear()

            # C. Periodically send NMEA GGA position back to SatRef Caster (every 1.0 second)
            current_time = time.monotonic()
            if current_time - last_gga_sent_time >= 1.0:
                sock.sendall(CURRENT_GGA.encode("ascii"))
                print(f"[NTRIP TX GGA] Sent position to Caster: {CURRENT_GGA.strip()}")
                last_gga_sent_time = current_time

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted by user (Ctrl+C)...")
    finally:
        if sock is not None:
            sock.close()
        if ser is not None and ser.is_open:
            ser.close()
        print("[INFO] E28 serial port and socket closed.")
        prompt_save_track_csv(track_rows)


if __name__ == "__main__":
    main()