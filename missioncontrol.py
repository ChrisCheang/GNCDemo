#!/usr/bin/env python3
"""Mission Control GUI & SatRef NTRIP/E28 Bridge (based on ntrip_e28dev.py)."""

import argparse
import base64
from datetime import datetime
import signal
import socket
import sys
import time

import serial
from serial.tools import list_ports
from PyQt5 import QtCore, QtWidgets

# --- CONFIGURATION PARAMETERS ---
DEFAULT_PORT = "COM9"
BAUD_RATE = 57600

EXPECTED_FRAME = bytes([0xC0, 0x00, 0x00, 0x25, 0x18, 0x04])
READ_CMD = bytes([0xC1, 0xC1, 0xC1])

NTRIP_CASTER = "www.geodetic.gov.hk"
NTRIP_PORT = 2101
MOUNTPOINT = "VRS32G"
USERNAME = "chrischeanghk"
PASSWORD = "hdbd6n"

# Default fallback GGA position until Teensy returns a live fix over E28
CURRENT_GGA = "$GNGGA,133733.70,2218.478535,N,11415.591232,E,1,14,2.19,60.1,M,-0.7,M,,*5E\r\n"

DATETIME_INTERVAL_STATE_1_S = 5.0
NTRIP_MIN_INTERVAL_S = 1.0

STATE_NAMES = {
    1: "1: STARTUP",
    2: "2: PREFLIGHT",
    3: "3: FLIGHT",
    4: "4: POSTFLIGHT",
}


def fmt_hex(data: bytes) -> str:
    return " ".join(f"0x{b:02X}" for b in data)


def select_port(requested: str | None) -> str:
    ports = list(list_ports.comports())
    if requested:
        return requested
    if not ports:
        return DEFAULT_PORT
    if len(ports) == 1:
        print(f"[SERIAL] Auto-selected {ports[0].device} ({ports[0].description})", flush=True)
        return ports[0].device

    print("Available COM ports:", flush=True)
    for idx, p in enumerate(ports, start=1):
        print(f"  {idx}. {p.device} — {p.description}", flush=True)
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
        print(f"[ABORT] {reason} (non-interactive stdin; exiting).", flush=True)
        sys.exit(2)
    resp = input(f"{reason} Press Enter to continue in transparent mode, or 'q' to quit: ").strip().lower()
    if resp in ("q", "quit", "exit"):
        print("[INFO] Aborted by user.", flush=True)
        sys.exit(2)


def query_and_verify_e28(port: str, baud: int, expected: bytes) -> None:
    print(f"[E28 CFG] Querying {port} @ {baud} 8N1...", flush=True)
    with open_e28_serial(port, baud, timeout=0.25) as ser:
        ser.write(READ_CMD)
        ser.flush()
        rx = read_gap_frame(ser, first_timeout=0.5, gap=0.05)

    if not rx:
        print("[E28 CFG] No 0xC1 response (board may already be in Normal/Transparent mode).", flush=True)
        prompt_continue_or_abort("[WARN] Could not confirm E28 config.")
        return

    print(f"[E28 CFG] Raw read: {fmt_hex(rx)}", flush=True)
    if len(rx) >= 6:
        cmd, head, addh, addl, chan, opt = rx[:6]
        print(
            f"[E28 CFG] CMD=0x{cmd:02X} HEAD=0x{head:02X} ADDH=0x{addh:02X} "
            f"ADDL=0x{addl:02X} CHAN=0x{chan:02X} OPT=0x{opt:02X}",
            flush=True,
        )

    matches = len(rx) >= 6 and rx[0] in (0xC0, 0xC1) and rx[1:6] == expected[1:6]
    if matches:
        print(f"[E28 CFG] MATCH: YES ({fmt_hex(expected[1:6])})", flush=True)
    else:
        got = fmt_hex(rx[1:6]) if len(rx) >= 6 else "<short>"
        print(f"[E28 CFG] MATCH: NO (expected {fmt_hex(expected[1:6])}, got {got})", flush=True)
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


def connect_ntrip() -> socket.socket | None:
    print(f"[NTRIP] Connecting to {NTRIP_CASTER}:{NTRIP_PORT}/{MOUNTPOINT}...", flush=True)
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.connect((NTRIP_CASTER, NTRIP_PORT))
        sock.settimeout(0.1)

        ntrip_req = create_ntrip_request(NTRIP_CASTER, NTRIP_PORT, MOUNTPOINT, USERNAME, PASSWORD)
        sock.sendall(ntrip_req)

        response = sock.recv(1024).decode("utf-8", errors="ignore")
        print(f"[NTRIP] Server Response Header:\n{response.strip()}\n" + "-" * 50, flush=True)
        if "200 OK" not in response and "ICY 200 OK" not in response:
            print("[ERROR] Failed to authorize or connect to SatRef NTRIP server.", flush=True)
            sock.close()
            return None

        print("[NTRIP] Connected successfully! Streaming RTCM3 corrections over E28...\n", flush=True)
        return sock
    except Exception as e:
        print(f"[ERROR] Socket error connecting to NTRIP Caster: {e}", flush=True)
        return None


class MissionControlWindow(QtWidgets.QMainWindow):
    def __init__(self, ser: serial.Serial, sock: socket.socket, start_dt: str):
        super().__init__()
        self.ser = ser
        self.sock = sock
        self.start_dt = start_dt
        self.rx_line_buf = bytearray()
        self.current_state = 1
        self.datetime_acked = False
        self.last_dt_tx = 0.0
        self.last_gga_sent_time = 0.0
        self.last_ntrip_summary_tx = time.monotonic()
        self.ntrip_tx_bytes_window = 0
        self.ntrip_tx_pkts_window = 0
        self.killed = False

        self.setWindowTitle("Mission Control (E28 Lite Telemetry & NTRIP Bridge)")
        self.resize(1380, 820)
        self._init_ui()

        self._send_datetime()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(5)

    def _init_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)

        btn_row = QtWidgets.QHBoxLayout()
        self.btn_liftoff = QtWidgets.QPushButton("AUTHORIZE FLIGHT (State 2 -> 3)")
        self.btn_liftoff.setMinimumHeight(130)
        self.btn_liftoff.setStyleSheet("font-size: 48px; font-weight: bold; background-color: #1b7f4b; color: white;")
        self.btn_liftoff.clicked.connect(self.send_liftoff)

        self.btn_kill = QtWidgets.QPushButton("KILLSWITCH")
        self.btn_kill.setMinimumHeight(130)
        self.btn_kill.setStyleSheet("font-size: 48px; font-weight: bold; background-color: #b5172b; color: white;")
        self.btn_kill.clicked.connect(self.send_kill)

        btn_row.addWidget(self.btn_liftoff, stretch=2)
        btn_row.addWidget(self.btn_kill, stretch=1)
        layout.addLayout(btn_row)

        self.lbl_dt = QtWidgets.QLabel(f"Start Datetime: {self.start_dt}")
        self.lbl_state = QtWidgets.QLabel("State: 1: STARTUP")
        self.lbl_fix = QtWidgets.QLabel("GPS Fix: --")
        self.lbl_sats = QtWidgets.QLabel("Satellites: --")
        self.lbl_imu_mode = QtWidgets.QLabel("IMU Mode: --")
        self.lbl_mag_acc = QtWidgets.QLabel("Mag Acc: --")
        self.lbl_quat_acc_deg = QtWidgets.QLabel("Quat Acc: --")
        self.lbl_ntrip = QtWidgets.QLabel("NTRIP -> Teensy (E28): --")

        for lbl in (
            self.lbl_dt,
            self.lbl_state,
            self.lbl_fix,
            self.lbl_sats,
            self.lbl_imu_mode,
            self.lbl_mag_acc,
            self.lbl_quat_acc_deg,
            self.lbl_ntrip,
        ):
            lbl.setStyleSheet("font-size: 54px; font-weight: bold;")
            layout.addWidget(lbl)

    def _send_datetime(self):
        if self.datetime_acked:
            return
        msg = f"CMD:DATETIME:{self.start_dt}\n".encode("ascii")
        self.ser.write(msg)
        self.ser.flush()
        self.last_dt_tx = time.monotonic()
        print(f"[CMD TX] CMD:DATETIME:{self.start_dt}", flush=True)

    def send_liftoff(self):
        if self.killed:
            return
        self.ser.write(b"CMD:LIFTOFF\n")
        self.ser.flush()
        print("[CMD TX] CMD:LIFTOFF", flush=True)

    def send_kill(self):
        self.killed = True
        self.ser.write(b"CMD:KILL\n")
        self.ser.flush()
        print("[CMD TX] CMD:KILL", flush=True)

    def _poll(self):
        global CURRENT_GGA
        now = time.monotonic()

        rtcm_forwarded = False
        try:
            data = self.sock.recv(2048)
            if data:
                self.ser.write(data)
                self.ser.flush()
                rtcm_forwarded = True
                self.ntrip_tx_bytes_window += len(data)
                self.ntrip_tx_pkts_window += 1
                print(f"[NTRIP -> E28 TX] Forwarded {len(data)} RTCM3 correction bytes", flush=True)
        except socket.timeout:
            pass
        except BlockingIOError:
            pass
        except OSError as e:
            print(f"[NTRIP WARN] Socket recv error: {e}", flush=True)

        if (
            self.current_state == 1
            and not self.datetime_acked
            and (now - self.last_dt_tx) >= DATETIME_INTERVAL_STATE_1_S
        ):
            self._send_datetime()

        if (now - self.last_gga_sent_time) >= NTRIP_MIN_INTERVAL_S:
            try:
                self.sock.sendall(CURRENT_GGA.encode("ascii"))
                self.last_gga_sent_time = now
                print(f"[NTRIP TX GGA] Sent position to Caster: {CURRENT_GGA.strip()}", flush=True)
            except OSError as e:
                print(f"[NTRIP WARN] GGA send failed: {e}", flush=True)

        if (now - self.last_ntrip_summary_tx) >= NTRIP_MIN_INTERVAL_S:
            if self.ntrip_tx_pkts_window > 0:
                self.lbl_ntrip.setText(f"NTRIP -> Teensy (E28): TX {self.ntrip_tx_bytes_window} B/s")
            else:
                self.lbl_ntrip.setText("NTRIP -> Teensy (E28): CONNECTED")
            self.ntrip_tx_bytes_window = 0
            self.ntrip_tx_pkts_window = 0
            self.last_ntrip_summary_tx = now

        if not rtcm_forwarded:
            waiting = self.ser.in_waiting
            if waiting > 0:
                chunk = self.ser.read(waiting)
                for b in chunk:
                    if b == 0x0A:
                        line = bytes(self.rx_line_buf).decode("ascii", errors="ignore").strip()
                        self.rx_line_buf.clear()
                        self._handle_line(line)
                    elif b != 0x0D:
                        self.rx_line_buf.append(b)
                        if len(self.rx_line_buf) > 256:
                            self.rx_line_buf.clear()

    def _handle_line(self, line: str):
        global CURRENT_GGA

        if line.startswith("ACK:DATETIME:"):
            acked_dt = line[len("ACK:DATETIME:"):]
            if not self.datetime_acked:
                self.datetime_acked = True
                print(f"[CMD RX] Datetime confirmed by FC ({acked_dt}); stopping datetime TX.", flush=True)
            return

        if "$GNGGA" in line or "$GPGGA" in line:
            start = line.find("$GNGGA")
            if start == -1:
                start = line.find("$GPGGA")
            gga = line[start:].strip()
            CURRENT_GGA = gga + "\r\n"

            body = gga.split("*", 1)[0]
            parts = body.split(",")
            if len(parts) >= 8:
                fix_str = parts[6].strip()
                sats_str = parts[7].strip()
                if fix_str:
                    self.lbl_fix.setText(f"GPS Fix: {fix_str}")
                if sats_str:
                    self.lbl_sats.setText(f"Satellites: {sats_str}")

            print(f"[E28 RX GNGGA] {gga}", flush=True)
            return

        if line.startswith("IMU,"):
            parts = line.split(",")
            if len(parts) >= 4:
                imu_mode = parts[1].strip()
                mag_acc = parts[2].strip()
                quat_acc_deg = parts[3].strip()
                if imu_mode:
                    self.lbl_imu_mode.setText(f"IMU Mode: {imu_mode}")
                if mag_acc:
                    self.lbl_mag_acc.setText(f"Mag Acc: {mag_acc}")
                if quat_acc_deg:
                    self.lbl_quat_acc_deg.setText(f"Quat Acc: {quat_acc_deg} deg")
                print(f"[E28 RX IMU] mode={imu_mode} mag_acc={mag_acc} quat_acc_deg={quat_acc_deg}", flush=True)
            return

        if line.startswith("STATE,"):
            parts = line.split(",")
            if len(parts) >= 2:
                try:
                    state_val = int(float(parts[1]))
                except ValueError:
                    return
                self.current_state = state_val
                state_str = STATE_NAMES.get(state_val, str(state_val))
                self.lbl_state.setText(f"State: {state_str}")
                print(f"[E28 RX] state={state_str}", flush=True)


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)

    parser = argparse.ArgumentParser(description="Mission Control GUI over E28 + NTRIP.")
    parser.add_argument("--port", default=None)
    parser.add_argument("--baud", type=int, default=BAUD_RATE)
    parser.add_argument("--skip-cfg-check", action="store_true")
    args = parser.parse_args()

    serial_port = select_port(args.port)
    if not args.skip_cfg_check:
        try:
            query_and_verify_e28(serial_port, args.baud, EXPECTED_FRAME)
        except serial.SerialException as e:
            print(f"[ERROR] Failed to query E28 on {serial_port}: {e}", flush=True)
            sys.exit(1)

    ser = open_e28_serial(serial_port, args.baud, timeout=0.05)
    print(f"[E28 SERIAL] Opened {serial_port} at {args.baud} 8N1.", flush=True)

    sock = connect_ntrip()
    if sock is None:
        ser.close()
        sys.exit(1)

    start_dt = datetime.now().strftime("%Y%m%d_%H%M%S")

    app = QtWidgets.QApplication(sys.argv)
    win = MissionControlWindow(ser=ser, sock=sock, start_dt=start_dt)
    win.show()

    signal.signal(signal.SIGINT, lambda s, f: app.quit())
    try:
        app.exec_()
    finally:
        if sock is not None:
            sock.close()
        if ser is not None and ser.is_open:
            ser.close()


if __name__ == "__main__":
    main()