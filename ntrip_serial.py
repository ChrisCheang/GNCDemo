import base64
import csv
import datetime
import math
import serial
import socket
import sys
import time

# --- CONFIGURATION PARAMETERS ---
SERIAL_PORT = "COM7"  # Update to your serial port
BAUD_RATE = 115200

NTRIP_CASTER = "www.geodetic.gov.hk"
NTRIP_PORT = 2101
MOUNTPOINT = "VRS32G"
USERNAME = "chrischeanghk"
PASSWORD = "hdbd6n"  # <--- INSERT YOUR EXACT SATREF PASSWORD HERE

# --- USER-CHANGEABLE RTK LOCK MODE ---
# Options:
#   "FLOAT_OR_FIXED" -> Locks baseline on first RTK Float (5) or RTK Fixed (4)
#   "FIXED_ONLY"     -> Locks baseline strictly on RTK Fixed (4) only
RTK_LOCK_MODE = "FLOAT_OR_FIXED"

# Default fallback GGA position until Teensy returns a live fix
CURRENT_GGA = "$GNGGA,133733.70,2218.478535,N,11415.591232,E,1,14,2.19,60.1,M,-0.7,M,,*5E\r\n"

# Baseline origin storage for NWU deviation calculation
origin_lat = None
origin_lon = None
origin_alt = None
baseline_locked = False

# Buffer to store all received GNGGA data for CSV export upon termination
gngga_log_buffer = []
session_timestamp = time.strftime("%Y%m%d_%H%M%S")
CSV_FILENAME = f"gngga_{session_timestamp}.csv"


def create_ntrip_request(caster, port, mountpoint, username, password):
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


def nmea_to_decimal(coord_str, direction):
    """Converts NMEA lat/lon string (DDMM.mmmm) to decimal degrees."""
    if not coord_str:
        return 0.0
    deg_len = 2 if direction in ["N", "S"] else 3
    degrees = float(coord_str[:deg_len])
    minutes = float(coord_str[deg_len:])
    decimal = degrees + (minutes / 60.0)
    if direction in ["S", "W"]:
        decimal = -decimal
    return decimal


def compute_nwu_deviation(lat, lon, alt, o_lat, o_lon, o_alt):
    """Computes North-West-Up (NWU) deviation in meters from origin coordinates."""
    R_EARTH = 6378137.0
    d_lat = math.radians(lat - o_lat)
    d_lon = math.radians(lon - o_lon)
    north = d_lat * R_EARTH
    east = d_lon * R_EARTH * math.cos(math.radians(o_lat))
    return north, -east, alt - o_alt


def parse_gga(line):
    """Extracts lat, lon, alt, and fix quality from a GNGGA sentence."""
    parts = line.split(",")
    if len(parts) < 10:
        return None
    try:
        fix_quality = int(parts[6]) if parts[6].isdigit() else 0
        lat = nmea_to_decimal(parts[2], parts[3])
        lon = nmea_to_decimal(parts[4], parts[5])
        alt = float(parts[9]) if parts[9] else 0.0
        return fix_quality, lat, lon, alt
    except (ValueError, IndexError):
        return None


def save_log_to_csv():
    """Saves accumulated GNGGA log buffer to a CSV file upon exit."""
    if not gngga_log_buffer:
        print("[INFO] No GNGGA data to save.")
        return

    print(
        f"[INFO] Saving {len(gngga_log_buffer)} GNGGA records to {CSV_FILENAME}..."
    )
    try:
        with open(CSV_FILENAME, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            # Write header
            writer.writerow(
                [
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
            )
            # Write data rows
            for row in gngga_log_buffer:
                writer.writerow(row)
        print(f"[INFO] Successfully exported log to {CSV_FILENAME}")
    except Exception as e:
        print(f"[ERROR] Failed to save CSV log: {e}")


def main():
    global CURRENT_GGA, origin_lat, origin_lon, origin_alt, baseline_locked

    # 1. Open Serial Connection to Teensy 4.1
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.05)
        print(f"[SERIAL] Successfully opened {SERIAL_PORT} at {BAUD_RATE} baud.")
    except Exception as e:
        print(f"[ERROR] Failed to open serial port {SERIAL_PORT}: {e}")
        sys.exit(1)

    # 2. Connect to SatRef NTRIP Caster
    print(f"[NTRIP] Connecting to {NTRIP_CASTER}:{NTRIP_PORT}/{MOUNTPOINT}...")
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5.0)
        sock.connect((NTRIP_CASTER, NTRIP_PORT))

        ntrip_req = create_ntrip_request(
            NTRIP_CASTER, NTRIP_PORT, MOUNTPOINT, USERNAME, PASSWORD
        )
        sock.sendall(ntrip_req)

        response = sock.recv(1024).decode("utf-8", errors="ignore")
        print(
            f"[NTRIP] Server Response Header:\n{response.strip()}\n"
            + "-" * 50
        )

        if "200 OK" not in response and "ICY 200 OK" not in response:
            print(
                "[ERROR] Failed to authorize or connect to SatRef NTRIP server. Check your password."
            )
            sock.close()
            ser.close()
            sys.exit(1)

        sock.settimeout(0.05)
        print(
            f"[NTRIP] Connected successfully! RTK Mode set to: [{RTK_LOCK_MODE}]\n"
        )

    except Exception as e:
        print(f"[ERROR] Socket error connecting to NTRIP Caster: {e}")
        ser.close()
        sys.exit(1)

    # 3. Main Dual-Direction Transfer Loop
    last_gga_sent_time = 0

    try:
        while True:
            # A. Read incoming NTRIP RTCM3 data -> Forward over serial to Teensy
            try:
                data = sock.recv(2048)
                if data:
                    ser.write(data)
                    print(
                        f"[NTRIP -> SERIAL TX] Forwarded {len(data)} RTCM3 bytes",
                        end="\r",
                    )
            except socket.timeout:
                pass

            # B. Read incoming lines from Teensy serial -> Process GNGGA
            while ser.in_waiting > 0:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if line:
                    if "$GNGGA" in line or "$GPGGA" in line:
                        CURRENT_GGA = line + "\r\n"
                        sys_time = (
                            datetime.datetime.now()
                            .strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                        )
                        parsed = parse_gga(line)

                        if parsed:
                            fix_quality, lat, lon, alt = parsed
                            n_dev, w_dev, u_dev = "", "", ""

                            # Determine qualification condition based on RTK_LOCK_MODE variable
                            if RTK_LOCK_MODE == "FIXED_ONLY":
                                lock_condition = fix_quality == 4
                            else:  # "FLOAT_OR_FIXED"
                                lock_condition = fix_quality in [4, 5]

                            if lock_condition:
                                if not baseline_locked:
                                    origin_lat = lat
                                    origin_lon = lon
                                    origin_alt = alt
                                    baseline_locked = True
                                    status_str = (
                                        "RTK FIXED"
                                        if fix_quality == 4
                                        else "RTK FLOAT"
                                    )
                                    print(
                                        f"\n[BASELINE LOCKED ({status_str})] Origin Logged -> Lat: {lat:.7f}, Lon: {lon:.7f}, Alt: {alt:.2f}m"
                                    )
                                else:
                                    n_dev, w_dev, u_dev = compute_nwu_deviation(
                                        lat,
                                        lon,
                                        alt,
                                        origin_lat,
                                        origin_lon,
                                        origin_alt,
                                    )
                                    print(
                                        f"[NWU DEVIATION] North: {n_dev:+6.3f}m | West: {w_dev:+6.3f}m | Up: {u_dev:+6.3f}m"
                                    )
                            else:
                                print(f"[SERIAL RX GNGGA] {line}")

                            # Append record to CSV log buffer
                            gngga_log_buffer.append(
                                [
                                    sys_time,
                                    line,
                                    fix_quality,
                                    lat,
                                    lon,
                                    alt,
                                    n_dev,
                                    w_dev,
                                    u_dev,
                                ]
                            )

            # C. Periodically send NMEA GGA position back to SatRef Caster (every 1.0 second)
            current_time = time.time()
            if current_time - last_gga_sent_time >= 1.0:
                sock.sendall(CURRENT_GGA.encode("ascii"))
                print(
                    f"\n[NTRIP TX GGA] Sent position to Caster: {CURRENT_GGA.strip()}"
                )
                last_gga_sent_time = current_time

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n[INFO] Exiting script cleanly...")
    finally:
        save_log_to_csv()
        sock.close()
        ser.close()
        print("[INFO] Serial port and socket closed.")


if __name__ == "__main__":
    main()