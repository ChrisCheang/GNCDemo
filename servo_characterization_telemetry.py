import sys
import serial
import numpy as np
import pandas as pd
from datetime import datetime
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# CSV Column Header Definitions matching the servo characterization serial stream order
COLUMN_NAMES = [
    "loop_ms",
    "t_s",
    "pitch_us",
    "yaw_us",
    "cmd_x_deg",
    "cmd_y_deg",
    "qw",
    "qx",
    "qy",
    "qz",
    "pitch_deg",
    "yaw_deg",
    "roll_deg",
    "wx_rad_s",
    "wy_rad_s",
    "wz_rad_s",
]


def compute_nwu_xy_angles_deg(df: pd.DataFrame):
    """Computes baseline-referenced, sign-aligned NWU angles around +Y and +X from quaternions."""
    qw = df["qw"].to_numpy(dtype=float)
    qx = df["qx"].to_numpy(dtype=float)
    qy = df["qy"].to_numpy(dtype=float)
    qz = df["qz"].to_numpy(dtype=float)
    t_s = df["t_s"].to_numpy(dtype=float)

    norm = np.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    valid = norm > 1e-9
    qw = np.where(valid, qw / np.where(valid, norm, 1.0), 1.0)
    qx = np.where(valid, qx / np.where(valid, norm, 1.0), 0.0)
    qy = np.where(valid, qy / np.where(valid, norm, 1.0), 0.0)
    qz = np.where(valid, qz / np.where(valid, norm, 1.0), 0.0)

    # Rotation around +x (North/Forward) in NWU, sign-aligned with commanded step
    sin_x = 2.0 * (qw * qx + qy * qz)
    cos_x = 1.0 - 2.0 * (qx * qx + qy * qy)
    yaw_x_deg = -np.degrees(np.arctan2(sin_x, cos_x))

    # Rotation around +y (West/Left) in NWU, sign-aligned with commanded step
    sin_y = np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0)
    pitch_y_deg = -np.degrees(np.arcsin(sin_y))

    if len(t_s) > 0:
        baseline_mask = (t_s >= 0.5) & (t_s < 2.0)
        if not np.any(baseline_mask):
            baseline_mask = t_s < 2.0
        if np.any(baseline_mask):
            pitch_y_deg = pitch_y_deg - np.mean(pitch_y_deg[baseline_mask])
            yaw_x_deg = yaw_x_deg - np.mean(yaw_x_deg[baseline_mask])
        else:
            pitch_y_deg = pitch_y_deg - pitch_y_deg[0]
            yaw_x_deg = yaw_x_deg - yaw_x_deg[0]

    return pitch_y_deg, yaw_x_deg


class ServoCharacterizationTelemetryGUI(QtWidgets.QMainWindow):
    def __init__(self, serial_port="COM7", baud_rate=115200):
        super().__init__()
        self.setWindowTitle("Servo Characterization Telemetry Monitor")
        self.resize(1300, 850)

        self.serial_port = serial_port
        self.baud_rate = baud_rate
        self.ser = None

        self.data_df = pd.DataFrame(columns=COLUMN_NAMES)
        self.full_log_df = pd.DataFrame(columns=COLUMN_NAMES)

        self._init_ui()

        if self.serial_port:
            try:
                self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.05)
                self.timer = QtCore.QTimer()
                self.timer.timeout.connect(self._read_serial_data)
                self.timer.start(20)  # 50 Hz UI update rate
            except Exception as e:
                print(f"[ERROR] Failed to open serial port {self.serial_port}: {e}")

    def _init_ui(self):
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QVBoxLayout(central_widget)

        pg.setConfigOptions(antialias=True)

        # Graph 1: Angle around +Y (Pitch) - Actual vs. Commanded Step
        self.plot_pitch = pg.PlotWidget(title="Angle around +Y / Pitch (Actual vs. Commanded)")
        self.plot_pitch.addLegend()
        self.plot_pitch.setLabel("left", "Angle", units="deg")
        self.plot_pitch.setLabel("bottom", "Time", units="s")
        self.plot_pitch.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pitch.getAxis("left").setGrid(100)
        self.plot_pitch.getAxis("bottom").setGrid(100)

        self.curve_pitch_actual = self.plot_pitch.plot(
            pen=pg.mkPen("r", width=1.8), name="Actual +Y (Pitch)"
        )
        self.curve_pitch_cmd = self.plot_pitch.plot(
            pen=pg.mkPen("y", style=QtCore.Qt.DotLine, width=1.8), name="Commanded Y"
        )
        main_layout.addWidget(self.plot_pitch)

        # Graph 2: Angle around +X (Yaw) - Actual vs. Commanded Step
        self.plot_yaw = pg.PlotWidget(title="Angle around +X / Yaw (Actual vs. Commanded)")
        self.plot_yaw.addLegend()
        self.plot_yaw.setLabel("left", "Angle", units="deg")
        self.plot_yaw.setLabel("bottom", "Time", units="s")
        self.plot_yaw.showGrid(x=True, y=True, alpha=0.3)
        self.plot_yaw.getAxis("left").setGrid(100)
        self.plot_yaw.getAxis("bottom").setGrid(100)

        self.curve_yaw_actual = self.plot_yaw.plot(
            pen=pg.mkPen("g", width=1.8), name="Actual +X (Yaw)"
        )
        self.curve_yaw_cmd = self.plot_yaw.plot(
            pen=pg.mkPen("c", style=QtCore.Qt.DotLine, width=1.8), name="Commanded X"
        )
        main_layout.addWidget(self.plot_yaw)

        # Keep X-axes matched across both graphs
        self.plot_yaw.setXLink(self.plot_pitch)

        # Live numeric readouts
        readout_layout = QtWidgets.QHBoxLayout()
        self.lbl_pitch = QtWidgets.QLabel("Pitch (+Y): 0.00 deg (Cmd: 0.00 deg)")
        self.lbl_yaw = QtWidgets.QLabel("Yaw (+X): 0.00 deg (Cmd: 0.00 deg)")
        self.lbl_pwm = QtWidgets.QLabel("PWM P/Y: 1500 / 1485 us")
        for lbl in (self.lbl_pitch, self.lbl_yaw, self.lbl_pwm):
            lbl.setStyleSheet("font-weight: bold; font-size: 22px;")
            readout_layout.addWidget(lbl)
        main_layout.addLayout(readout_layout)

        # Bottom controls
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_load_csv = QtWidgets.QPushButton("Load CSV Log")
        self.btn_load_csv.clicked.connect(self.load_csv_dialog)
        btn_layout.addWidget(self.btn_load_csv)
        main_layout.addLayout(btn_layout)

    def load_csv_file(self, filepath):
        """Loads and parses a recorded servo characterization CSV log."""
        try:
            df = pd.read_csv(filepath, header=0)
            df = df.apply(pd.to_numeric, errors="coerce").dropna()
            for col in COLUMN_NAMES:
                if col not in df.columns:
                    df[col] = 0.0
            df = df[COLUMN_NAMES].reset_index(drop=True)
            self.data_df = df
            self.full_log_df = df.copy()
            self.update_plots()
            print(f"[INFO] Successfully loaded {len(self.data_df)} samples from {filepath}")
        except Exception as e:
            print(f"[ERROR] Failed to load CSV file: {e}")

    def load_csv_dialog(self):
        filename, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Open Servo Characterization Log",
            "",
            "CSV Files (*.csv);;Text Files (*.txt)",
        )
        if filename:
            self.load_csv_file(filename)

    def _read_serial_data(self):
        """Parses real-time serial lines and skips header or non-numeric lines."""
        if not self.ser or not self.ser.in_waiting:
            return

        new_rows = []
        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                parts = [p.strip() for p in line.split(",")]
                if len(parts) != len(COLUMN_NAMES):
                    continue

                values = [float(p) for p in parts]
                new_rows.append(values)
            except ValueError:
                continue

        if new_rows:
            added_df = pd.DataFrame(new_rows, columns=COLUMN_NAMES)
            self.data_df = pd.concat([self.data_df, added_df], ignore_index=True)
            self.full_log_df = pd.concat([self.full_log_df, added_df], ignore_index=True)

            if len(self.data_df) > 10000:
                self.data_df = self.data_df.iloc[-10000:].reset_index(drop=True)

            self.update_plots()

    def update_plots(self):
        if self.data_df.empty:
            return

        t_vals = self.data_df["t_s"].values
        if len(t_vals) == 0:
            return

        # Step-change X-axis range: moves up by 5 seconds every 5 seconds
        t_max = t_vals[-1]
        chunk_idx = int(t_max / 5.0)
        x_min = chunk_idx * 5.0
        x_max = (chunk_idx + 1) * 5.0
        self.plot_pitch.setXRange(x_min, x_max, padding=0)

        pitch_y_deg, yaw_x_deg = compute_nwu_xy_angles_deg(self.data_df)
        cmd_y_vals = self.data_df["cmd_y_deg"].values
        cmd_x_vals = self.data_df["cmd_x_deg"].values

        self.curve_pitch_actual.setData(t_vals, pitch_y_deg)
        self.curve_pitch_cmd.setData(t_vals, cmd_y_vals)

        self.curve_yaw_actual.setData(t_vals, yaw_x_deg)
        self.curve_yaw_cmd.setData(t_vals, cmd_x_vals)

        last_row = self.data_df.iloc[-1]
        self.lbl_pitch.setText(
            f"Pitch (+Y): {pitch_y_deg[-1]:.2f} deg (Cmd: {cmd_y_vals[-1]:.2f} deg)"
        )
        self.lbl_yaw.setText(
            f"Yaw (+X): {yaw_x_deg[-1]:.2f} deg (Cmd: {cmd_x_vals[-1]:.2f} deg)"
        )
        self.lbl_pwm.setText(
            f"PWM P/Y: {int(round(last_row['pitch_us']))} / {int(round(last_row['yaw_us']))} us"
        )

    def closeEvent(self, event):
        """Saves accumulated telemetry with headers to servochar_<datetime>.csv on exit."""
        if not self.full_log_df.empty:
            timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"servochar_{timestamp_str}.csv"
            try:
                self.full_log_df.to_csv(filename, index=False)
                print(
                    f"[INFO] Entire telemetry log ({len(self.full_log_df)} samples) "
                    f"saved successfully with headers to {filename}"
                )
            except Exception as e:
                print(f"[ERROR] Failed to save telemetry log to {filename}: {e}")
        event.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
    gui = ServoCharacterizationTelemetryGUI(serial_port=port)
    gui.show()
    sys.exit(app.exec_())