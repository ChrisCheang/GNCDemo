import sys
import os
import numpy as np
import pandas as pd
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# CSV Column Header Definitions matching servo_characterization_telemetry.py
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


class ServoTelemetryReviewer(QtWidgets.QMainWindow):
    def __init__(self, filepath=None):
        super().__init__()
        self.setWindowTitle("Servo Characterization Post-Test Telemetry Reviewer")
        self.resize(1300, 850)

        # Data Storage Initialization
        self.data_df = pd.DataFrame(columns=COLUMN_NAMES)

        # Build UI Layout
        self._init_ui()

        # Load input file if provided via argument or prompt via dialog
        if filepath:
            self.load_csv_file(filepath)
        else:
            self.load_csv_dialog()

    def _init_ui(self):
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QVBoxLayout(central_widget)

        # Config PyQtGraph settings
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

        # Sync X-axis of yaw plot to pitch plot
        self.plot_yaw.setXLink(self.plot_pitch)

        # Summary / End-of-Window Readouts
        readout_layout = QtWidgets.QHBoxLayout()
        self.lbl_pitch = QtWidgets.QLabel("Pitch (+Y): 0.00 deg (Cmd: 0.00 deg)")
        self.lbl_yaw = QtWidgets.QLabel("Yaw (+X): 0.00 deg (Cmd: 0.00 deg)")
        self.lbl_pwm = QtWidgets.QLabel("PWM P/Y: 1500 / 1485 us")
        for lbl in (self.lbl_pitch, self.lbl_yaw, self.lbl_pwm):
            lbl.setStyleSheet("font-weight: bold; font-size: 22px;")
            readout_layout.addWidget(lbl)
        main_layout.addLayout(readout_layout)

        # Control panel buttons (CSV Load)
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_load_csv = QtWidgets.QPushButton("Load CSV Log")
        self.btn_load_csv.clicked.connect(self.load_csv_dialog)
        btn_layout.addWidget(self.btn_load_csv)
        main_layout.addLayout(btn_layout)

    def load_csv_file(self, filepath):
        """Loads, prompts for time trimming in terminal, and parses static servochar CSV log files."""
        try:
            df = pd.read_csv(filepath, header=0)
            df = df.apply(pd.to_numeric, errors="coerce").dropna()

            for col in COLUMN_NAMES:
                if col not in df.columns:
                    df[col] = 0.0
            df = df[COLUMN_NAMES]

            if not df.empty and "t_s" in df.columns:
                t_min = df["t_s"].min()
                t_max = df["t_s"].max()
                print(f"\n[INFO] Loaded CSV with available time range: {t_min:.2f}s to {t_max:.2f}s")

                try:
                    start_input = input(f"Enter start time [s] (default {t_min:.2f}): ").strip()
                    start_t = float(start_input) if start_input else t_min
                except ValueError:
                    start_t = t_min
                    print(f"[INFO] Invalid input, defaulting start time to {t_min:.2f}s")

                try:
                    end_input = input(f"Enter end time [s] (default {t_max:.2f}): ").strip()
                    end_t = float(end_input) if end_input else t_max
                except ValueError:
                    end_t = t_max
                    print(f"[INFO] Invalid input, defaulting end time to {t_max:.2f}s")

                df = df[(df["t_s"] >= start_t) & (df["t_s"] <= end_t)]

            self.data_df = df.reset_index(drop=True)
            self.update_plots()

            base_filename = os.path.basename(filepath)
            self.setWindowTitle(
                f"Servo Characterization Post-Test Telemetry Reviewer - [{base_filename}]"
            )
            print(
                f"[INFO] Successfully loaded and trimmed to {len(self.data_df)} telemetry samples from {filepath}"
            )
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

    def update_plots(self):
        if self.data_df.empty:
            return

        # Render over the ENTIRE duration stored in the loaded/trimmed CSV
        t_vals = self.data_df["t_s"].values
        if len(t_vals) == 0:
            return

        pitch_y_deg, yaw_x_deg = compute_nwu_xy_angles_deg(self.data_df)
        cmd_y_vals = self.data_df["cmd_y_deg"].values
        cmd_x_vals = self.data_df["cmd_x_deg"].values

        # 1. Update Angle around +Y (Pitch) & Commanded Step Trace
        self.curve_pitch_actual.setData(t_vals, pitch_y_deg)
        self.curve_pitch_cmd.setData(t_vals, cmd_y_vals)

        # 2. Update Angle around +X (Yaw) & Commanded Step Trace
        self.curve_yaw_actual.setData(t_vals, yaw_x_deg)
        self.curve_yaw_cmd.setData(t_vals, cmd_x_vals)

        if t_vals[-1] > t_vals[0]:
            self.plot_pitch.setXRange(t_vals[0], t_vals[-1], padding=0.01)

        # 3. Update Summary Readouts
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


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)

    # Accepts telemetry CSV filename as command-line argument, or prompts via file dialog if omitted
    filepath = sys.argv[1] if len(sys.argv) > 1 else None
    reviewer = ServoTelemetryReviewer(filepath=filepath)
    reviewer.show()

    sys.exit(app.exec_())