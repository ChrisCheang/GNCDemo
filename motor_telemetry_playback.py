import sys
import os
import pandas as pd
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# CSV Column Header Definitions matching motor_characterization_telemetry.py
COLUMN_NAMES = [
    "t",
    "battery_voltage",
    "battery_current",
    "battery_power",
    "esc_pwm_us",
    "load_cell_kg",
]


class MotorTelemetryReviewer(QtWidgets.QMainWindow):
    def __init__(self, filepath=None):
        super().__init__()
        self.setWindowTitle("Coaxial Motor Characterization Telemetry Reviewer")
        self.resize(1400, 1000)

        self.data_df = pd.DataFrame(columns=COLUMN_NAMES)

        self._init_ui()

        if filepath:
            self.load_csv_file(filepath)
        else:
            self.load_csv_dialog()

    def _init_ui(self):
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QVBoxLayout(central_widget)

        pg.setConfigOptions(antialias=True)

        # Graph 1: Bus / Battery Voltage
        self.plot_voltage = pg.PlotWidget(title="Bus Voltage")
        self.plot_voltage.addLegend()
        self.plot_voltage.setLabel("left", "Voltage", units="V")
        self.plot_voltage.setLabel("bottom", "Time", units="s")
        self.plot_voltage.showGrid(x=True, y=True, alpha=0.3)
        self.plot_voltage.getAxis("left").setGrid(100)
        self.plot_voltage.getAxis("bottom").setGrid(100)
        self.curve_voltage = self.plot_voltage.plot(
            pen=pg.mkPen("y", width=1.8), name="Voltage (V)"
        )
        main_layout.addWidget(self.plot_voltage)

        # Graph 2: Commanded ESC PWM
        self.plot_pwm = pg.PlotWidget(title="Commanded ESC PWM")
        self.plot_pwm.addLegend()
        self.plot_pwm.setLabel("left", "Pulse Width", units="us")
        self.plot_pwm.setLabel("bottom", "Time", units="s")
        self.plot_pwm.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pwm.getAxis("left").setGrid(100)
        self.plot_pwm.getAxis("bottom").setGrid(100)
        self.curve_pwm = self.plot_pwm.plot(
            pen=pg.mkPen("c", width=1.8), name="ESC PWM (us)"
        )
        main_layout.addWidget(self.plot_pwm)

        # Graph 3: Load Cell Reading
        self.plot_loadcell = pg.PlotWidget(title="Load Cell Reading")
        self.plot_loadcell.addLegend()
        self.plot_loadcell.setLabel("left", "Force / Mass", units="kg")
        self.plot_loadcell.setLabel("bottom", "Time", units="s")
        self.plot_loadcell.showGrid(x=True, y=True, alpha=0.3)
        self.plot_loadcell.getAxis("left").setGrid(100)
        self.plot_loadcell.getAxis("bottom").setGrid(100)
        self.curve_loadcell = self.plot_loadcell.plot(
            pen=pg.mkPen("g", width=1.8), name="Load Cell (kg)"
        )
        main_layout.addWidget(self.plot_loadcell)

        # Keep X-axes matched across all three graphs
        self.plot_pwm.setXLink(self.plot_voltage)
        self.plot_loadcell.setXLink(self.plot_voltage)

        # Summary / End-of-Window Readouts
        readout_layout = QtWidgets.QHBoxLayout()
        self.lbl_voltage = QtWidgets.QLabel("Voltage: 0.00 V")
        self.lbl_pwm = QtWidgets.QLabel("PWM: 1000 us")
        self.lbl_loadcell = QtWidgets.QLabel("Load Cell: 0.0000 kg")
        for lbl in (self.lbl_voltage, self.lbl_pwm, self.lbl_loadcell):
            lbl.setStyleSheet("font-weight: bold; font-size: 24px;")
            readout_layout.addWidget(lbl)
        main_layout.addLayout(readout_layout)

        # Bottom Controls
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_load_csv = QtWidgets.QPushButton("Load CSV Log")
        self.btn_load_csv.clicked.connect(self.load_csv_dialog)
        btn_layout.addWidget(self.btn_load_csv)
        main_layout.addLayout(btn_layout)

    def load_csv_file(self, filepath):
        """Loads, conditions load cell data, optionally trims by time range, and plots a loadcell CSV log."""
        try:
            df = pd.read_csv(filepath, header=0)
            df = df.apply(pd.to_numeric, errors="coerce").dropna()

            for col in COLUMN_NAMES:
                if col not in df.columns:
                    df[col] = 0.0
            df = df[COLUMN_NAMES].copy()

            if not df.empty and "t" in df.columns:
                # 1. Average load cell reading over 0 < t < 5
                baseline_mask = (df["t"] > 0.0) & (df["t"] < 5.0)
                if baseline_mask.any():
                    baseline_avg = df.loc[baseline_mask, "load_cell_kg"].mean()
                else:
                    baseline_avg = 0.0
                    print("[WARN] No samples found in 0 < t < 5; using baseline average 0.0000 kg.")

                # 2. Modulate by baseline average so 0 < t < 5 averages to 0
                # 3. Flip sign so positive thrust increases then decreases
                df["load_cell_kg"] = -(df["load_cell_kg"] - baseline_avg)
                print(
                    f"[INFO] Load cell baseline (0 < t < 5): {baseline_avg:.4f} kg "
                    f"(zero-referenced and sign-flipped)"
                )

                t_min = df["t"].min()
                t_max = df["t"].max()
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

                df = df[(df["t"] >= start_t) & (df["t"] <= end_t)]

            self.data_df = df.reset_index(drop=True)
            self.update_plots()

            base_filename = os.path.basename(filepath)
            self.setWindowTitle(
                f"Coaxial Motor Characterization Telemetry Reviewer - [{base_filename}]"
            )
            print(
                f"[INFO] Successfully loaded {len(self.data_df)} telemetry samples from {filepath}"
            )
        except Exception as e:
            print(f"[ERROR] Failed to load CSV file: {e}")

    def load_csv_dialog(self):
        filename, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Open Load Cell Telemetry Log",
            "",
            "CSV Files (*.csv);;Text Files (*.txt)",
        )
        if filename:
            self.load_csv_file(filename)

    def update_plots(self):
        if self.data_df.empty:
            return

        # Complete time history in the loaded/trimmed dataset
        t_vals = self.data_df["t"].values
        if len(t_vals) == 0:
            return

        self.curve_voltage.setData(t_vals, self.data_df["battery_voltage"].values)
        self.curve_pwm.setData(t_vals, self.data_df["esc_pwm_us"].values)
        self.curve_loadcell.setData(t_vals, self.data_df["load_cell_kg"].values)

        if t_vals[-1] > t_vals[0]:
            self.plot_voltage.setXRange(t_vals[0], t_vals[-1], padding=0.01)

        last_row = self.data_df.iloc[-1]
        self.lbl_voltage.setText(f"Voltage: {last_row['battery_voltage']:.2f} V")
        self.lbl_pwm.setText(f"PWM: {int(round(last_row['esc_pwm_us']))} us")
        self.lbl_loadcell.setText(f"Load Cell: {last_row['load_cell_kg']:.4f} kg")


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    filepath = sys.argv[1] if len(sys.argv) > 1 else None
    reviewer = MotorTelemetryReviewer(filepath=filepath)
    reviewer.show()
    sys.exit(app.exec_())