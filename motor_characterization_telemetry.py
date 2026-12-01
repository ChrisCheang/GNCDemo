import sys
import serial
import pandas as pd
from datetime import datetime
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# CSV Column Header Definitions matching motor_characterization.ino stream order
COLUMN_NAMES = [
    "t",
    "battery_voltage",
    "battery_current",
    "battery_power",
    "esc_pwm_us",
    "load_cell_kg",
]


class MotorCharacterizationTelemetryGUI(QtWidgets.QMainWindow):
    def __init__(self, serial_port="COM7", baud_rate=115200):
        super().__init__()
        self.setWindowTitle("Coaxial Motor Characterization Telemetry Monitor")
        self.resize(1200, 900)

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
                self.timer.start(40)  # 25 Hz UI update rate
            except Exception as e:
                print(f"[ERROR] Failed to open serial port {self.serial_port}: {e}")

    def _init_ui(self):
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QVBoxLayout(central_widget)

        pg.setConfigOptions(antialias=True)

        # Graph 1: Bus / Battery Voltage
        self.plot_voltage = pg.PlotWidget(title="Bus Voltage")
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
        self.plot_pwm.setLabel("left", "Pulse Width", units="us")
        self.plot_pwm.setLabel("bottom", "Time", units="s")
        self.plot_pwm.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pwm.getAxis("left").setGrid(100)
        self.plot_pwm.getAxis("bottom").setGrid(100)
        self.curve_pwm = self.plot_pwm.plot(
            pen=pg.mkPen("c", width=1.8), name="ESC PWM (us)"
        )
        main_layout.addWidget(self.plot_pwm)

        # Graph 3: Load Cell Thrust / Force Reading
        self.plot_loadcell = pg.PlotWidget(title="Load Cell Reading")
        self.plot_loadcell.setLabel("left", "Force / Mass", units="kg")
        self.plot_loadcell.setLabel("bottom", "Time", units="s")
        self.plot_loadcell.showGrid(x=True, y=True, alpha=0.3)
        self.plot_loadcell.getAxis("left").setGrid(100)
        self.plot_loadcell.getAxis("bottom").setGrid(100)
        self.curve_loadcell = self.plot_loadcell.plot(
            pen=pg.mkPen("g", width=1.8), name="Load Cell (kg)"
        )
        main_layout.addWidget(self.plot_loadcell)

        # Keep X-axes synchronized across all three graphs
        self.plot_pwm.setXLink(self.plot_voltage)
        self.plot_loadcell.setXLink(self.plot_voltage)

        # Live numeric readouts
        readout_layout = QtWidgets.QHBoxLayout()
        self.lbl_voltage = QtWidgets.QLabel("Voltage: 0.00 V")
        self.lbl_pwm = QtWidgets.QLabel("PWM: 1000 us")
        self.lbl_loadcell = QtWidgets.QLabel("Load Cell: 0.0000 kg")
        for lbl in (self.lbl_voltage, self.lbl_pwm, self.lbl_loadcell):
            lbl.setStyleSheet("font-weight: bold; font-size: 24px;")
            readout_layout.addWidget(lbl)
        main_layout.addLayout(readout_layout)

        # Bottom controls
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_load_csv = QtWidgets.QPushButton("Load CSV Log")
        self.btn_load_csv.clicked.connect(self.load_csv_dialog)
        btn_layout.addWidget(self.btn_load_csv)
        main_layout.addLayout(btn_layout)

    def load_csv_file(self, filepath):
        """Loads and parses a recorded motor characterization CSV log."""
        try:
            df = pd.read_csv(filepath, header=0)
            self.data_df = df.apply(pd.to_numeric, errors="coerce").dropna()
            self.full_log_df = self.data_df.copy()
            self.update_plots()
            print(f"[INFO] Successfully loaded {len(self.data_df)} samples from {filepath}")
        except Exception as e:
            print(f"[ERROR] Failed to load CSV file: {e}")

    def load_csv_dialog(self):
        filename, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Open CSV Telemetry Log",
            "",
            "CSV Files (*.csv);;Text Files (*.txt)",
        )
        if filename:
            self.load_csv_file(filename)

    def _read_serial_data(self):
        """Parses real-time serial lines and skips header or non-numeric lines."""
        if not self.ser or not self.ser.in_waiting:
            return

        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                parts = [p.strip() for p in line.split(",")]
                if len(parts) != len(COLUMN_NAMES):
                    continue

                values = [float(p) for p in parts]
                new_row = pd.DataFrame([values], columns=COLUMN_NAMES)
                self.data_df = pd.concat([self.data_df, new_row], ignore_index=True)
                self.full_log_df = pd.concat([self.full_log_df, new_row], ignore_index=True)
            except ValueError:
                continue

        if len(self.data_df) > 5000:
            self.data_df = self.data_df.iloc[-5000:].reset_index(drop=True)

        self.update_plots()

    def update_plots(self):
        if self.data_df.empty:
            return

        t_vals = self.data_df["t"].values
        if len(t_vals) == 0:
            return

        # Step-change X-axis range: advances in 5-second steps
        t_max = t_vals[-1]
        chunk_idx = int(t_max / 5.0)
        x_min = chunk_idx * 5.0
        x_max = (chunk_idx + 1) * 5.0
        self.plot_voltage.setXRange(x_min, x_max, padding=0)

        self.curve_voltage.setData(t_vals, self.data_df["battery_voltage"].values)
        self.curve_pwm.setData(t_vals, self.data_df["esc_pwm_us"].values)
        self.curve_loadcell.setData(t_vals, self.data_df["load_cell_kg"].values)

        last_row = self.data_df.iloc[-1]
        self.lbl_voltage.setText(f"Voltage: {last_row['battery_voltage']:.2f} V")
        self.lbl_pwm.setText(f"PWM: {int(round(last_row['esc_pwm_us']))} us")
        self.lbl_loadcell.setText(f"Load Cell: {last_row['load_cell_kg']:.4f} kg")

    def closeEvent(self, event):
        """Saves accumulated telemetry with headers to loadcell_<datetime>.csv on exit."""
        if not self.full_log_df.empty:
            timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"loadcell_{timestamp_str}.csv"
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
    gui = MotorCharacterizationTelemetryGUI(serial_port=port)
    gui.show()
    sys.exit(app.exec_())