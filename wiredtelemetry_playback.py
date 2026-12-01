import sys
import os
import pandas as pd
import numpy as np
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# CSV Column Header Definitions (27 variables matching the saved telemetry logs)
COLUMN_NAMES = [
    "t", "qw", "qx", "qy", "qz",
    "pitch_deg", "yaw_deg", "roll_deg",
    "pitch_rate", "yaw_rate", "roll_rate",
    "altitude_z",
    "esc_top_us", "esc_bot_us",
    "servo_pitch_us", "servo_yaw_us",
    "pos_x", "pos_y", "target_pitch_deg", "target_yaw_deg", "target_altitude",
    "dt_xy_interval_us", "dt_tvc_interval_us", "dt_esc_interval_us",
    "battery_voltage", "battery_current", "battery_power"
]

class FlightTelemetryReviewer(QtWidgets.QMainWindow):
    def __init__(self, filepath=None):
        super().__init__()
        self.setWindowTitle("Coaxial TVC Post-Flight Telemetry Reviewer")
        self.resize(2800, 1800)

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
        main_layout = QtWidgets.QHBoxLayout(central_widget)

        # Config PyQTGraph settings
        pg.setConfigOptions(antialias=True)

        # Left Side Layout: Orientation, Actuators, Altitude
        left_layout = QtWidgets.QVBoxLayout()
        
        # Plot 1: Attitudinal Euler Angles
        self.plot_euler = pg.PlotWidget(title="Orientation Angles (NWU)")
        self.plot_euler.addLegend()
        self.plot_euler.setLabel('left', 'Angle', units='deg')
        self.plot_euler.setLabel('bottom', 'Time', units='s')
        self.plot_euler.showGrid(x=True, y=True, alpha=0.3)
        self.plot_euler.getAxis('left').setGrid(100)
        self.plot_euler.getAxis('bottom').setGrid(100)

        self.curve_pitch = self.plot_euler.plot(pen=pg.mkPen('r', width=1.5), name="Pitch (Y)")
        self.curve_yaw   = self.plot_euler.plot(pen=pg.mkPen('g', width=1.5), name="Yaw (X)")
        self.curve_roll  = self.plot_euler.plot(pen=pg.mkPen('b', width=1.5), name="Roll (Z)")
        self.curve_target_pitch = self.plot_euler.plot(pen=pg.mkPen('r', style=QtCore.Qt.DashLine, width=1.2), name="Target Pitch")
        self.curve_target_yaw   = self.plot_euler.plot(pen=pg.mkPen('g', style=QtCore.Qt.DashLine, width=1.2), name="Target Yaw")
        left_layout.addWidget(self.plot_euler)

        # Plot 2: Actuators (ESCs & Servos)
        self.plot_actuators = pg.PlotWidget(title="Motor & TVC Servo Microseconds")
        self.plot_actuators.addLegend()
        self.plot_actuators.setLabel('left', 'Pulse Width', units='us')
        self.plot_actuators.setLabel('bottom', 'Time', units='s')
        self.plot_actuators.showGrid(x=True, y=True, alpha=0.3)
        self.plot_actuators.getAxis('left').setGrid(100)
        self.plot_actuators.getAxis('bottom').setGrid(100)

        self.curve_esc_top    = self.plot_actuators.plot(pen=pg.mkPen('c', width=1.5), name="ESC Top")
        self.curve_esc_bot    = self.plot_actuators.plot(pen=pg.mkPen('m', width=1.5), name="ESC Bot")
        self.curve_servo_p    = self.plot_actuators.plot(pen=pg.mkPen('y', width=1.5), name="Servo Pitch")
        self.curve_servo_y    = self.plot_actuators.plot(pen=pg.mkPen('w', width=1.5), name="Servo Yaw")
        left_layout.addWidget(self.plot_actuators)

        # Plot 3: 1D Altitude Trajectory
        self.plot_alt = pg.PlotWidget(title="Kalman Filtered Altitude (Z)")
        self.plot_alt.setLabel('left', 'Altitude', units='m')
        self.plot_alt.setLabel('bottom', 'Time', units='s')
        self.plot_alt.showGrid(x=True, y=True, alpha=0.3)
        self.plot_alt.getAxis('left').setGrid(100)
        self.plot_alt.getAxis('bottom').setGrid(100)

        self.curve_alt = self.plot_alt.plot(pen=pg.mkPen('g', width=2), name="Alt Z")
        self.curve_target_alt = self.plot_alt.plot(pen=pg.mkPen('c', style=QtCore.Qt.DashLine, width=1.5), name="Target Alt")
        left_layout.addWidget(self.plot_alt)

        # Sync X-axis of actuators and altitude plots to euler plot
        self.plot_actuators.setXLink(self.plot_euler)
        self.plot_alt.setXLink(self.plot_euler)

        # Right Side Layout: Top-Down 2D Position Plot & Battery Readouts
        right_layout = QtWidgets.QVBoxLayout()

        self.plot_pos_2d = pg.PlotWidget(title="2D Earth-Fixed Position (Top-Down View from Z)")
        self.plot_pos_2d.setLabel('left', 'X Position / North', units='m')      # Vertical axis
        self.plot_pos_2d.setLabel('bottom', 'Y Position / West', units='m')    # Horizontal axis
        self.plot_pos_2d.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pos_2d.getAxis('left').setGrid(100)
        self.plot_pos_2d.getAxis('bottom').setGrid(100)
        self.plot_pos_2d.setAspectLocked(True, ratio=1.0)                       # Maintain 1:1 spatial aspect ratio
        
        # Lock 2D view limits to ±3m on both axes
        self.plot_pos_2d.setXRange(-0.5, 0.5, padding=0)
        self.plot_pos_2d.setYRange(-0.5, 0.5, padding=0)

        # Invert X-axis so positive Y points Left according to NWU standard top-down view
        self.plot_pos_2d.getPlotItem().invertX(True)

        # Matplotlib Colormap & Scatter plot for time gradient path
        self.cmap = pg.colormap.get('jet', source='matplotlib')
        self.scatter_pos_2d = pg.ScatterPlotItem(size=6, pen=None, name="Path")
        self.plot_pos_2d.addItem(self.scatter_pos_2d)

        # Color bar legend on the side (using getPlotItem() for correct layout insertion)
        self.img_dummy = pg.ImageItem()
        self.color_bar = pg.ColorBarItem(colorMap=self.cmap, label="Time (s)", width=15)
        self.color_bar.setImageItem(self.img_dummy, insert_in=self.plot_pos_2d.getPlotItem())

        # Trajectory curve line and live position markers
        self.point_current_pos = self.plot_pos_2d.plot(
            pen=None, symbol='o', symbolSize=10, symbolBrush='r', name="Current Pos"
        )
        self.point_target_pos = self.plot_pos_2d.plot(
            pen=None, symbol='o', symbolSize=10, symbolBrush='c', name="Target Pos"
        )
        right_layout.addWidget(self.plot_pos_2d, stretch=3)

        # Battery Readouts (Three times larger font size: 39px)
        batt_layout = QtWidgets.QHBoxLayout()
        self.lbl_batt_v = QtWidgets.QLabel("Voltage: 0.00 V")
        self.lbl_batt_i = QtWidgets.QLabel("Current: 0.00 A")
        self.lbl_batt_p = QtWidgets.QLabel("Power: 0.00 W")
        for lbl in (self.lbl_batt_v, self.lbl_batt_i, self.lbl_batt_p):
            lbl.setStyleSheet("font-weight: bold; font-size: 39px;")
            batt_layout.addWidget(lbl)
        right_layout.addLayout(batt_layout, stretch=1)

        # Control panel buttons (e.g., CSV Load)
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_load_csv = QtWidgets.QPushButton("Load CSV Log")
        self.btn_load_csv.clicked.connect(self.load_csv_dialog)
        btn_layout.addWidget(self.btn_load_csv)
        right_layout.addLayout(btn_layout)

        # Combine main layouts
        main_layout.addLayout(left_layout, stretch=1)
        main_layout.addLayout(right_layout, stretch=1)

    def load_csv_file(self, filepath):
        """Loads, prompts for time trimming in terminal, and parses static CSV telemetry log files supporting both 24 and 27 column formats."""
        try:
            df = pd.read_csv(filepath, header=0)
            df = df.apply(pd.to_numeric, errors='coerce').dropna()
            
            # Support older 24-column CSV files by padding missing battery columns with 0.0
            if len(df.columns) == 24:
                df["battery_voltage"] = 0.0
                df["battery_current"] = 0.0
                df["battery_power"] = 0.0

            for col in COLUMN_NAMES:
                if col not in df.columns:
                    df[col] = 0.0
            df = df[COLUMN_NAMES]
            
            if not df.empty and 't' in df.columns:
                t_min = df['t'].min()
                t_max = df['t'].max()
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

                df = df[(df['t'] >= start_t) & (df['t'] <= end_t)]

            self.data_df = df
            self.update_plots()
            
            # Update window title with the base name of the loaded file
            base_filename = os.path.basename(filepath)
            self.setWindowTitle(f"Coaxial TVC Post-Flight Telemetry Reviewer - [{base_filename}]")

            print(f"[INFO] Successfully loaded and trimmed to {len(self.data_df)} telemetry samples from {filepath}")
        except Exception as e:
            print(f"[ERROR] Failed to load CSV file: {e}")

    def load_csv_dialog(self):
        filename, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open CSV Telemetry Log", "", "CSV Files (*.csv);;Text Files (*.txt)")
        if filename:
            self.load_csv_file(filename)

    def update_plots(self):
        if self.data_df.empty:
            return

        # Render over the ENTIRE flight duration stored in the CSV
        t_vals = self.data_df["t"].values

        # 1. Update Orientation Angles & Target Traces
        self.curve_pitch.setData(t_vals, self.data_df["pitch_deg"].values)
        self.curve_yaw.setData(t_vals, self.data_df["yaw_deg"].values)
        self.curve_roll.setData(t_vals, self.data_df["roll_deg"].values)
        self.curve_target_pitch.setData(t_vals, self.data_df["target_pitch_deg"].values)
        self.curve_target_yaw.setData(t_vals, self.data_df["target_yaw_deg"].values)

        # 2. Update Actuator Microseconds
        self.curve_esc_top.setData(t_vals, self.data_df["esc_top_us"].values)
        self.curve_esc_bot.setData(t_vals, self.data_df["esc_bot_us"].values)
        self.curve_servo_p.setData(t_vals, self.data_df["servo_pitch_us"].values)
        self.curve_servo_y.setData(t_vals, self.data_df["servo_yaw_us"].values)

        # 3. Update Altitude (Z) & Target Altitude
        self.curve_alt.setData(t_vals, self.data_df["altitude_z"].values)
        self.curve_target_alt.setData(t_vals, self.data_df["target_altitude"].values)

        # 4. Update 2D NWU Top-Down Position Plot with Rainbow Time Gradient & Markers
        pos_x = self.data_df["pos_x"].values  # Vertical axis on graph
        pos_y = self.data_df["pos_y"].values  # Horizontal axis on graph
        
        if len(t_vals) > 0:
            t_min, t_max = t_vals[0], t_vals[-1]
            if t_max > t_min:
                norm_t = (t_vals - t_min) / (t_max - t_min)
            else:
                norm_t = np.zeros_like(t_vals)
            colors = self.cmap.map(norm_t, mode='qcolor')
            spots = [{'pos': (y, x), 'brush': pg.mkBrush(c), 'pen': None} for x, y, c in zip(pos_x, pos_y, colors)]
            self.scatter_pos_2d.setData(spots)

            # Update ColorBar levels
            self.color_bar.setLevels((t_min, t_max))

            if len(pos_x) > 0:
                self.point_current_pos.setData([pos_y[-1]], [pos_x[-1]])

        target_pitch = self.data_df["target_pitch_deg"].values
        target_yaw = self.data_df["target_yaw_deg"].values
        
        if len(target_pitch) > 0:
            self.point_target_pos.setData([target_yaw[-1]], [target_pitch[-1]])

        # 5. Update Battery Telemetry Labels
        if not self.data_df.empty:
            last_row = self.data_df.iloc[-1]
            self.lbl_batt_v.setText(f"Voltage: {last_row.get('battery_voltage', 0.0):.2f} V")
            self.lbl_batt_i.setText(f"Current: {last_row.get('battery_current', 0.0):.2f} A")
            self.lbl_batt_p.setText(f"Power: {last_row.get('battery_power', 0.0):.2f} W")

if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)

    # Accepts telemetry CSV filename as command-line argument, or prompts via file dialog if omitted
    filepath = sys.argv[1] if len(sys.argv) > 1 else None
    reviewer = FlightTelemetryReviewer(filepath=filepath)
    reviewer.show()

    sys.exit(app.exec_())