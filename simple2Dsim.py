import sys
import time
import collections
import numpy as np
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg

class TVCSimulatorGUI(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Coaxial TVC 2D Flight Simulator & Telemetry Monitor")
        self.resize(1800, 1000)

        # --- Vehicle & Physical Constants ---
        self.m = 1.232                    # Mass (kg)
        self.r_gyr = 0.2                  # Radius of gyration (m)
        self.I = self.m * (self.r_gyr ** 2) # Moment of inertia (kg*m^2) = 0.04928
        self.CoG_height = 0.57            # Rest height / base CoG height (m)
        
        # Vehicle height = 1.1m (from -0.55 to +0.55 local relative to CoG).
        # TVC gimballed motor is at the bottom of the vehicle (local z = -0.55m).
        self.l = 0.55                     # Distance between CoG and bottom gimbal pivot (m)
        self.max_gimbal_deg = 20.0        # Max gimbal deflection (deg)

        # --- Actuator & ESC Dynamics (First-order models + Delays) ---
        self.actuator_tau = 0.1           # TVC gimbal time constant (s)
        self.actuator_delay = 0.05        # TVC gimbal delay (s)
        self.gimbal_command_buffer = collections.deque() 
        self.actual_gimbal_rad = 0.0      # Current filtered/lagged gimbal angle

        self.esc_tau = 0.05               # ESC throttle time constant for smooth response (s)
        self.actual_throttle_fraction = 0.0 # Filtered throttle fraction

        # --- PID Gains (Matching altkalman.ino defaults) ---
        self.pos_kp = 2.5
        self.pos_kd = 0.6
        self.tvc_kp = 0.3
        self.tvc_kd = 0.15
        self.alt_kp = 820.0
        self.alt_ki = 250.0
        self.alt_kd = 100.0

        # --- PID State Variables ---
        self.alt_integral = 0.0
        self.prev_alt_error = 0.0
        self.prev_pitch_err = 0.0

        # --- Simulation States [y, z, vy, vz, theta, omega] ---
        self.state = np.array([0.0, self.CoG_height, 0.0, 0.0, 0.0, 0.0])
        self.sim_time = 0.0
        self.running = False

        # --- Telemetry Buffers for Live Plots ---
        self.max_buffer_len = 1000
        self.buf_t = collections.deque(maxlen=self.max_buffer_len)
        self.buf_z = collections.deque(maxlen=self.max_buffer_len)
        self.buf_target_z = collections.deque(maxlen=self.max_buffer_len)
        self.buf_theta = collections.deque(maxlen=self.max_buffer_len)
        self.buf_target_theta = collections.deque(maxlen=self.max_buffer_len)
        self.buf_y = collections.deque(maxlen=self.max_buffer_len)
        self.buf_esc = collections.deque(maxlen=self.max_buffer_len)

        # --- Battery & Throttle States ---
        self.battery_voltage = 12.6
        self.hover_throttle_us = 1500
        self.esc_top_us = 1000
        self.esc_bot_us = 1000

        # --- UI Setup ---
        self._init_ui()

        # --- Simulation Timer (Target ~5ms average dt, jitter 0.7ms to 7ms) ---
        self.sim_timer = QtCore.QTimer()
        self.sim_timer.timeout.connect(self._step_simulation)
        self.sim_timer.start(5)  # 5ms base timer interval

    def _init_ui(self):
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QHBoxLayout(central_widget)

        pg.setConfigOptions(antialias=True)

        # ==========================================
        # COLUMN 1: Controls, Initial Offset & Gain Sliders
        # ==========================================
        left_widget = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left_widget)
        left_widget.setMaximumWidth(420)

        # Simulation Control Buttons
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_start = QtWidgets.QPushButton("Start (t=0)")
        self.btn_start.clicked.connect(self.start_simulation)
        self.btn_start.setStyleSheet("background-color: #2ecc71; color: white; font-weight: bold; font-size: 14px; padding: 8px;")
        
        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_pause.clicked.connect(self.pause_simulation)
        self.btn_pause.setStyleSheet("background-color: #e74c3c; color: white; font-weight: bold; font-size: 14px; padding: 8px;")
        
        btn_layout.addWidget(self.btn_start)
        btn_layout.addWidget(self.btn_pause)
        left_layout.addLayout(btn_layout)

        # Initial Position Offset Group Box
        offset_group = QtWidgets.QGroupBox("Initial Position Offset")
        offset_layout = QtWidgets.QFormLayout(offset_group)
        self.spin_initial_y = QtWidgets.QDoubleSpinBox()
        self.spin_initial_y.setRange(-2.0, 2.0)
        self.spin_initial_y.setSingleStep(0.05)
        self.spin_initial_y.setValue(0.5)  # Default offset to test horizontal response
        offset_layout.addRow("Initial Y Offset (m):", self.spin_initial_y)
        left_layout.addWidget(offset_group)

        # Adjustable PID Gains Group Box (with Sliders and SpinBoxes)
        gains_group = QtWidgets.QGroupBox("Adjustable PID Gains")
        gains_layout = QtWidgets.QFormLayout(gains_group)

        def create_gain_control(initial_val, min_val, max_val, step):
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(0, 1000)
            
            spinbox = QtWidgets.QDoubleSpinBox()
            spinbox.setRange(min_val, max_val)
            spinbox.setSingleStep(step)
            spinbox.setValue(initial_val)

            def update_from_slider(val):
                mapped = min_val + (val / 1000.0) * (max_val - min_val)
                spinbox.blockSignals(True)
                spinbox.setValue(mapped)
                spinbox.blockSignals(False)

            def update_from_spinbox(val):
                mapped_slider = int(((val - min_val) / (max_val - min_val)) * 1000)
                slider.blockSignals(True)
                slider.setValue(max(0, min(1000, mapped_slider)))
                slider.blockSignals(False)

            slider.setValue(int(((initial_val - min_val) / (max_val - min_val)) * 1000))
            slider.valueChanged.connect(update_from_slider)
            spinbox.valueChanged.connect(update_from_spinbox)

            container = QtWidgets.QWidget()
            h_layout = QtWidgets.QHBoxLayout(container)
            h_layout.setContentsMargins(0, 0, 0, 0)
            h_layout.addWidget(slider)
            h_layout.addWidget(spinbox)
            return container, spinbox

        self.control_pos_kp, self.spin_pos_kp = create_gain_control(self.pos_kp, 0.0, 50.0, 0.1)
        self.control_pos_kd, self.spin_pos_kd = create_gain_control(self.pos_kd, 0.0, 10.0, 0.1)
        self.control_tvc_kp, self.spin_tvc_kp = create_gain_control(self.tvc_kp, 0.0, 10.0, 0.05)
        self.control_tvc_kd, self.spin_tvc_kd = create_gain_control(self.tvc_kd, 0.0, 5.0, 0.01)
        self.control_alt_kp, self.spin_alt_kp = create_gain_control(self.alt_kp, 0.0, 5000.0, 10.0)
        self.control_alt_ki, self.spin_alt_ki = create_gain_control(self.alt_ki, 0.0, 1000.0, 10.0)
        self.control_alt_kd, self.spin_alt_kd = create_gain_control(self.alt_kd, 0.0, 1000.0, 10.0)

        gains_layout.addRow("Position Kp:", self.control_pos_kp)
        gains_layout.addRow("Position Kd:", self.control_pos_kd)
        gains_layout.addRow("TVC Kp:", self.control_tvc_kp)
        gains_layout.addRow("TVC Kd:", self.control_tvc_kd)
        gains_layout.addRow("Altitude Kp:", self.control_alt_kp)
        gains_layout.addRow("Altitude Ki:", self.control_alt_ki)
        gains_layout.addRow("Altitude Kd:", self.control_alt_kd)
        left_layout.addWidget(gains_group)

        # Telemetry Readouts Group Box
        readout_group = QtWidgets.QGroupBox("Live Flight Data Readouts")
        readout_layout = QtWidgets.QFormLayout(readout_group)

        self.lbl_t = QtWidgets.QLabel("0.00 s")
        self.lbl_alt = QtWidgets.QLabel("0.57 m")
        self.lbl_target_alt = QtWidgets.QLabel("0.57 m")
        self.lbl_y = QtWidgets.QLabel("0.00 m")
        self.lbl_theta = QtWidgets.QLabel("0.00 deg")
        self.lbl_target_theta = QtWidgets.QLabel("0.00 deg")
        self.lbl_batt = QtWidgets.QLabel("12.60 V")
        self.lbl_esc = QtWidgets.QLabel("1000 us")

        for lbl in (self.lbl_t, self.lbl_alt, self.lbl_target_alt, self.lbl_y, self.lbl_theta, self.lbl_target_theta, self.lbl_batt, self.lbl_esc):
            lbl.setStyleSheet("font-weight: bold; font-size: 13px; color: #2980b9;")

        readout_layout.addRow("Simulation Time (t):", self.lbl_t)
        readout_layout.addRow("Measured Altitude (Z):", self.lbl_alt)
        readout_layout.addRow("Target Altitude:", self.lbl_target_alt)
        readout_layout.addRow("Horizontal Position (Y):", self.lbl_y)
        readout_layout.addRow("Actual Vehicle Angle:", self.lbl_theta)
        readout_layout.addRow("Target Vehicle Angle:", self.lbl_target_theta)
        readout_layout.addRow("Battery Voltage:", self.lbl_batt)
        readout_layout.addRow("ESC Pulse Width:", self.lbl_esc)
        
        left_layout.addWidget(readout_group)

        # ==========================================
        # COLUMN 2: Live Telemetry Time-Series Plots
        # ==========================================
        middle_widget = QtWidgets.QWidget()
        middle_layout = QtWidgets.QVBoxLayout(middle_widget)

        # Plot 1: Altitude vs Target
        self.plot_alt = pg.PlotWidget(title="Altitude Trajectory (Z)")
        self.plot_alt.addLegend()
        self.plot_alt.setLabel('left', 'Alt', units='m')
        self.plot_alt.showGrid(x=True, y=True, alpha=0.3)
        self.curve_alt = self.plot_alt.plot(pen=pg.mkPen('g', width=2), name="Actual Alt")
        self.curve_target_alt = self.plot_alt.plot(pen=pg.mkPen('c', style=QtCore.Qt.DashLine, width=1.5), name="Target Alt")
        middle_layout.addWidget(self.plot_alt)

        # Plot 2: Orientation Angle vs Target
        self.plot_angle = pg.PlotWidget(title="Vehicle Pitch / Tilt Angle")
        self.plot_angle.addLegend()
        self.plot_angle.setLabel('left', 'Angle', units='deg')
        self.plot_angle.showGrid(x=True, y=True, alpha=0.3)
        self.curve_theta = self.plot_angle.plot(pen=pg.mkPen('r', width=1.5), name="Actual Theta")
        self.curve_target_theta = self.plot_angle.plot(pen=pg.mkPen('y', style=QtCore.Qt.DashLine, width=1.2), name="Target Theta")
        middle_layout.addWidget(self.plot_angle)

        # Plot 3: Horizontal Position (Y)
        self.plot_pos_y = pg.PlotWidget(title="Horizontal Position (Y Drift)")
        self.plot_pos_y.setLabel('left', 'Position Y', units='m')
        self.plot_pos_y.showGrid(x=True, y=True, alpha=0.3)
        self.curve_pos_y = self.plot_pos_y.plot(pen=pg.mkPen('m', width=1.5), name="Position Y")
        middle_layout.addWidget(self.plot_pos_y)

        # Plot 4: ESC Throttle Output
        self.plot_esc = pg.PlotWidget(title="Motor Throttle Signal")
        self.plot_esc.setLabel('left', 'PWM', units='us')
        self.plot_esc.setLabel('bottom', 'Time', units='s')
        self.plot_esc.showGrid(x=True, y=True, alpha=0.3)
        self.curve_esc = self.plot_esc.plot(pen=pg.mkPen('b', width=1.5), name="ESC PWM")
        middle_layout.addWidget(self.plot_esc)

        # Sync X-axis of telemetry plots
        self.plot_angle.setXLink(self.plot_alt)
        self.plot_pos_y.setXLink(self.plot_alt)
        self.plot_esc.setXLink(self.plot_alt)

        # ==========================================
        # COLUMN 3: 2D Animation Viewport
        # ==========================================
        self.plot_2d = pg.PlotWidget(title="2D Vehicle Flight Animation (Y-Z Plane)")
        self.plot_2d.setLabel('left', 'Vertical Height (Z)', units='m')
        self.plot_2d.setLabel('bottom', 'Horizontal Position (Y)', units='m')
        self.plot_2d.showGrid(x=True, y=True, alpha=0.4)
        self.plot_2d.setAspectLocked(True, ratio=1.0)
        self.plot_2d.setXRange(-2.0, 2.0)
        self.plot_2d.setYRange(0.0, 3.0)

        # Ground line
        self.ground_line = pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen('g', width=3, style=QtCore.Qt.DashLine))
        self.plot_2d.addItem(self.ground_line)

        # Vehicle Body (Rectangle: width 90mm = 0.09m, height 1.1m centered at CoG)
        self.vehicle_item = QtWidgets.QGraphicsRectItem(-0.045, -0.55, 0.09, 1.1)
        self.vehicle_item.setPen(pg.mkPen('c', width=2))
        self.vehicle_item.setBrush(pg.mkBrush(41, 128, 185, 150))
        self.plot_2d.addItem(self.vehicle_item)

        # CoG Marker
        self.cog_marker = pg.ScatterPlotItem(size=8, brush='r', pen=None)
        self.plot_2d.addItem(self.cog_marker)

        # Thrust Vector Line (originating from the bottom motor / gimbal)
        self.thrust_vector_line = pg.PlotDataItem([], [], pen=pg.mkPen('y', width=3))
        self.plot_2d.addItem(self.thrust_vector_line)

        # Trajectory Trail
        self.trajectory_curve = pg.PlotDataItem([], [], pen=pg.mkPen('m', width=1.5, style=QtCore.Qt.DotLine))
        self.plot_2d.addItem(self.trajectory_curve)
        self.traj_y = []
        self.traj_z = []

        main_layout.addWidget(left_widget, stretch=1)
        main_layout.addWidget(middle_widget, stretch=2)
        main_layout.addWidget(self.plot_2d, stretch=2)

    def start_simulation(self):
        initial_y = self.spin_initial_y.value()
        self.sim_time = 0.0
        self.state = np.array([initial_y, self.CoG_height, 0.0, 0.0, 0.0, 0.0])
        self.alt_integral = 0.0
        self.prev_alt_error = 0.0
        self.prev_pitch_err = 0.0
        self.gimbal_command_buffer.clear()
        self.actual_gimbal_rad = 0.0
        self.actual_throttle_fraction = 0.0
        self.traj_y.clear()
        self.traj_z.clear()
        
        self.buf_t.clear()
        self.buf_z.clear()
        self.buf_target_z.clear()
        self.buf_theta.clear()
        self.buf_target_theta.clear()
        self.buf_y.clear()
        self.buf_esc.clear()
        
        self.running = True

    def pause_simulation(self):
        self.running = not self.running
        self.btn_pause.setText("Resume" if not self.running else "Pause")

    def _thrust_func(self, voltage, th_fraction):
        th = np.clip(th_fraction, 0.0, 1.0)
        return (voltage / 12.6) * (2.48 * th - 0.51)  # Thrust in kg

    def _throttle_cmd(self, target_thrust_kg, voltage):
        if voltage < 5.0: voltage = 12.6
        th = ((target_thrust_kg * 12.6 / voltage) + 0.51) / 2.48
        return np.clip(th, 0.0, 1.0)

    def _step_simulation(self):
        if not self.running:
            return

        # Simulate dt between 0.7 ms and 7 ms with average ~5 ms (0.005 s)
        dt = np.random.uniform(0.0007, 0.007)
        self.sim_time += dt

        # --- Update PID Gains from UI Sliders/Spinboxes on the fly ---
        self.pos_kp = self.spin_pos_kp.value()
        self.pos_kd = self.spin_pos_kd.value()
        self.tvc_kp = self.spin_tvc_kp.value()
        self.tvc_kd = self.spin_tvc_kd.value()
        self.alt_kp = self.spin_alt_kp.value()
        self.alt_ki = self.spin_alt_ki.value()
        self.alt_kd = self.spin_alt_kd.value()

        t = self.sim_time

        # --- Target Altitude Profile (Trapezoidal profile with +1.0m increase) ---
        if t < 1.0:
            target_alt = self.CoG_height
        elif t < 3.0:
            target_alt = self.CoG_height + 1.0 * ((t - 1.0) / 2.0)
        elif t < 4.0:
            target_alt = self.CoG_height + 1.0
        elif t <= 6.0:
            target_alt = (self.CoG_height + 1.0) - 1.0 * ((t - 4.0) / 2.0)
        else:
            target_alt = self.CoG_height

        # --- Dynamic Hover Throttle & Thrust Model ---
        total_weight_kg = self.m
        hover_thrust_per_motor = (total_weight_kg / 2.0)
        hover_th_frac = self._throttle_cmd(hover_thrust_per_motor, self.battery_voltage)
        self.hover_throttle_us = 1000 + int(hover_th_frac * 1000.0)

        # --- Altitude & Roll PID Controller ---
        y, z, vy, vz, theta, omega = self.state
        self.measured_alt = z + np.random.normal(0, 0.005) # Simulated sensor noise/delay
        
        alt_error = target_alt - self.measured_alt
        self.alt_integral += alt_error * dt
        self.alt_integral = np.clip(self.alt_integral, -100.0, 100.0)
        alt_deriv = (alt_error - self.prev_alt_error) / dt if dt > 0 else 0.0
        self.prev_alt_error = alt_error

        alt_output = (self.alt_kp * alt_error) + (self.alt_ki * self.alt_integral) + (self.alt_kd * alt_deriv)
        target_base_throttle_us = self.hover_throttle_us + int(alt_output)
        target_base_throttle_us = np.clip(target_base_throttle_us, 1000, 1960)
        target_throttle_fraction = (target_base_throttle_us - 1000) / 1000.0

        # --- ESC First-Order Smooth Throttle Response Model ---
        self.actual_throttle_fraction += (dt / self.esc_tau) * (target_throttle_fraction - self.actual_throttle_fraction)
        base_throttle_us = 1000 + int(self.actual_throttle_fraction * 1000.0)

        self.esc_top_us = base_throttle_us
        self.esc_bot_us = base_throttle_us

        # Coaxial total thrust (2 motors) in kg -> convert to Newtons (g = 9.81)
        total_thrust_kg = 2.0 * self._thrust_func(self.battery_voltage, self.actual_throttle_fraction)
        T_mag = total_thrust_kg * 9.81  # Newtons (Pushes vehicle upward along thrust vector)

        # --- Corrected Outer Position Loop (Y-axis position control) ---
        target_y = 0.0
        err_y = y - target_y  # Corrected sign for restoring feedback
        vy_filtered = vy
        ay_cmd = -(self.pos_kp * err_y) + (self.pos_kd * vy_filtered)
        
        # Target attitude angle
        target_theta = np.arcsin(np.clip(ay_cmd / 9.81, -0.5, 0.5))

        # --- Inner Attitude Loop (TVC Gimbal Command) ---
        theta_err = target_theta - theta
        pitch_deriv = -omega
        gimbal_cmd_deg = (self.tvc_kp * theta_err * 180.0 / np.pi) + (self.tvc_kd * pitch_deriv * 180.0 / np.pi)
        gimbal_cmd_deg = np.clip(gimbal_cmd_deg, -self.max_gimbal_deg, self.max_gimbal_deg)
        gimbal_cmd_rad = np.radians(gimbal_cmd_deg)

        # --- Actuator First-Order Model with Delay for TVC Gimbal ---
        self.gimbal_command_buffer.append((t + self.actuator_delay, gimbal_cmd_rad))
        while len(self.gimbal_command_buffer) > 0 and self.gimbal_command_buffer[0][0] <= t:
            delayed_cmd = self.gimbal_command_buffer.popleft()[1]
        else:
            delayed_cmd = gimbal_cmd_rad

        self.actual_gimbal_rad += (dt / self.actuator_tau) * (delayed_cmd - self.actual_gimbal_rad)

        # --- Vehicle Physics (Equations of Motion in 2D Z-Y Plane) ---
        effective_angle = theta + self.actual_gimbal_rad
        
        # Forces (Thrust applied at bottom motor, pushing vehicle up along effective angle)
        F_y = -T_mag * np.sin(effective_angle)
        F_z = T_mag * np.cos(effective_angle) - (self.m * 9.81)

        ay = F_y / self.m
        az = F_z / self.m

        # Torque about CoM: motor is at distance l below CoM -> tau = -l * T_mag * sin(actual_gimbal_rad)
        torque = -self.l * T_mag * np.sin(self.actual_gimbal_rad)
        alpha = torque / self.I

        # Integrate state
        vy += ay * dt
        vz += az * dt
        y += vy * dt
        z += vz * dt
        omega += alpha * dt
        theta += omega * dt

        # --- Ground & Landing Leg Interaction ---
        if z <= self.CoG_height:
            z = self.CoG_height
            vz = 0.0
            vy = 0.0
            ay = 0.0
            az = 0.0
            theta *= 0.8
            omega *= 0.5

        self.state = np.array([y, z, vy, vz, theta, omega])

        # --- Update Telemetry Buffers ---
        self.buf_t.append(t)
        self.buf_z.append(z)
        self.buf_target_z.append(target_alt)
        self.buf_theta.append(np.degrees(theta))
        self.buf_target_theta.append(np.degrees(target_theta))
        self.buf_y.append(y)
        self.buf_esc.append(base_throttle_us)

        # Update Live Plots
        t_arr = list(self.buf_t)
        self.curve_alt.setData(t_arr, list(self.buf_z))
        self.curve_target_alt.setData(t_arr, list(self.buf_target_z))
        self.curve_theta.setData(t_arr, list(self.buf_theta))
        self.curve_target_theta.setData(t_arr, list(self.buf_target_theta))
        self.curve_pos_y.setData(t_arr, list(self.buf_y))
        self.curve_esc.setData(t_arr, list(self.buf_esc))

        # --- Update Trajectory Trail ---
        self.traj_y.append(y)
        self.traj_z.append(z)
        if len(self.traj_y) > 500:
            self.traj_y.pop(0)
            self.traj_z.pop(0)

        # --- Update UI Readouts & Animation ---
        self.lbl_t.setText(f"{t:.2f} s")
        self.lbl_alt.setText(f"{z:.3f} m")
        self.lbl_target_alt.setText(f"{target_alt:.3f} m")
        self.lbl_y.setText(f"{y:.3f} m")
        self.lbl_theta.setText(f"{np.degrees(theta):.2f} deg")
        self.lbl_target_theta.setText(f"{np.degrees(target_theta):.2f} deg")
        self.lbl_batt.setText(f"{self.battery_voltage:.2f} V")
        self.lbl_esc.setText(f"{base_throttle_us} us")

        # Update Graphics Item Transformation for Vehicle Body
        transform = QtGui.QTransform()
        transform.translate(y, z)
        transform.rotate(-np.degrees(theta))
        self.vehicle_item.setTransform(transform)
        self.cog_marker.setData([y], [z])

        # Thrust vector line coordinates (originating from the bottom motor at local z = -l)
        motor_y = y - self.l * np.sin(theta)
        motor_z = z - self.l * np.cos(theta)
        thrust_end_y = motor_y - (T_mag / (self.m * 9.81) * 0.5) * np.sin(effective_angle)
        thrust_end_z = motor_z + (T_mag / (self.m * 9.81) * 0.5) * np.cos(effective_angle)
        self.thrust_vector_line.setData([motor_y, thrust_end_y], [motor_z, thrust_end_z])

        self.trajectory_curve.setData(self.traj_y, self.traj_z)
        self.plot_2d.setXRange(y - 1.5, y + 1.5)

if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    simulator = TVCSimulatorGUI()
    simulator.show()
    sys.exit(app.exec_())