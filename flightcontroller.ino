#include <SPI.h>
#include <SD.h>
#include "SparkFun_BNO080_Arduino_Library.h"
#include <Adafruit_DPS310.h>
#include <INA228.h>
#include <Servo.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include <Arduino.h>
#include <MAVLink.h>

// ---------------------------------------------------------
// STARTUP & TELEMETRY CONFIGURATION FLAGS
// ---------------------------------------------------------
// Set to true to relax State 1 -> State 2 RTK gate from Fixed (4) to Fixed (4) OR Float (5).
bool ALLOW_RTK_FLOAT_START = true;

// Set to true before uploading if you need to recalibrate the ESCs.
bool calibrate_esc = false;

// Telemetry rate controls (user adjustable)
float E28_TELEMETRY_HZ = 5.0f;   // Max 5 Hz compact OTA stream (STATE + full GNGGA)
float SD_LOG_HZ        = 25.0f;  // Full telemetry logging to SD card root
float USB_TELEMETRY_HZ = 50.0f;  // Full CSV telemetry over USB Serial Monitor

// ---------------------------------------------------------
// IMU MODE, CALIBRATION & ROLL OFFSET CONFIGURATION
// ---------------------------------------------------------
enum ImuTestMode : uint8_t {
  MODE_9DOF_ONLY      = 0, // 9-DOF RotationVector throughout, no switching
  MODE_6DOF_ONLY      = 1, // 6-DOF GameRotationVector throughout, no switching
  MODE_9DOF_TO_6DOF   = 2  // 9-DOF until settled (hold after mag_acc>=2 & quat_acc_deg<5), then 6-DOF
};

ImuTestMode IMU_MODE = MODE_9DOF_TO_6DOF;

// User-changeable roll-only output offset (deg); does not alter pitch_deg or yaw_deg
float ROLL_OFFSET_DEG = -65.0f;

// Toggle magnetometer report output during 9-DOF runs (optional for mag_acc)
const bool ENABLE_MAG_STATUS_REPORT = true;

// User-adjustable hold time (ms) after accuracy criteria are met before switching 9-DOF -> 6-DOF
unsigned long SWITCH_HOLD_MS               = 10000UL;
const uint8_t       MIN_MAG_ACC                  = 2;
float               MAX_QUAT_ACC_DEG             = 30.0f;
const unsigned long MAG_SETTLE_MS                = 500UL;
const uint8_t       MAG_LATCH_SAMPLES            = 15;
const uint8_t       POST_SWITCH_DISCARD_SAMPLES  = 4;
const float         JUMP_WARN_DEG                = 15.0f;

// ---------------------------------------------------------
// HARDWARE DEFINITIONS
// ---------------------------------------------------------
#define BNO085_CS   10
#define BNO085_INT  9
#define BNO085_RST  8
#define DPS_CS      4

// --- TVC SERVO DEFINITIONS ---
#define SERVO_PITCH_PIN 6
#define SERVO_YAW_PIN   5

// --- ESC DEFINITIONS ---
#define ESC_TOP_PIN     2
#define ESC_BOT_PIN     3

// --- GNSS LC29H UART (Pins 0/1) ---
#define GNSS_SERIAL Serial1
#define LC29H_BAUD  460800UL

// --- EBYTE E28-2G4T20SX WIRELESS TELEMETRY DEFINITIONS (ntrip_e28dev_test.ino) ---
#define E28_NRST_PIN 7
#define E28_AUX_PIN  27
#define E28_M1_PIN   31  // M1 connected to Teensy Pin 31
#define E28_M0_PIN   32  // M0 connected to Teensy Pin 32
#define RADIO_SERIAL Serial7
#define E28_BAUD     57600UL

// 57600 baud, 100 kbps air rate, CHAN 0x18, OPTION 0x04
static const uint8_t E28_CONFIG_FRAME[6] = {
  0xC0, // Save parameters across power cycles
  0x00, // HEAD
  0x00, // ADDH
  0x25, // ADDL
  0x18, // CHAN
  0x04  // OPTION
};

Servo pitchServo;
Servo yawServo;
Servo escTop;
Servo escBot;

// --- FLIGHT STATE MACHINE ---
enum FlightState : uint8_t {
  STATE_STARTUP    = 1,
  STATE_PREFLIGHT  = 2,
  STATE_FLIGHT     = 3,
  STATE_POSTFLIGHT = 4
};

FlightState flight_state = STATE_STARTUP;
bool rtk_gate_satisfied = false;
bool imu_switch_gate_satisfied = false;
bool kill_latched = false;

// --- DATETIME & SD CARD LOGGING (OPTIONAL, MAIN FOLDER) ---
bool datetime_received = false;
char start_datetime[32] = {0};
bool sd_ready = false;
File sd_log_file;
unsigned long last_sd_log_us = 0;
unsigned long last_sd_flush_ms = 0;

// --- TIMERS: t_s (SCRIPT TIME) & t_f (FLIGHT TIME) ---
unsigned long script_start_micros = 0;
unsigned long flight_start_micros = 0;
bool flight_timer_started = false;
float t_s = 0.0f; // Script time in seconds
float t_f = 0.0f; // Flight time in seconds (starts at 0.0f on entry to State 3)

// --- MTF-01P Sensor Offset from Center of Mass (CoM) ---
const float SENSOR_OFFSET_X =  0.13f;
const float SENSOR_OFFSET_Y =  0.15f;
const float SENSOR_OFFSET_Z = -0.36f;

// Stats
float m = 1.232f;
float l = 0.35f;
float CoM_height = 0.57f;

// --- TVC KINEMATIC CONSTANTS ---
const float KIN_A = 12.0f;
const float KIN_B = 20.0f;
const float KIN_D = 32.0f;
const float KIN_D1 = 10.5f;
const float KIN_H = 43.5f;
const float KIN_C = 54.0f;

// --- OUTER POSITION PID TUNING & TARGETS ---
float pos_kp = 5.0f;
float pos_ki = 0.0f;
float pos_kd = 3.0f;

float target_px = 0.0f;
float target_py = 0.0f;

float pos_x_integral = 0.0f;
float pos_y_integral = 0.0f;

float prev_px_c = 0.0f;
float prev_py_c = 0.0f;
float vx_c_filtered = 0.0f;
float vy_c_filtered = 0.0f;

float prev_pitch_err = 0.0f;
float prev_yaw_err = 0.0f;

// --- TVC PID TUNING & LIMITS ---
float tvc_kp = 0.15f;
float tvc_ki = 0.0f;
float tvc_kd = 0.07f;
float d_lpf_alpha = 0.02f;

int servo_center_us_pitch = 1500;
int servo_center_us_yaw   = 1485;
int servo_limit_us        = 333;

int pitch_us = servo_center_us_pitch;
int yaw_us   = servo_center_us_yaw;
int escTop_us = 1000;
int escBot_us = 1000;

// TVC PID State Variables
float roll_deg  = 0.0f;
float pitch_deg = 0.0f;
float yaw_deg   = 0.0f;

float pitch_integral = 0.0f;
float yaw_integral   = 0.0f;
float prev_pitch_deg = 0.0f;
float prev_yaw_deg   = 0.0f;
float pitch_d_filtered = 0.0f;
float yaw_d_filtered   = 0.0f;
bool pid_first_run = true;

// --- ROLL PID TUNING & LIMITS ---
float roll_kp = 3.0f;
float roll_ki = 0.0f;
float roll_kd = 1.5f;

float roll_integral = 0.0f;
float prev_roll_deg = 0.0f;
float roll_d_filtered = 0.0f;
float prev_roll_out_deg = 0.0f;
bool has_prev_roll_out = false;

float ax_cmd = 0.0f;
float ay_cmd = 0.0f;
float target_pitch_deg = 0.0f;
float target_yaw_deg   = 0.0f;

// Initial orientation quaternions
float qw_init = 1.0f;
float qx_init = 0.0f;
float qy_init = 0.0f;
float qz_init = 0.0f;

// Active attitude quaternions
float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;

// --- BNO085 9-DOF -> 6-DOF SWITCHING & ROLL BRIDGE STATE ---
bool mag_mode_active = false;
bool switched_to_6dof_done = false;
bool switch_pending_bridge = false;
bool has_quat_sample = false;
uint8_t post_switch_discard_remaining = 0;

bool qual_criteria_met = false;
unsigned long qual_met_start_ms = 0;

bool has_9dof_ref = false;
float ref_9dof_w = 1.0f, ref_9dof_x = 0.0f, ref_9dof_y = 0.0f, ref_9dof_z = 0.0f;

bool mag_offset_ready = false;
uint8_t mag_sample_count = 0;
float mag_sin_sum = 0.0f;
float mag_cos_sum = 0.0f;
float mag_offset_deg = 0.0f;
float mag_offset_qw = 1.0f;
float mag_offset_qz = 0.0f;
unsigned long mag_enable_ms = 0;

uint8_t quat_acc = 0;
uint8_t mag_acc  = 0;
float quat_acc_deg = 0.0f;

// --- ALTITUDE PID TUNING & LIMITS ---
float alt_kp = 850.0f;
float alt_ki = 250.0f;
float alt_kd = 100.0f;

float alt_integral = 0.0f;
float prev_alt_error = 0.0f;
float alt_d_filtered = 0.0f;

float target_altitude = 1.0f;
int hover_throttle_us = 1800;
int max_throttle_us   = 2000;

unsigned long last_telemetry_time = 0;
unsigned long last_e28_telemetry_time = 0;
unsigned long last_e28_imu_time = 0;

// --- ToF (Distance) Variables ---
float tof_distance_m = 0.0f;
uint8_t tof_strength = 0;
uint8_t tof_precision = 0;
unsigned long last_tof_ms = 0;
const unsigned long TOF_TIMEOUT_MS = 250;

// --- LC29H GNSS / RTK Variables ---
int gnss_fix_quality = 0;
int gnss_sats = 0;
double gnss_lat_deg = 0.0;
double gnss_lon_deg = 0.0;
float gnss_alt_msl = 0.0f;
bool gnss_has_fix = false;
bool gnss_origin_stored = false;
double gnss_origin_lat = 0.0;
double gnss_origin_lon = 0.0;
float gnss_origin_alt = 0.0f;
float gnss_local_x = 0.0f;
float gnss_local_y = 0.0f;
float gnss_local_z = 0.0f;
char last_gngga[160] = {0};
bool has_gngga = false;

float R00 = 1.0f, R01 = 0.0f, R02 = 0.0f;
float R10 = 0.0f, R11 = 1.0f, R12 = 0.0f;
float R20 = 0.0f, R21 = 0.0f, R22 = 1.0f;
float delta_p_x = 0.0f;
float delta_p_y = 0.0f;

float px_c = 0.0f;
float py_c = 0.0f;
float pos_lpf_alpha = 0.03f;

bool has_taken_off = false;

bool alt_bias_calculated = false;
bool calibration_initialized = false;
unsigned long calibration_start_micros = 0;
float alt_sum = 0.0f;
int alt_sample_count = 0;
float alt_bias = 0.0f;
float current_alt = CoM_height;

bool has_reached_altitude_peak = false;
bool post_flight_lock = false;

float px_bias = 0.0f;
float py_bias = 0.0f;

unsigned long last_xy_micros = 0;
unsigned long last_tvc_micros = 0;
unsigned long last_esc_micros = 0;
unsigned long last_ina_micros = 0;

unsigned long dt_xy_interval_us = 0;
unsigned long dt_tvc_interval_us = 0;
unsigned long dt_esc_interval_us = 0;

unsigned long last_pos_loop_micros = 0;
const unsigned long POS_LOOP_INTERVAL_US = 20000;

BNO080 myIMU;
Adafruit_DPS310 dps;
INA228 ina(0x45);

float battery_voltage = 0.0f;
float battery_current = 0.0f;
float battery_power   = 0.0f;

class StateEstimator6D {
public:
  float x[6] = {0.0f, 0.0f, CoM_height, 0.0f, 0.0f, 0.0f};
  float P[6][6] = {0.0f};

  float Q_p = 0.0001f;
  float Q_v = 0.02f;

  float R_z_tof     = 0.50f;
  float R_z_gnss    = 1.50f;
  float R_xy_gnss   = 1.25f;

  StateEstimator6D() {
    for (int i = 0; i < 6; i++) P[i][i] = 1.0f;
  }

  void resetPlanarState() {
    x[0] = 0.0f;
    x[1] = 0.0f;
    x[3] = 0.0f;
    x[4] = 0.0f;
  }

  void setAltitudeState(float z_val) {
    x[2] = z_val;
    x[5] = 0.0f;
  }

  void predict(float ax, float ay, float az, float dt, float qw, float qx, float qy, float qz) {
    float dt2 = dt * dt;
    float qx2 = qx * qx, qy2 = qy * qy, qz2 = qz * qz;

    float R00 = 1.0f - 2.0f * (qy2 + qz2);
    float R01 = 2.0f * (qx * qy - qw * qz);
    float R02 = 2.0f * (qx * qz + qw * qy);

    float R10 = 2.0f * (qx * qy + qw * qz);
    float R11 = 1.0f - 2.0f * (qx2 + qz2);
    float R12 = 2.0f * (qy * qz - qw * qx);

    float R20 = 2.0f * (qx * qz - qw * qy);
    float R21 = 2.0f * (qy * qz + qw * qx);
    float R22 = 1.0f - 2.0f * (qx2 + qy2);

    float ax_e = R00 * ax + R01 * ay + R02 * az;
    float ay_e = R10 * ax + R11 * ay + R12 * az;
    float az_e = R20 * ax + R21 * ay + R22 * az;

    float x_pred[6];
    x_pred[0] = x[0] + x[3] * dt + 0.5f * ax_e * dt2;
    x_pred[1] = x[1] + x[4] * dt + 0.5f * ay_e * dt2;
    x_pred[2] = x[2] + x[5] * dt + 0.5f * az_e * dt2;
    x_pred[3] = x[3] + ax_e * dt;
    x_pred[4] = x[4] + ay_e * dt;
    x_pred[5] = x[5] + az_e * dt;

    float F[6][6] = {0.0f};
    for (int i = 0; i < 6; i++) F[i][i] = 1.0f;
    F[0][3] = dt;
    F[1][4] = dt;
    F[2][5] = dt;

    float FP[6][6] = {0.0f};
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) {
        FP[i][j] = F[i][0]*P[0][j] + F[i][1]*P[1][j] + F[i][2]*P[2][j] +
                   F[i][3]*P[3][j] + F[i][4]*P[4][j] + F[i][5]*P[5][j];
      }
    }

    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) {
        P[i][j] = FP[i][0]*F[j][0] + FP[i][1]*F[j][1] + FP[i][2]*F[j][2] +
                  FP[i][3]*F[j][3] + FP[i][4]*F[j][4] + FP[i][5]*F[j][5];
      }
    }

    for (int i = 0; i < 3; i++) P[i][i] += Q_p;
    for (int i = 3; i < 6; i++) P[i][i] += Q_v;
    for (int i = 0; i < 6; i++) x[i] = x_pred[i];
  }

  void updateScalarZ(float z_meas, float R_meas) {
    float y = z_meas - x[2];
    float S = P[2][2] + R_meas;
    if (fabsf(S) < 1e-6f) return;

    float K[6];
    for (int i = 0; i < 6; i++) K[i] = P[i][2] / S;
    for (int i = 0; i < 6; i++) x[i] += K[i] * y;

    float P_new[6][6];
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) {
        P_new[i][j] = P[i][j] - K[i] * P[2][j];
      }
    }
    memcpy(P, P_new, sizeof(P));
  }

  void updateAltitude(float tof_distance_m, float qw, float qx, float qy, float qz) {
    if (tof_distance_m > 15.0f) {
      tof_distance_m /= 100.0f;
    }
    float R20 = 2.0f * (qx * qz - qw * qy);
    float R21 = 2.0f * (qy * qz + qw * qx);
    float R22 = 1.0f - 2.0f * (qx * qx + qy * qy);
    float z_meas = (tof_distance_m * R22) - (R20 * SENSOR_OFFSET_X + R21 * SENSOR_OFFSET_Y + R22 * SENSOR_OFFSET_Z);
    updateScalarZ(z_meas, R_z_tof);
  }

  void updateGNSSAltitude(float gnss_z_nwu_m, int fix_quality) {
    float r_var = R_z_gnss;
    if (fix_quality == 4) r_var = 0.65f;
    else if (fix_quality == 5) r_var = 1.25f;
    updateScalarZ(gnss_z_nwu_m, r_var);
  }

  void updateGNSSXY(float north_m, float west_m, int fix_quality) {
    float r_xy = R_xy_gnss;
    if (fix_quality == 4) r_xy = 0.50f;
    else if (fix_quality == 5) r_xy = 1.25f;

    float y_innov[2] = {north_m - x[0], west_m - x[1]};
    float S[2][2] = {
      {P[0][0] + r_xy, P[0][1]},
      {P[1][0], P[1][1] + r_xy}
    };

    float det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
    if (fabsf(det) < 1e-6f) return;

    float S_inv[2][2] = {
      { S[1][1] / det, -S[0][1] / det},
      {-S[1][0] / det,  S[0][0] / det}
    };

    float K[6][2];
    for (int i = 0; i < 6; i++) {
      K[i][0] = P[i][0] * S_inv[0][0] + P[i][1] * S_inv[1][0];
      K[i][1] = P[i][0] * S_inv[0][1] + P[i][1] * S_inv[1][1];
    }
    for (int i = 0; i < 6; i++) {
      x[i] += K[i][0] * y_innov[0] + K[i][1] * y_innov[1];
    }

    float P_new[6][6];
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) {
        P_new[i][j] = P[i][j] - (K[i][0] * P[0][j] + K[i][1] * P[1][j]);
      }
    }
    memcpy(P, P_new, sizeof(P));
  }
};

StateEstimator6D kalman;

float imu_vel = 0.0f;
float imu_alt = 0.0f;
float baro_alt = 0.0f;
float baselinePressure = 101325.0f;
float baselineTemp = 0.0f;
float tempCompCoef = 0.0f;
unsigned long prev_imu_time = 0;

// ---------------------------------------------------------
// IMU ORIENTATION & MODE-BRIDGE HELPERS (from fc_imu_test.ino)
// ---------------------------------------------------------
static float wrapDeg180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

static void quatNormalize(float &w, float &x, float &y, float &z) {
  float norm = sqrtf(w * w + x * x + y * y + z * z);
  if (norm > 0.0f) {
    w /= norm; x /= norm; y /= norm; z /= norm;
  } else {
    w = 1.0f; x = 0.0f; y = 0.0f; z = 0.0f;
  }
}

static void quatMultiply(float aw, float ax, float ay, float az,
                         float bw, float bx, float by, float bz,
                         float &ow, float &ox, float &oy, float &oz) {
  ow = aw * bw - ax * bx - ay * by - az * bz;
  ox = aw * bx + ax * bw + ay * bz - az * by;
  oy = aw * by - ax * bz + ay * bw + az * bx;
  oz = aw * bz + ax * by - ay * bx + az * bw;
  quatNormalize(ow, ox, oy, oz);
}

static void enableImu6DofMode() {
  myIMU.enableRotationVector(0);
  myIMU.enableMagnetometer(0);
  myIMU.enableGameRotationVector(2);
  myIMU.enableLinearAccelerometer(2);
  myIMU.enableGyro(2);
  mag_mode_active = false;
  mag_acc = 0;
  post_switch_discard_remaining = POST_SWITCH_DISCARD_SAMPLES;
}

static void enableImuMagNorthMode() {
  myIMU.enableGameRotationVector(0);
  myIMU.enableRotationVector(2);
  if (ENABLE_MAG_STATUS_REPORT) {
    myIMU.enableMagnetometer(50); // 20 Hz status check without flooding SPI
  }
  myIMU.enableLinearAccelerometer(2);
  myIMU.enableGyro(2);
  mag_mode_active = true;
  mag_enable_ms = millis();
  mag_sample_count = 0;
  mag_sin_sum = 0.0f;
  mag_cos_sum = 0.0f;
  post_switch_discard_remaining = 0;
}

static void applyBnoMountRotation(float raw_qw, float raw_qx, float raw_qy, float raw_qz,
                                  float &out_qw, float &out_qx, float &out_qy, float &out_qz) {
  const float m_w = 0.7071068f;
  const float m_y = 0.7071068f;
  out_qw = raw_qw * m_w - raw_qy * m_y;
  out_qx = raw_qx * m_w - raw_qz * m_y;
  out_qy = raw_qw * m_y + raw_qy * m_w;
  out_qz = raw_qx * m_y + raw_qz * m_w;
  float norm = sqrtf(out_qw * out_qw + out_qx * out_qx + out_qy * out_qy + out_qz * out_qz);
  if (norm > 0.0f) {
    out_qw /= norm;
    out_qx /= norm;
    out_qy /= norm;
    out_qz /= norm;
  }
}

static float extractZAngleRad(float w, float x, float y, float z) {
  return atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

static void isolateZAxisQuaternion(float aw, float ax, float ay, float az,
                                   float &zw, float &zz, float &z_deg) {
  (void)ax;
  (void)ay;
  float len = sqrtf(aw * aw + az * az);
  if (len < 1e-6f) {
    zw = 1.0f;
    zz = 0.0f;
    z_deg = 0.0f;
    return;
  }
  zw = aw / len;
  zz = az / len;
  if (zw < 0.0f) {
    zw = -zw;
    zz = -zz;
  }
  float angle_rad = 2.0f * atan2f(zz, zw);
  zw = cosf(0.5f * angle_rad);
  zz = sinf(0.5f * angle_rad);
  z_deg = wrapDeg180(angle_rad * (180.0f / PI));
}

static void applyQuaternionZOffset(float off_w, float off_z,
                                   float &q_w, float &q_x, float &q_y, float &q_z) {
  float ow = off_w * q_w - off_z * q_z;
  float ox = off_w * q_x - off_z * q_y;
  float oy = off_w * q_y + off_z * q_x;
  float oz = off_w * q_z + off_z * q_w;
  float norm = sqrtf(ow * ow + ox * ox + oy * oy + oz * oz);
  if (norm > 0.0f) {
    q_w = ow / norm;
    q_x = ox / norm;
    q_y = oy / norm;
    q_z = oz / norm;
  }
}

static void computeEulerDeg(float w, float x, float y, float z,
                            float &out_roll, float &out_pitch, float &out_yaw) {
  float roll_rad  = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
  float sin_pitch = constrain(2.0f * (w * y - z * x), -1.0f, 1.0f);
  float pitch_rad = asinf(sin_pitch);
  float yaw_rad   = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

  out_roll  = roll_rad  * (180.0f / PI);
  out_pitch = pitch_rad * (180.0f / PI);
  out_yaw   = yaw_rad   * (180.0f / PI);
}

static void applyModeReport(uint8_t mode) {
  if (mode == MODE_6DOF_ONLY) {
    enableImu6DofMode();
  } else {
    enableImuMagNorthMode();
  }
}

static bool processImuSample(unsigned long now_ms, float &accel_x, float &accel_y, float &accel_z, bool &discarded) {
  discarded = false;
  if (!myIMU.dataAvailable()) return false;

  quat_acc = myIMU.getQuatAccuracy();
  quat_acc_deg = myIMU.getQuatRadianAccuracy() * (180.0f / PI);
  if (mag_mode_active && ENABLE_MAG_STATUS_REPORT) {
    mag_acc = myIMU.getMagAccuracy();
  }
  has_quat_sample = true;

  float raw_qw = myIMU.getQuatReal();
  float raw_qx = myIMU.getQuatI();
  float raw_qy = myIMU.getQuatJ();
  float raw_qz = myIMU.getQuatK();

  float mqw, mqx, mqy, mqz;
  applyBnoMountRotation(raw_qw, raw_qx, raw_qy, raw_qz,
                        mqw, mqx, mqy, mqz);

  if (!mag_mode_active && post_switch_discard_remaining > 0) {
    post_switch_discard_remaining--;
    discarded = true;
    return false;
  }

  accel_x = -myIMU.getLinAccelZ();
  accel_y =  myIMU.getLinAccelY();
  accel_z =  myIMU.getLinAccelX();

  if (mag_mode_active) {
    ref_9dof_w = mqw;
    ref_9dof_x = mqx;
    ref_9dof_y = mqy;
    ref_9dof_z = mqz;
    has_9dof_ref = true;

    if (IMU_MODE == MODE_9DOF_TO_6DOF && !switched_to_6dof_done && !mag_offset_ready) {
      if (now_ms - mag_enable_ms >= MAG_SETTLE_MS) {
        float z_rad = extractZAngleRad(mqw, mqx, mqy, mqz);
        mag_sin_sum += sinf(z_rad);
        mag_cos_sum += cosf(z_rad);
        mag_sample_count++;

        if (mag_sample_count >= MAG_LATCH_SAMPLES) {
          float mean_z_rad = atan2f(mag_sin_sum, mag_cos_sum);
          mag_offset_deg = wrapDeg180(mean_z_rad * (180.0f / PI));
        }
      }
    }

    qw = mqw; qx = mqx; qy = mqy; qz = mqz;
  } else {
    if (IMU_MODE == MODE_9DOF_TO_6DOF && switched_to_6dof_done && switch_pending_bridge && has_9dof_ref) {
      float align_w, align_x, align_y, align_z;
      quatMultiply(ref_9dof_w, ref_9dof_x, ref_9dof_y, ref_9dof_z,
                   mqw, -mqx, -mqy, -mqz,
                   align_w, align_x, align_y, align_z);

      isolateZAxisQuaternion(align_w, align_x, align_y, align_z,
                             mag_offset_qw, mag_offset_qz, mag_offset_deg);
      mag_offset_ready = true;
      switch_pending_bridge = false;
      Serial.printf("# Latched 6-DOF Z offset: %.2f deg (quat_acc=%u, mag_acc=%u)\n",
                    mag_offset_deg, quat_acc, mag_acc);
    }

    qw = mqw; qx = mqx; qy = mqy; qz = mqz;
    if (IMU_MODE == MODE_9DOF_TO_6DOF && switched_to_6dof_done && mag_offset_ready) {
      applyQuaternionZOffset(mag_offset_qw, mag_offset_qz, qw, qx, qy, qz);
    }
  }

  computeEulerDeg(qw, qx, qy, qz, roll_deg, pitch_deg, yaw_deg);
  float roll_out_deg = wrapDeg180(roll_deg + ROLL_OFFSET_DEG);
  if (has_prev_roll_out && fabsf(wrapDeg180(roll_out_deg - prev_roll_out_deg)) > JUMP_WARN_DEG) {
    Serial.printf("# JUMP t=%.3f raw_qz=%.4f mqz=%.4f qz=%.4f roll=%.2f->%.2f\n",
                  (now_ms - script_start_micros / 1000UL) * 1e-3f,
                  raw_qz, mqz, qz, prev_roll_out_deg, roll_out_deg);
  }
  prev_roll_out_deg = roll_out_deg;
  has_prev_roll_out = true;
  roll_deg = roll_out_deg;

  return true;
}

float thrust(float voltage, float throttle_fraction) {
  float th = constrain(throttle_fraction, 0.0f, 1.0f);
  return (voltage / 12.6f) * (2.48f * th - 0.8f);
}

float throttle_cmd(float target_thrust_kg, float voltage) {
  if (voltage < 5.0f) voltage = 12.6f;
  float th = ((target_thrust_kg * 12.6f / voltage) + 0.8f) / 2.48f;
  return constrain(th, 0.0f, 1.0f);
}

void calculateInverseKinematics(float gimbal_pitch_rad, float gimbal_yaw_rad, float &servo_phi_deg, float &servo_theta_deg) {
  float cp = cos(gimbal_pitch_rad);
  float sp = sin(gimbal_pitch_rad);
  float cy = cos(gimbal_yaw_rad);
  float sy = -sin(gimbal_yaw_rad);

  float R00 = cy;       float R01 = 0.0f; float R02 = sy;
  float R10 = sp * -sy; float r11 = cp;   float R12 = sp * cy;
  float R20 = cp * -sy; float R21 = -sp;  float R22 = cp * cy;
  (void)r11;

  float m_xx = R00 * KIN_D + R02 * (-KIN_D1);
  float m_xy = R10 * KIN_D + R12 * (-KIN_D1);
  float m_xz = R20 * KIN_D + R22 * (-KIN_D1);

  float m_yx = R01 * KIN_D + R02 * (-KIN_D1);
  float m_yy = cp  * KIN_D + R12 * (-KIN_D1);
  float m_yz = R21 * KIN_D + R22 * (-KIN_D1);

  float A_phi = 2.0f * KIN_B * (m_xz - KIN_H);
  float B_phi = -2.0f * KIN_B * (m_xx - KIN_A);
  float C_phi = (KIN_B*KIN_B) + (m_xx - KIN_A)*(m_xx - KIN_A) + (m_xy*m_xy) + (m_xz - KIN_H)*(m_xz - KIN_H) - (KIN_C*KIN_C);

  float max_C_phi = sqrt((A_phi * A_phi) + (B_phi * B_phi));
  if (C_phi > max_C_phi) C_phi = max_C_phi;
  if (C_phi < -max_C_phi) C_phi = -max_C_phi;

  float disc_phi = (A_phi*A_phi) + (B_phi*B_phi) - (C_phi*C_phi);
  if (disc_phi < 0) disc_phi = 0.0f;
  float phi_rad = 2.0f * atan2(-A_phi - sqrt(disc_phi), C_phi - B_phi);

  float A_theta = 2.0f * KIN_B * (m_yz - KIN_H);
  float B_theta = -2.0f * KIN_B * (m_yy - KIN_A);
  float C_theta = (KIN_B*KIN_B) + (m_yx*m_yx) + (m_yy - KIN_A)*(m_yy - KIN_A) + (m_yz - KIN_H)*(m_yz - KIN_H) - (KIN_C*KIN_C);

  float max_C_theta = sqrt((A_theta * A_theta) + (B_theta * B_theta));
  if (C_theta > max_C_theta) C_theta = max_C_theta;
  if (C_theta < -max_C_theta) C_theta = -max_C_theta;

  float disc_theta = (A_theta*A_theta) + (B_theta*B_theta) - (C_theta*C_theta);
  if (disc_theta < 0) disc_theta = 0.0f;
  float theta_rad = 2.0f * atan2(-A_theta - sqrt(disc_theta), C_theta - B_theta);

  servo_phi_deg = phi_rad * (180.0f / PI);
  servo_theta_deg = theta_rad * (180.0f / PI);
}

static bool waitForAuxHighNonFatal(unsigned long timeoutMs) {
  unsigned long t0 = millis();
  while (digitalRead(E28_AUX_PIN) == LOW) {
    if (millis() - t0 >= timeoutMs) return false;
    delay(5);
  }
  return true;
}

static void pulseResetNonFatal() {
  pinMode(E28_NRST_PIN, OUTPUT);
  digitalWrite(E28_NRST_PIN, LOW);
  delay(20);
  digitalWrite(E28_NRST_PIN, HIGH);
  delay(150);
}

static void flushRadioRx() {
  while (RADIO_SERIAL.available() > 0) RADIO_SERIAL.read();
}

static int readFrameWithGap(uint8_t *outBuf, size_t maxLen, unsigned long firstByteTimeoutMs, unsigned long interByteGapMs) {
  unsigned long start = millis();
  while (RADIO_SERIAL.available() == 0) {
    if (millis() - start >= firstByteTimeoutMs) return 0;
    delay(2);
  }
  size_t count = 0;
  unsigned long lastByteTime = millis();
  while (count < maxLen) {
    while (RADIO_SERIAL.available() > 0 && count < maxLen) {
      outBuf[count++] = (uint8_t)RADIO_SERIAL.read();
      lastByteTime = millis();
    }
    if ((millis() - lastByteTime) >= interByteGapMs) break;
    delay(2);
  }
  return (int)count;
}

static void printHexFrame(const uint8_t *buf, int len) {
  for (int i = 0; i < len; i++) {
    Serial.printf("0x%02X%s", buf[i], (i < len - 1) ? " " : "");
  }
}

static void setupE28TransparentLink() {
  pinMode(E28_AUX_PIN, INPUT);
  pinMode(E28_M0_PIN, OUTPUT);
  pinMode(E28_M1_PIN, OUTPUT);

  digitalWrite(E28_M0_PIN, HIGH);
  digitalWrite(E28_M1_PIN, HIGH);
  delay(150);

  pulseResetNonFatal();

  if (!waitForAuxHighNonFatal(1500)) {
    Serial.printf("[E28 WARN] AUX stayed LOW in Config Mode (pin=%d)\n", digitalRead(E28_AUX_PIN));
  }

  RADIO_SERIAL.end();
  delay(25);
  RADIO_SERIAL.begin(E28_BAUD, SERIAL_8N1);
  delay(50);
  flushRadioRx();

  Serial.print("[E28 CFG WRITE] ");
  printHexFrame(E28_CONFIG_FRAME, sizeof(E28_CONFIG_FRAME));
  Serial.println();
  RADIO_SERIAL.write(E28_CONFIG_FRAME, sizeof(E28_CONFIG_FRAME));
  RADIO_SERIAL.flush();

  uint8_t rx[32];
  int n = readFrameWithGap(rx, sizeof(rx), 400, 40);
  if (n > 0) {
    Serial.print("[E28 CFG WRITE RX] ");
    printHexFrame(rx, n);
    Serial.println();
  }

  delay(120);

  const uint8_t readCmd[3] = { 0xC1, 0xC1, 0xC1 };
  flushRadioRx();
  RADIO_SERIAL.write(readCmd, sizeof(readCmd));
  RADIO_SERIAL.flush();

  n = readFrameWithGap(rx, sizeof(rx), 4000, 400);
  Serial.print("[E28 CFG CONFIRM] ");
  if (n > 0) {
    printHexFrame(rx, n);
    Serial.println();
  } else {
    Serial.println("<timeout>");
  }

  digitalWrite(E28_M0_PIN, LOW);
  digitalWrite(E28_M1_PIN, LOW);
  delay(150);

  if (!waitForAuxHighNonFatal(1000)) {
    Serial.printf("[E28 WARN] AUX did not go HIGH in Normal Mode (pin=%d)\n", digitalRead(E28_AUX_PIN));
  }

  RADIO_SERIAL.end();
  delay(25);
  RADIO_SERIAL.begin(E28_BAUD, SERIAL_8N1);
  delay(50);
  flushRadioRx();
}

static void sanitizeDatetimeForFilename(const char *src, char *dst, size_t dstLen) {
  size_t j = 0;
  for (size_t i = 0; src[i] != '\0' && j < dstLen - 1; i++) {
    char c = src[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
      dst[j++] = c;
    } else if (c == ':' || c == '/' || c == ' ') {
      dst[j++] = '_';
    }
  }
  dst[j] = '\0';
}

static void openTelemetrySDFile(const char *dtStr) {
#if defined(BUILTIN_SDCARD)
  if (flight_state < STATE_PREFLIGHT) return;
  if (sd_ready) return;
  if (!SD.begin(BUILTIN_SDCARD)) {
    sd_ready = false;
    Serial.println("[SD] Not detected; skipping SD logging.");
    return;
  }
  char cleanDt[32] = {0};
  sanitizeDatetimeForFilename(dtStr, cleanDt, sizeof(cleanDt));
  if (cleanDt[0] == '\0') strncpy(cleanDt, "unknown", sizeof(cleanDt) - 1);

  char fname[64] = {0};
  snprintf(fname, sizeof(fname), "telemetry_%s.csv", cleanDt);

  sd_log_file = SD.open(fname, FILE_WRITE);
  if (!sd_log_file) {
    sd_ready = false;
    Serial.printf("[SD] Failed to open /%s; skipping SD logging.\n", fname);
    return;
  }
  sd_ready = true;
  sd_log_file.println(
    "t_s,t_f,state,fix,sats,qw,qx,qy,qz,pitch_deg,yaw_deg,roll_deg,"
    "pitch_d,yaw_d,roll_d,alt,esc_top_us,esc_bot_us,servo_pitch_us,servo_yaw_us,"
    "px_c,py_c,target_pitch_deg,target_yaw_deg,target_altitude,"
    "dt_xy_us,dt_tvc_us,dt_esc_us,batt_v,batt_i,batt_p"
  );
  sd_log_file.flush();
  last_sd_flush_ms = millis();
  Serial.printf("[SD] Logging to /%s\n", fname);
#else
  (void)dtStr;
  sd_ready = false;
#endif
}

static double nmeaToDeg(const char *field, char hemi) {
  if (!field || field[0] == '\0') return NAN;
  double val = atof(field);
  int deg = (int)(val / 100.0);
  double mins = val - (deg * 100.0);
  double out = deg + mins / 60.0;
  if (hemi == 'S' || hemi == 'W') out = -out;
  return out;
}

static void parseAndFuseGNGGA(const char *sentence) {
  strncpy(last_gngga, sentence, sizeof(last_gngga) - 1);
  last_gngga[sizeof(last_gngga) - 1] = '\0';
  has_gngga = (last_gngga[0] == '$');

  char copy[160];
  strncpy(copy, sentence, sizeof(copy) - 1);
  copy[sizeof(copy) - 1] = '\0';
  char *star = strchr(copy, '*');
  if (star) *star = '\0';

  char *fields[16] = {nullptr};
  int fcount = 0;
  char *p = copy;
  while (p && fcount < 16) {
    fields[fcount++] = p;
    char *comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }

  if (fcount >= 10) {
    double lat = nmeaToDeg(fields[2], fields[3] ? fields[3][0] : 'N');
    double lon = nmeaToDeg(fields[4], fields[5] ? fields[5][0] : 'E');
    int fix_q  = fields[6] ? atoi(fields[6]) : 0;
    int sats   = fields[7] ? atoi(fields[7]) : 0;
    float alt  = (fields[9] && fields[9][0] != '\0') ? (float)atof(fields[9]) : gnss_alt_msl;

    gnss_fix_quality = fix_q;
    gnss_sats = sats;
    gnss_has_fix = (fix_q >= 1) && !isnan(lat) && !isnan(lon);

    if (gnss_has_fix) {
      gnss_lat_deg = lat;
      gnss_lon_deg = lon;
      gnss_alt_msl = alt;

      if (gnss_origin_stored) {
        const double R_EARTH = 6378137.0;
        double d_lat = (lat - gnss_origin_lat) * (PI / 180.0);
        double d_lon = (lon - gnss_origin_lon) * (PI / 180.0);
        gnss_local_x = (float)(d_lat * R_EARTH);
        gnss_local_y = (float)(-(d_lon * R_EARTH * cos(gnss_origin_lat * (PI / 180.0))));
        gnss_local_z = CoM_height + (alt - gnss_origin_alt);

        kalman.updateGNSSXY(gnss_local_x, gnss_local_y, gnss_fix_quality);

        bool tof_available = (millis() - last_tof_ms) <= TOF_TIMEOUT_MS && tof_distance_m > 0.05f;
        if (!tof_available) {
          kalman.updateGNSSAltitude(gnss_local_z, gnss_fix_quality);
        }
      }
    }
  }
}

static void handleRadioCommandLine(const char *line) {
  if (strncmp(line, "CMD:DATETIME:", 13) == 0) {
    const char *dtVal = line + 13;
    if (dtVal[0] != '\0') {
      strncpy(start_datetime, dtVal, sizeof(start_datetime) - 1);
      start_datetime[sizeof(start_datetime) - 1] = '\0';
      if (!datetime_received) {
        datetime_received = true;
      }
      if (flight_state >= STATE_PREFLIGHT && !sd_ready) {
        openTelemetrySDFile(start_datetime);
      }
    }
  } else if (strcmp(line, "CMD:LIFTOFF") == 0) {
    if (flight_state == STATE_PREFLIGHT && !kill_latched) {
      flight_state = STATE_FLIGHT;
      flight_start_micros = micros();
      flight_timer_started = true;
      t_f = 0.0f;
      has_taken_off = false;
      has_reached_altitude_peak = false;
      post_flight_lock = false;
      kalman.resetPlanarState();
      kalman.setAltitudeState(CoM_height);
      current_alt = CoM_height;
      pid_first_run = true;
    }
  } else if (strcmp(line, "CMD:KILL") == 0) {
    kill_latched = true;
    flight_state = STATE_POSTFLIGHT;
    post_flight_lock = true;
    escTop_us = 1000;
    escBot_us = 1000;
    pitch_us = servo_center_us_pitch;
    yaw_us   = servo_center_us_yaw;
    escTop.writeMicroseconds(1000);
    escBot.writeMicroseconds(1000);
    pitchServo.writeMicroseconds(pitch_us);
    yawServo.writeMicroseconds(yaw_us);
  }
}

static void pollRadioCommandsAndGNSS() {
  static char cmdBuf[64];
  static uint8_t cmdIdx = 0;
  static const char *CMD_PREFIX = "CMD:";
  static size_t prefixMatch = 0;
  static bool capturingCmd = false;

  while (RADIO_SERIAL.available() > 0) {
    uint8_t b = (uint8_t)RADIO_SERIAL.read();
    GNSS_SERIAL.write(b);

    char c = (char)b;
    if (!capturingCmd) {
      if (c == CMD_PREFIX[prefixMatch]) {
        prefixMatch++;
        if (prefixMatch == 4) {
          memcpy(cmdBuf, CMD_PREFIX, 4);
          cmdIdx = 4;
          prefixMatch = 0;
          capturingCmd = true;
        }
      } else {
        prefixMatch = (c == CMD_PREFIX[0]) ? 1 : 0;
      }
    } else {
      if (c == '\n') {
        cmdBuf[cmdIdx] = '\0';
        handleRadioCommandLine(cmdBuf);
        cmdIdx = 0;
        capturingCmd = false;
      } else if (c != '\r') {
        if (cmdIdx < sizeof(cmdBuf) - 1) {
          cmdBuf[cmdIdx++] = c;
        } else {
          cmdIdx = 0;
          capturingCmd = false;
        }
      }
    }
  }

  static char nmeaBuf[160];
  static uint8_t nmeaIdx = 0;
  while (GNSS_SERIAL.available() > 0) {
    char c = (char)GNSS_SERIAL.read();
    if (c == '\n') {
      nmeaBuf[nmeaIdx] = '\0';
      if (strncmp(nmeaBuf, "$GNGGA", 6) == 0 || strncmp(nmeaBuf, "$GPGGA", 6) == 0) {
        parseAndFuseGNGGA(nmeaBuf);
      }
      nmeaIdx = 0;
    } else if (c != '\r' && nmeaIdx < sizeof(nmeaBuf) - 1) {
      nmeaBuf[nmeaIdx++] = c;
    }
  }
}

static void pollToFAltitude() {
  mavlink_message_t msg;
  mavlink_status_t status;
  while (Serial4.available() > 0) {
    uint8_t c = Serial4.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      if (msg.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR) {
        mavlink_distance_sensor_t dist;
        mavlink_msg_distance_sensor_decode(&msg, &dist);
        tof_distance_m = (float)dist.current_distance / 100.0f;
        tof_strength   = dist.signal_quality;
        tof_precision  = dist.covariance;
        last_tof_ms    = millis();
        kalman.updateAltitude(tof_distance_m, qw, qx, qy, qz);
        if (gnss_has_fix && gnss_origin_stored) {
          kalman.updateGNSSAltitude(gnss_local_z, gnss_fix_quality);
        }
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);

  Wire.begin();
  if (!ina.begin()) {
    Serial.println("WARNING: Matek I2C-INA-BM not detected!");
  } else {
    ina.setMaxCurrentShunt(204.8f, 0.0002f);
  }

  pitchServo.attach(SERVO_PITCH_PIN);
  yawServo.attach(SERVO_YAW_PIN);
  pitchServo.writeMicroseconds(servo_center_us_pitch);
  yawServo.writeMicroseconds(servo_center_us_yaw);

  escTop.attach(ESC_TOP_PIN);
  escBot.attach(ESC_BOT_PIN);
  if (calibrate_esc) {
    escTop.writeMicroseconds(2000);
    escBot.writeMicroseconds(2000);
    for (int i = 10; i > 0; i--) delay(1000);
    escTop.writeMicroseconds(1000);
    escBot.writeMicroseconds(1000);
    for (int i = 4; i > 0; i--) delay(1000);
  } else {
    escTop.writeMicroseconds(1000);
    escBot.writeMicroseconds(1000);
    delay(4000);
  }

  pinMode(BNO085_CS, OUTPUT);
  pinMode(DPS_CS, OUTPUT);
  digitalWrite(BNO085_CS, HIGH);
  digitalWrite(DPS_CS, HIGH);
  pinMode(BNO085_RST, OUTPUT);
  digitalWrite(BNO085_RST, HIGH);
  pinMode(BNO085_INT, INPUT_PULLUP);
  SPI.begin();

  if (!dps.begin_SPI(DPS_CS)) {
    Serial.println("WARNING: DPS310 not detected!");
  } else {
    dps.configurePressure(DPS310_64HZ, DPS310_64SAMPLES);
    dps.configureTemperature(DPS310_64HZ, DPS310_64SAMPLES);
  }

  if (!myIMU.beginSPI(BNO085_CS, 255, BNO085_INT, BNO085_RST, 3000000)) {
    Serial.println("WARNING: BNO085 not detected!");
  } else {
    applyModeReport(IMU_MODE);
  }

  unsigned long startTime = millis();
  while (millis() - startTime < 2000) {
    if (myIMU.dataAvailable()) prev_imu_time = micros();
  }

  if (myIMU.dataAvailable()) {
    qw_init = myIMU.getQuatReal();
    qx_init = myIMU.getQuatI();
    qy_init = myIMU.getQuatJ();
    qz_init = myIMU.getQuatK();
  }

  unsigned long pressureTimeout = millis();
  sensors_event_t temp_event, pressure_event;
  while (!dps.getEvents(&temp_event, &pressure_event)) {
    if (millis() - pressureTimeout > 3000) {
      pressure_event.pressure = 1013.25f;
      temp_event.temperature = 25.0f;
      break;
    }
    delay(10);
  }
  baselinePressure = pressure_event.pressure;
  baselineTemp = temp_event.temperature;

  GNSS_SERIAL.begin(LC29H_BAUD);
  setupE28TransparentLink();
  Serial4.begin(115200);

  script_start_micros = micros();
  calibration_start_micros = micros();
  calibration_initialized = true;
  flight_state = STATE_STARTUP;
  t_s = 0.0f;
  t_f = 0.0f;
}

void loop() {
  unsigned long now_ms = millis();
  t_s = (micros() - script_start_micros) * 1e-6f;

  if (myIMU.hasReset()) {
    qual_criteria_met = false;
    if (IMU_MODE == MODE_6DOF_ONLY) {
      enableImu6DofMode();
    } else if (IMU_MODE == MODE_9DOF_ONLY || !switched_to_6dof_done) {
      enableImuMagNorthMode();
    } else {
      enableImu6DofMode();
      if (!mag_offset_ready) {
        switch_pending_bridge = true;
      }
    }
  }

  if (IMU_MODE == MODE_9DOF_TO_6DOF && !switched_to_6dof_done && has_quat_sample) {
    bool criteria_now = (mag_acc >= MIN_MAG_ACC) &&
                        (quat_acc_deg > 0.0f) &&
                        (quat_acc_deg < MAX_QUAT_ACC_DEG);
    if (criteria_now) {
      if (!qual_criteria_met) {
        qual_criteria_met = true;
        qual_met_start_ms = now_ms;
      } else if ((now_ms - qual_met_start_ms) >= SWITCH_HOLD_MS) {
        enableImu6DofMode();
        switched_to_6dof_done = true;
        switch_pending_bridge = true;
        mag_offset_ready = false;
        Serial.printf("# Switched to 6-DOF at t=%.2fs (latched_offset_deg=%.2f)\n",
                      t_s, mag_offset_deg);
      }
    } else {
      qual_criteria_met = false;
    }
  }

  pollRadioCommandsAndGNSS();
  pollToFAltitude();

  unsigned long current_micros_ina = micros();
  if (current_micros_ina - last_ina_micros >= 100000) {
    last_ina_micros = current_micros_ina;
    battery_voltage = ina.getBusVoltage();
    battery_current = ina.getCurrent();
    battery_power   = ina.getPower();
    float hover_throttle_fraction = throttle_cmd(m, battery_voltage);
    hover_throttle_us = 1000 + (int)(hover_throttle_fraction * 1000.0f);
  }

  if (flight_state == STATE_STARTUP) {
    float elapsed_cal_time = (micros() - calibration_start_micros) * 1e-6f;

    float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;
    bool imu_discarded = false;
    if (processImuSample(now_ms, accel_x, accel_y, accel_z, imu_discarded)) {
      unsigned long now_micros = micros();
      if (prev_imu_time == 0) prev_imu_time = now_micros;
      float dt = (now_micros - prev_imu_time) * 1e-6f;
      prev_imu_time = now_micros;

      if (dt > 0.0001f) {
        kalman.predict(accel_x, accel_y, accel_z, dt, qw, qx, qy, qz);
      }
      alt_sum += kalman.x[2];
      alt_sample_count++;
      current_alt = kalman.x[2];
    }

    if (elapsed_cal_time >= 1.0f && !alt_bias_calculated) {
      float mean_initial_alt = (alt_sample_count > 0) ? (alt_sum / alt_sample_count) : kalman.x[2];
      alt_bias = CoM_height - mean_initial_alt;
      alt_bias_calculated = true;
    }

    bool rtk_ok = (gnss_fix_quality == 4) || (ALLOW_RTK_FLOAT_START && gnss_fix_quality == 5);
    rtk_gate_satisfied = rtk_ok;

    imu_switch_gate_satisfied = (IMU_MODE != MODE_9DOF_TO_6DOF) || (switched_to_6dof_done && mag_offset_ready);

    if (alt_bias_calculated && rtk_gate_satisfied && imu_switch_gate_satisfied && datetime_received && !kill_latched) {
      if (gnss_has_fix) {
        gnss_origin_lat = gnss_lat_deg;
        gnss_origin_lon = gnss_lon_deg;
        gnss_origin_alt = gnss_alt_msl;
        gnss_origin_stored = true;
      }
      kalman.resetPlanarState();
      kalman.setAltitudeState(CoM_height);
      current_alt = CoM_height;
      flight_state = STATE_PREFLIGHT;
      openTelemetrySDFile(start_datetime);
    }
  }
  else if (flight_state == STATE_PREFLIGHT) {
    if (datetime_received && !sd_ready) {
      openTelemetrySDFile(start_datetime);
    }
    kalman.setAltitudeState(CoM_height);
    current_alt = CoM_height;
    target_altitude = CoM_height;
    escTop_us = 1000;
    escBot_us = 1000;
    pitch_us = servo_center_us_pitch;
    yaw_us   = servo_center_us_yaw;
    escTop.writeMicroseconds(escTop_us);
    escBot.writeMicroseconds(escBot_us);
    pitchServo.writeMicroseconds(pitch_us);
    yawServo.writeMicroseconds(yaw_us);
  }
  else if (flight_state == STATE_FLIGHT) {
    if (!flight_timer_started) {
      flight_start_micros = micros();
      flight_timer_started = true;
    }
    t_f = (micros() - flight_start_micros) * 1e-6f;

    if (t_f < 0.5f) {
      target_altitude = CoM_height;
    } else if (t_f < 1.5f) {
      target_altitude = CoM_height + 0.2f * ((t_f - 0.5f) / 1.0f);
    } else if (t_f < 4.5f) {
      target_altitude = CoM_height + 0.2f;
    } else if (t_f <= 5.5f) {
      target_altitude = (CoM_height + 0.2f) - 0.2f * ((t_f - 4.5f) / 1.0f);
    } else {
      target_altitude = CoM_height;
    }

    float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;
    bool imu_discarded = false;
    if (processImuSample(now_ms, accel_x, accel_y, accel_z, imu_discarded)) {
      unsigned long now_micros = micros();
      if (prev_imu_time == 0) prev_imu_time = now_micros;
      float dt = (now_micros - prev_imu_time) * 1e-6f;
      prev_imu_time = now_micros;

      if (dt > 0.0001f) {
        imu_vel += accel_z * dt;
        imu_alt += imu_vel * dt + 0.5f * accel_z * dt * dt;

        kalman.predict(accel_x, accel_y, accel_z, dt, qw, qx, qy, qz);
        current_alt = kalman.x[2] + alt_bias;

        if (pid_first_run) {
          prev_pitch_deg = pitch_deg;
          prev_yaw_deg   = yaw_deg;
          prev_roll_deg  = roll_deg;
          prev_alt_error = target_altitude - current_alt;
          pid_first_run  = false;
        }

        float qx2 = qx*qx, qy2 = qy*qy, qz2 = qz*qz;
        R00 = 1.0f - 2.0f*(qy2 + qz2); R01 = 2.0f*(qx*qy - qw*qz); R02 = 2.0f*(qx*qz + qw*qy);
        R10 = 2.0f*(qx*qy + qw*qz); R11 = 1.0f - 2.0f*(qx2 + qz2); R12 = 2.0f*(qy*qz - qw*qx);
        R20 = 2.0f*(qx*qz - qw*qy); R21 = 2.0f*(qy*qz + qw*qx); R22 = 1.0f - 2.0f*(qx2 + qy2);

        if (current_alt > CoM_height + 0.05f) {
          has_taken_off = true;
        }

        if (!has_taken_off) {
          kalman.resetPlanarState();
          px_bias = -delta_p_x;
          py_bias = -delta_p_y;
        }

        float p_x_tilted = R00 * SENSOR_OFFSET_X + R01 * SENSOR_OFFSET_Y + R02 * (SENSOR_OFFSET_Z - tof_distance_m);
        float p_y_tilted = R10 * SENSOR_OFFSET_X + R11 * SENSOR_OFFSET_Y + R12 * (SENSOR_OFFSET_Z - tof_distance_m);
        delta_p_x = p_x_tilted - SENSOR_OFFSET_X;
        delta_p_y = p_y_tilted - SENSOR_OFFSET_Y;

        float raw_px_c = kalman.x[0] - delta_p_x - px_bias;
        float raw_py_c = kalman.x[1] - delta_p_y - py_bias;
        px_c += pos_lpf_alpha * (raw_px_c - px_c);
        py_c += pos_lpf_alpha * (raw_py_c - py_c);

        float vx_c_raw = (px_c - prev_px_c) / dt;
        float vy_c_raw = (py_c - prev_py_c) / dt;
        prev_px_c = px_c;
        prev_py_c = py_c;
        vx_c_filtered += d_lpf_alpha * (vx_c_raw - vx_c_filtered);
        vy_c_filtered += d_lpf_alpha * (vy_c_raw - vy_c_filtered);

        unsigned long current_micros_pos = micros();
        if (current_micros_pos - last_pos_loop_micros >= POS_LOOP_INTERVAL_US) {
          float pos_dt = (current_micros_pos - last_pos_loop_micros) * 1e-6f;
          last_pos_loop_micros = current_micros_pos;
          dt_xy_interval_us = (unsigned long)(pos_dt * 1e6f);

          float err_px = target_px - px_c;
          float err_py = target_py - py_c;
          if (has_taken_off) {
            pos_x_integral = constrain(pos_x_integral + err_px * pos_dt, -3.0f, 3.0f);
            pos_y_integral = constrain(pos_y_integral + err_py * pos_dt, -3.0f, 3.0f);
          } else {
            pos_x_integral = 0.0f;
            pos_y_integral = 0.0f;
          }

          ax_cmd = (pos_kp * err_px) + (pos_ki * pos_x_integral) - (pos_kd * vx_c_filtered);
          ay_cmd = (pos_kp * err_py) + (pos_ki * pos_y_integral) - (pos_kd * vy_c_filtered);

          const float g = 9.81f;
          float t_e_x = ax_cmd, t_e_y = ay_cmd, t_e_z = g;
          float norm_t_e = sqrtf(t_e_x*t_e_x + t_e_y*t_e_y + t_e_z*t_e_z);
          if (norm_t_e > 0.0f) { t_e_x /= norm_t_e; t_e_y /= norm_t_e; t_e_z /= norm_t_e; }

          float t_b_x = R00 * t_e_x + R10 * t_e_y + R20 * t_e_z;
          float t_b_y = R01 * t_e_x + R11 * t_e_y + R21 * t_e_z;
          float t_b_z = R02 * t_e_x + R12 * t_e_y + R22 * t_e_z;

          target_pitch_deg = atan2f(t_b_x, t_b_z) * (180.0f / PI);
          target_yaw_deg   = -atan2f(t_b_y, t_b_z) * (180.0f / PI);
        }

        float pitch_err = target_pitch_deg - pitch_deg;
        float yaw_err   = target_yaw_deg - yaw_deg;
        pitch_integral = constrain(pitch_integral + pitch_err * dt, -15.0f, 15.0f);
        yaw_integral   = constrain(yaw_integral   + yaw_err   * dt, -15.0f, 15.0f);
        pitch_d_filtered += d_lpf_alpha * (((pitch_err - prev_pitch_err) / dt) - pitch_d_filtered);
        yaw_d_filtered   += d_lpf_alpha * (((yaw_err   - prev_yaw_err)   / dt) - yaw_d_filtered);
        prev_pitch_err = pitch_err;
        prev_yaw_err   = yaw_err;

        unsigned long now_us_tvc = micros();
        if (last_tvc_micros == 0) last_tvc_micros = now_us_tvc;
        dt_tvc_interval_us = now_us_tvc - last_tvc_micros;
        last_tvc_micros = now_us_tvc;

        float pitch_output_deg = constrain((tvc_kp * pitch_err) + (tvc_ki * pitch_integral) + (tvc_kd * pitch_d_filtered), -20.0f, 20.0f);
        float yaw_output_deg   = constrain((tvc_kp * yaw_err)   + (tvc_ki * yaw_integral)   + (tvc_kd * yaw_d_filtered),   -20.0f, 20.0f);

        float servo_phi_deg = 0.0f, servo_theta_deg = 0.0f;
        calculateInverseKinematics(-pitch_output_deg * (PI / 180.0f), yaw_output_deg * (PI / 180.0f), servo_phi_deg, servo_theta_deg);
        pitch_us = servo_center_us_pitch + (int)(servo_phi_deg * 11.111f);
        yaw_us   = servo_center_us_yaw   - (int)(servo_theta_deg * 11.111f);
        pitchServo.writeMicroseconds(pitch_us);
        yawServo.writeMicroseconds(yaw_us);

        float alt_error = target_altitude - current_alt;
        roll_integral = constrain(roll_integral + roll_deg * dt, -15.0f, 15.0f);
        alt_integral  = constrain(alt_integral  + alt_error * dt, -100.0f, 100.0f);
        roll_d_filtered += d_lpf_alpha * (((roll_deg - prev_roll_deg) / dt) - roll_d_filtered);
        alt_d_filtered  += d_lpf_alpha * (((alt_error - prev_alt_error) / dt) - alt_d_filtered);
        prev_roll_deg = roll_deg;
        prev_alt_error = alt_error;

        unsigned long now_us_esc = micros();
        if (last_esc_micros == 0) last_esc_micros = now_us_esc;
        dt_esc_interval_us = now_us_esc - last_esc_micros;
        last_esc_micros = now_us_esc;

        float roll_output = constrain((roll_kp * roll_deg) + (roll_ki * roll_integral) + (roll_kd * roll_d_filtered), -100.0f, 100.0f);
        float alt_output  = (alt_kp * alt_error) + (alt_ki * alt_integral) + (alt_kd * alt_d_filtered);
        int base_throttle_us = constrain(hover_throttle_us + (int)alt_output, 1000, max_throttle_us);
        escTop_us = constrain(base_throttle_us - (int)roll_output, 1000, max_throttle_us);
        escBot_us = constrain(base_throttle_us + (int)roll_output, 1000, max_throttle_us);

        if (has_taken_off && current_alt > (CoM_height + 0.10f)) {
          has_reached_altitude_peak = true;
        }
        if (has_reached_altitude_peak && current_alt < (CoM_height + 0.05f)) {
          post_flight_lock = true;
        }
        if (t_f > 6.0f || post_flight_lock) {
          escTop_us = 1000;
          escBot_us = 1000;
          flight_state = STATE_POSTFLIGHT;
        }

        escTop.writeMicroseconds(escTop_us);
        escBot.writeMicroseconds(escBot_us);
      }
    }
  }
  else if (flight_state == STATE_POSTFLIGHT) {
    escTop_us = 1000;
    escBot_us = 1000;
    pitch_us = servo_center_us_pitch;
    yaw_us   = servo_center_us_yaw;
    escTop.writeMicroseconds(1000);
    escBot.writeMicroseconds(1000);
    pitchServo.writeMicroseconds(pitch_us);
    yawServo.writeMicroseconds(yaw_us);
  }

  sensors_event_t temp_event, pressure_event;
  if (dps.getEvents(&temp_event, &pressure_event)) {
    float delta_temp = temp_event.temperature - baselineTemp;
    float comp_pressure = pressure_event.pressure + (delta_temp * tempCompCoef);
    baro_alt = 44330.0f * (1.0f - pow(comp_pressure / baselinePressure, 0.190295f));
  }

  unsigned long now_us = micros();

  char fullCsv[380];
  int fullLen = snprintf(
    fullCsv, sizeof(fullCsv),
    "%.4f,%.4f,%u,%d,%d,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%lu,%lu,%lu,%.2f,%.2f,%.2f\n",
    t_s, t_f, (unsigned int)flight_state, gnss_fix_quality, gnss_sats,
    qw, qx, qy, qz, pitch_deg, yaw_deg, roll_deg,
    pitch_d_filtered, yaw_d_filtered, roll_d_filtered,
    current_alt, escTop_us, escBot_us, pitch_us, yaw_us,
    px_c, py_c, target_pitch_deg, target_yaw_deg, target_altitude,
    dt_xy_interval_us, dt_tvc_interval_us, dt_esc_interval_us,
    battery_voltage, battery_current, battery_power
  );

  unsigned long usb_interval_us = (USB_TELEMETRY_HZ > 0.0f) ? (unsigned long)(1e6f / USB_TELEMETRY_HZ) : 20000UL;
  if (fullLen > 0 && (now_us - last_telemetry_time >= usb_interval_us)) {
    last_telemetry_time = now_us;
    if (Serial) {
      char usbCsv[420];
      int usbLen = snprintf(
        usbCsv, sizeof(usbCsv),
        "%.4f,%.4f,%u,%d,%d,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%lu,%lu,%lu,%.2f,%.2f,%.2f,%s,%u,%.2f\n",
        t_s, t_f, (unsigned int)flight_state, gnss_fix_quality, gnss_sats,
        qw, qx, qy, qz, pitch_deg, yaw_deg, roll_deg,
        pitch_d_filtered, yaw_d_filtered, roll_d_filtered,
        current_alt, escTop_us, escBot_us, pitch_us, yaw_us,
        px_c, py_c, target_pitch_deg, target_yaw_deg, target_altitude,
        dt_xy_interval_us, dt_tvc_interval_us, dt_esc_interval_us,
        battery_voltage, battery_current, battery_power,
        mag_mode_active ? "9DOF" : "6DOF", mag_acc, quat_acc_deg
      );
      if (usbLen > 0) Serial.print(usbCsv);
    }
  }

  unsigned long sd_interval_us = (SD_LOG_HZ > 0.0f) ? (unsigned long)(1e6f / SD_LOG_HZ) : 40000UL;
  if (flight_state >= STATE_PREFLIGHT && sd_ready && sd_log_file && fullLen > 0 && (now_us - last_sd_log_us >= sd_interval_us)) {
    last_sd_log_us = now_us;
    sd_log_file.print(fullCsv);
    if (millis() - last_sd_flush_ms >= 500) {
      sd_log_file.flush();
      last_sd_flush_ms = millis();
    }
  }

  // Compact OTA telemetry over E28 at max 5 Hz: FC state + full GNGGA sentence only
  float e28_hz = (E28_TELEMETRY_HZ > 5.0f) ? 5.0f : E28_TELEMETRY_HZ;
  unsigned long e28_interval_us = (e28_hz > 0.0f) ? (unsigned long)(1e6f / e28_hz) : 200000UL;
  if (now_us - last_e28_telemetry_time >= e28_interval_us) {
    last_e28_telemetry_time = now_us;
    char stateLine[24];
    int stateLen = snprintf(stateLine, sizeof(stateLine), "STATE,%u\n", (unsigned int)flight_state);
    if (stateLen > 0) {
      RADIO_SERIAL.write((const uint8_t *)stateLine, (size_t)stateLen);
    }
    if (has_gngga) {
      RADIO_SERIAL.print(last_gngga);
      RADIO_SERIAL.print("\r\n");
    }
  }

  // 1 Hz OTA IMU status line over E28: IMU,<mode>,<mag_acc>,<quat_acc_deg>
  if (now_us - last_e28_imu_time >= 1000000UL) {
    last_e28_imu_time = now_us;
    char imuLine[48];
    int imuLen = snprintf(
      imuLine, sizeof(imuLine),
      "IMU,%s,%u,%.2f\n",
      mag_mode_active ? "9DOF" : "6DOF",
      mag_acc,
      quat_acc_deg
    );
    if (imuLen > 0) {
      RADIO_SERIAL.write((const uint8_t *)imuLine, (size_t)imuLen);
    }
  }
}