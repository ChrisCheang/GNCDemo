#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include "SparkFun_BNO080_Arduino_Library.h"

// ---------------------------------------------------------
// USER-SELECTABLE IMU MODE
// ---------------------------------------------------------
enum ImuTestMode : uint8_t {
  MODE_9DOF_ONLY      = 0, // 9-DOF RotationVector throughout, no switching
  MODE_6DOF_ONLY      = 1, // 6-DOF GameRotationVector throughout, no switching
  MODE_9DOF_TO_6DOF   = 2  // 9-DOF until settled (2s after mag_acc>=2 & quat_acc_deg<5), then 6-DOF
};

ImuTestMode IMU_MODE = MODE_9DOF_TO_6DOF;

// User-changeable roll-only output offset (deg); does not alter pitch_deg or yaw_deg
float ROLL_OFFSET_DEG = -65.0f;

// Toggle magnetometer report output during 9-DOF runs (optional for mag_acc)
const bool ENABLE_MAG_STATUS_REPORT = true;

// ---------------------------------------------------------
// HARDWARE DEFINITIONS
// ---------------------------------------------------------
#define BNO085_CS   10
#define BNO085_INT  9
#define BNO085_RST  8

const unsigned long SWITCH_HOLD_MS               = 2000UL;
const uint8_t       MIN_MAG_ACC                  = 2;
const float         MAX_QUAT_ACC_DEG             = 5.0f;
const unsigned long MAG_SETTLE_MS                = 500UL;
const uint8_t       MAG_LATCH_SAMPLES            = 15;
const uint8_t       POST_SWITCH_DISCARD_SAMPLES  = 4;
const float         JUMP_WARN_DEG                = 15.0f;
const unsigned long PRINT_INTERVAL_MS            = 50UL;

BNO080 myIMU;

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

float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
float roll_deg = 0.0f, pitch_deg = 0.0f, yaw_deg = 0.0f;
float prev_roll_deg = 0.0f;
bool has_prev_roll = false;

// Latest BNO085 status/accuracy outputs
uint8_t quat_acc = 0;
uint8_t mag_acc  = 0;
float quat_acc_deg = 0.0f;

unsigned long start_ms = 0;
unsigned long last_print_ms = 0;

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
  // Disable prior 9-DOF / mag reports (interval 0) before enabling 6-DOF
  myIMU.enableRotationVector(0);
  myIMU.enableMagnetometer(0);
  myIMU.enableGameRotationVector(2);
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

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  pinMode(BNO085_CS, OUTPUT);
  digitalWrite(BNO085_CS, HIGH);
  pinMode(BNO085_RST, OUTPUT);
  digitalWrite(BNO085_RST, HIGH);
  pinMode(BNO085_INT, INPUT_PULLUP);
  SPI.begin();

  if (!myIMU.beginSPI(BNO085_CS, 255, BNO085_INT, BNO085_RST, 3000000)) {
    Serial.println("ERROR: BNO085 not detected on SPI.");
    while (1) delay(100);
  }

  start_ms = millis();
  applyModeReport(IMU_MODE);

  Serial.println("t_s,mode_active,latched,quat_acc,mag_acc,quat_acc_deg,qw,qx,qy,qz,pitch_deg,yaw_deg,roll_deg,latched_offset_deg");
}

void loop() {
  unsigned long now_ms = millis();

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
                      (now_ms - start_ms) * 1e-3f, mag_offset_deg);
      }
    } else {
      qual_criteria_met = false;
    }
  }

  if (myIMU.dataAvailable()) {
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
      return;
    }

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
    if (has_prev_roll && fabsf(wrapDeg180(roll_out_deg - prev_roll_deg)) > JUMP_WARN_DEG) {
      Serial.printf("# JUMP t=%.3f raw_qz=%.4f mqz=%.4f qz=%.4f roll=%.2f->%.2f\n",
                    (now_ms - start_ms) * 1e-3f, raw_qz, mqz, qz, prev_roll_deg, roll_out_deg);
    }
    prev_roll_deg = roll_out_deg;
    has_prev_roll = true;
    roll_deg = roll_out_deg;
  }

  if (now_ms - last_print_ms >= PRINT_INTERVAL_MS) {
    last_print_ms = now_ms;
    Serial.printf("%.3f,%s,%d,%u,%u,%.2f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f\n",
                  (now_ms - start_ms) * 1e-3f,
                  mag_mode_active ? "9DOF" : "6DOF",
                  mag_offset_ready ? 1 : 0,
                  quat_acc,
                  mag_acc,
                  quat_acc_deg,
                  qw, qx, qy, qz,
                  pitch_deg, yaw_deg, roll_deg,
                  mag_offset_deg);
  }
}