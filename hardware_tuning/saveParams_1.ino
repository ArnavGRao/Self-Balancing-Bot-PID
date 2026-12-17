#include <Wire.h>
#include "BluetoothSerial.h"
#include "esp_system.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run make menuconfig to enable it
#endif

BluetoothSerial SerialBT;

// ==========================================
// 1. PIN DEFINITIONS (NodeMCU ESP-32S)
// ==========================================
#define PIN_MOTOR_ENA 25  // Left Motor PWM
#define PIN_MOTOR_IN1 26  // Left Motor Dir 1
#define PIN_MOTOR_IN2 27  // Left Motor Dir 2

#define PIN_MOTOR_IN3 32  // Right Motor Dir 1
#define PIN_MOTOR_IN4 33  // Right Motor Dir 2
#define PIN_MOTOR_ENB 14  // Right Motor PWM

#define PIN_ENCODER_L 34  // Left LM393 D0
#define PIN_ENCODER_R 35  // Right LM393 D0

#define MPU_ADDR      0x68

// ==========================================
// 2. TUNABLE CONTROL PARAMETERS
// ==========================================
float target_pitch = 0.0f;
float Kp_pitch     = 12.0f;
float Ki_pitch     = 0.0f;
float Kd_pitch     = 0.5f;

float Kp_yaw       = 0.0f;
float Ki_yaw       = 0.0f;

float Kv_speed     = 0.0f;
float Ki_speed     = 0.0f;

int left_start_db  = 80;
int left_run_db    = 80;
int right_start_db = 80;
int right_run_db   = 80;

// ==========================================
// 3. SAFETY THRESHOLDS & PWM CONFIG
// ==========================================
const float FALL_LIMIT_ANGLE         = 45.0f;
const unsigned long STALL_TIMEOUT_MS = 2000;

const int PWM_FREQ      = 1000;
const int PWM_RES       = 8;
const int PWM_CH_A      = 0;
const int PWM_CH_B      = 1;
const int PWM_MAX_LIMIT = 230;
int pwm_max             = 140;

const float MAX_SLEW_STEP    = 20.0f;
const float EFFORT_ZERO_ZONE = 1.0f;
const unsigned long KICK_MS  = 40;

const float TP_TRIM_LIMIT      = 5.0f;
const float TP_CMD_LIMIT       = 8.0f;
const float YAW_EFFORT_LIMIT   = 40.0f;
const float MAX_BALANCE_EFFORT = 210.0f;

// ==========================================
// 4. SYSTEM STATE & DIAGNOSTIC GLOBALS
// ==========================================
bool motors_armed   = false;
bool safety_tripped = false;
bool stream_log     = false;

unsigned long last_balance_time = 0;
unsigned long last_yaw_time     = 0;

int16_t raw_ax = 0, raw_ay = 0, raw_az = 0;
int16_t raw_gx = 0, raw_gy = 0, raw_gz = 0;
int last_i2c_err       = 0;
int i2c_fail_count     = 0;
int i2c_consec_fails   = 0;
const int I2C_MAX_CONSEC_FAILS = 10;
float last_accel_pitch = 0.0f;

float pitch_angle      = 0.0f;
float gyro_pitch_rate  = 0.0f;
float gyro_yaw_rate    = 0.0f;
float pitch_integral   = 0.0f;
float gyro_offset_x    = 0.0f;
float gyro_offset_z    = 0.0f;

const float GYRO_STILL_STD_DPS = 0.5f;
const float BIAS_WINDOW_ALPHA  = 0.02f;
const float BIAS_LEARN_RATE    = 0.002f;
float bias_mean_x = 0.0f, bias_var_x = 1e6f;
float bias_mean_z = 0.0f, bias_var_z = 1e6f;
bool  gyro_still  = false;

float last_pitch_err   = 0.0f;
float last_p_term      = 0.0f;
float last_i_term      = 0.0f;
float last_d_term      = 0.0f;
float last_balance_eff = 0.0f;

float wheel_speed      = 0.0f;

float tp_trim = 0.0f;
float tp_cmd  = 0.0f;

float heading_deg    = 0.0f;
float yaw_correction = 0.0f;

String bt_rx_buffer = "";

// ==========================================
// 5. PER-WHEEL MOTOR & ENCODER DRIVER
// ==========================================
struct Wheel {
  uint8_t pin_en, pin_a, pin_b;
  bool has_encoder;
  int *start_db;
  int *run_db;
  float effort;
  int8_t dir;
  unsigned long dir_since;
  int signed_pwm;

  volatile long enc_abs_pulses;
  volatile long enc_signed_pulses;
  volatile int8_t enc_dir;
  long prev_enc_abs;
  long prev_enc_signed;
  long enc_abs_delta;
  long enc_signed_delta;
  float speed;
  unsigned long stall_timer;

  void apply(int8_t d, int pwm) {
    digitalWrite(pin_a, d > 0 ? HIGH : LOW);
    digitalWrite(pin_b, d < 0 ? HIGH : LOW);
    ledcWrite(pin_en, d == 0 ? 0 : pwm);
    signed_pwm = (d == 0) ? 0 : d * pwm;
    if (has_encoder && d != 0) enc_dir = d;
  }

  void stop() {
    effort = 0.0f;
    dir = 0;
    apply(0, 0);
  }

  void drive(float target, unsigned long now) {
    float headroom = (float)max(pwm_max - *run_db, 0);
    target = constrain(target, -headroom, headroom);

    if (target > effort + MAX_SLEW_STEP)      effort += MAX_SLEW_STEP;
    else if (target < effort - MAX_SLEW_STEP) effort -= MAX_SLEW_STEP;
    else                                      effort = target;

    int8_t d = (effort > EFFORT_ZERO_ZONE) ? 1 : (effort < -EFFORT_ZERO_ZONE ? -1 : 0);
    if (d != dir) {
      dir = d;
      dir_since = now;
    }

    int pwm = 0;
    if (d != 0) {
      int db = (now - dir_since < KICK_MS) ? max(*start_db, *run_db) : *run_db;
      pwm = constrain(db + (int)fabsf(effort), 0, pwm_max);
    }
    apply(d, pwm);
  }

  void updateSpeed() {
    long cur_abs    = enc_abs_pulses;
    long cur_signed = enc_signed_pulses;
    enc_abs_delta    = cur_abs - prev_enc_abs;
    enc_signed_delta = cur_signed - prev_enc_signed;
    prev_enc_abs     = cur_abs;
    prev_enc_signed  = cur_signed;
    speed = 0.7f * speed + 0.3f * (float)enc_signed_delta;
  }

  bool checkStall(unsigned long now) {
    if (!has_encoder) return false;
    if (abs(signed_pwm) >= *start_db + 5 && enc_abs_delta == 0) {
      if (now - stall_timer > STALL_TIMEOUT_MS) {
        return true;
      }
    } else {
      stall_timer = now;
    }
    return false;
  }

  void resetState(unsigned long now) {
    effort           = 0.0f;
    speed            = 0.0f;
    enc_abs_delta    = 0;
    enc_signed_delta = 0;
    prev_enc_abs     = enc_abs_pulses;
    prev_enc_signed  = enc_signed_pulses;
    stall_timer      = now;
  }
};

Wheel wheel_l = {PIN_MOTOR_ENA, PIN_MOTOR_IN1, PIN_MOTOR_IN2, true,
                 &left_start_db, &left_run_db, 0.0f, 0, 0, 0,
                 0, 0, 1, 0, 0, 0, 0, 0.0f, 0};
Wheel wheel_r = {PIN_MOTOR_ENB, PIN_MOTOR_IN3, PIN_MOTOR_IN4, true,
                 &right_start_db, &right_run_db, 0.0f, 0, 0, 0,
                 0, 0, 1, 0, 0, 0, 0, 0.0f, 0};

// ==========================================
// 6. INTERRUPT SERVICE ROUTINES
// ==========================================
void IRAM_ATTR isrEncoderL() {
  wheel_l.enc_abs_pulses++;
  wheel_l.enc_signed_pulses += wheel_l.enc_dir;
}

void IRAM_ATTR isrEncoderR() {
  wheel_r.enc_abs_pulses++;
  wheel_r.enc_signed_pulses += wheel_r.enc_dir;
}

// ==========================================
// 7. MOTOR ACTUATION & SAFETY
// ==========================================
void stopMotors() {
  wheel_l.stop();
  wheel_r.stop();
}

void resetControlStates() {
  unsigned long now = millis();
  pitch_integral   = 0.0f;
  yaw_correction   = 0.0f;
  heading_deg      = 0.0f;
  tp_trim          = 0.0f;
  tp_cmd           = target_pitch;
  wheel_speed      = 0.0f;
  wheel_l.resetState(now);
  wheel_r.resetState(now);
  i2c_fail_count   = 0;
  i2c_consec_fails = 0;
}

void setMotors(float balance_effort, float steering_effort) {
  if (!motors_armed || safety_tripped) {
    stopMotors();
    return;
  }
  unsigned long now = millis();
  wheel_l.drive(balance_effort - steering_effort, now);
  wheel_r.drive(balance_effort + steering_effort, now);
}

// ==========================================
// 8. SENSOR INITIALIZATION & FILTER
// ==========================================
void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

int readMPUByte(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)1, true) < 1) return -1;
  return Wire.read();
}

bool sampleGyro(int n, float max_std_dps, float* mean_x, float* mean_z, float* std_dps) {
  double sx = 0, sxx = 0, sz = 0, szz = 0;
  int got = 0, consec_fails = 0;
  for (int i = 0; i < n; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    bool ok = (Wire.endTransmission(false) == 0) &&
              (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)6, true) >= 6);
    if (!ok) {
      if (++consec_fails > 20) break;
      delay(2);
      continue;
    }
    consec_fails = 0;
    int16_t gx = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();
    int16_t gz = (Wire.read() << 8) | Wire.read();
    sx += gx; sxx += (double)gx * gx;
    sz += gz; szz += (double)gz * gz;
    got++;
    delay(2);
  }
  if (got < n / 2) {
    *std_dps = -1.0f;
    return false;
  }
  double mx = sx / got, mz = sz / got;
  double std_x = sqrt(max(sxx / got - mx * mx, 0.0)) / 131.0;
  double std_z = sqrt(max(szz / got - mz * mz, 0.0)) / 131.0;
  *mean_x  = (float)mx;
  *mean_z  = (float)mz;
  *std_dps = (float)max(std_x, std_z);
  return *std_dps < max_std_dps;
}

void applyGyroOffsets(float off_x, float off_z) {
  gyro_offset_x = off_x;
  gyro_offset_z = off_z;
  bias_mean_x   = off_x;
  bias_mean_z   = off_z;
}

void initMPU() {
  unsigned long t0 = millis();
  Wire.begin(21, 22, 400000);  // 400 kHz Fast-Mode I2C
  Wire.setTimeOut(10);

  int who = readMPUByte(0x75);
  Serial.printf("[INIT] MPU WHO_AM_I = 0x%02X%s\n", who & 0xFF, who < 0 ? " (NO RESPONSE)" : "");

  writeMPU(0x6B, 0x00);
  delay(100);
  writeMPU(0x1A, 0x03);  // DLPF ~44 Hz
  writeMPU(0x1B, 0x00);  // +/-250 dps (131 LSB/dps)
  writeMPU(0x1C, 0x00);  // +/-2 g
  delay(50);

  float mx, mz, sd;
  sampleGyro(100, 1e9f, &mx, &mz, &sd);

  float best_x = 0.0f, best_z = 0.0f, best_sd = 1e9f;
  bool still = false;
  for (int attempt = 0; attempt < 5 && !still; attempt++) {
    still = sampleGyro(400, GYRO_STILL_STD_DPS, &mx, &mz, &sd);
    if (sd >= 0.0f && sd < best_sd) {
      best_sd = sd; best_x = mx; best_z = mz;
    }
    if (!still) Serial.printf("[INIT] Gyro moving (std %.2f dps), retrying...\n", sd);
  }
  if (best_sd < 1e9f) applyGyroOffsets(best_x, best_z);
  Serial.printf("[INIT] Gyro offset X=%.1f Z=%.1f raw, std %.2f dps%s (%lu ms)\n",
                gyro_offset_x, gyro_offset_z, best_sd,
                still ? "" : " WARNING: NOT STILL, send CAL_GYRO", millis() - t0);
}

void trackGyroBias() {
  float ex = (float)raw_gx - bias_mean_x;
  float ez = (float)raw_gz - bias_mean_z;
  bias_mean_x += BIAS_WINDOW_ALPHA * ex;
  bias_mean_z += BIAS_WINDOW_ALPHA * ez;
  bias_var_x  += BIAS_WINDOW_ALPHA * (ex * ex - bias_var_x);
  bias_var_z  += BIAS_WINDOW_ALPHA * (ez * ez - bias_var_z);

  const float still_var = (GYRO_STILL_STD_DPS * 131.0f) * (GYRO_STILL_STD_DPS * 131.0f);
  gyro_still = (bias_var_x < still_var) && (bias_var_z < still_var);
  if (gyro_still) {
    gyro_offset_x += BIAS_LEARN_RATE * (bias_mean_x - gyro_offset_x);
    gyro_offset_z += BIAS_LEARN_RATE * (bias_mean_z - gyro_offset_z);
  }
}

void handleI2CFailure() {
  i2c_fail_count++;
  i2c_consec_fails++;
  if (motors_armed && i2c_consec_fails > I2C_MAX_CONSEC_FAILS) {
    motors_armed = false;
    safety_tripped = true;
    stopMotors();
    SerialBT.println("EVENT:TRIP:I2C_LOSS");
  }
}

bool readSensors(float dt) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  last_i2c_err = Wire.endTransmission(false);
  if (last_i2c_err != 0) {
    handleI2CFailure();
    return false;
  }

  size_t bytes = Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)14, true);
  if (bytes < 14) {
    last_i2c_err = 9;
    handleI2CFailure();
    return false;
  }
  i2c_consec_fails = 0;

  raw_ax = (Wire.read() << 8) | Wire.read();
  raw_ay = (Wire.read() << 8) | Wire.read();
  raw_az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  raw_gx = (Wire.read() << 8) | Wire.read();
  raw_gy = (Wire.read() << 8) | Wire.read();
  raw_gz = (Wire.read() << 8) | Wire.read();

  last_accel_pitch = atan2((float)raw_ay, (float)raw_az) * 57.2957795f;
  gyro_pitch_rate  = ((float)raw_gx - gyro_offset_x) / 131.0f;
  gyro_yaw_rate    = ((float)raw_gz - gyro_offset_z) / 131.0f;

  pitch_angle = 0.98f * (pitch_angle + gyro_pitch_rate * dt) + 0.02f * last_accel_pitch;
  return true;
}

// ==========================================
// 9. DEADBAND AUTO-CALIBRATION
// ==========================================
const int CAL_ENCODER      = 0;
const int CAL_IMU          = 1;
const int CAL_PWM_LIMIT    = 200;
const int CAL_STEP_MS      = 60;
const float CAL_TILT_ABORT = 25.0f;

float cal_yaw_base   = 0.0f;
float cal_yaw_thr    = 2.0f;
float cal_pitch_ref  = 0.0f;
bool  cal_aborted    = false;

float watchYaw(int ms) {
  float sum = 0.0f;
  int n = 0;
  unsigned long t_end = millis() + ms;
  unsigned long last = micros();
  while ((long)(millis() - t_end) < 0) {
    unsigned long now = micros();
    if (readSensors((now - last) / 1000000.0f)) {
      sum += fabsf(gyro_yaw_rate - cal_yaw_base);
      n++;
    }
    last = now;
    if (fabsf(pitch_angle - cal_pitch_ref) > CAL_TILT_ABORT) cal_aborted = true;
    delay(5);
  }
  return n > 0 ? sum / n : 0.0f;
}

bool motionDetected(int side, int method, int window_ms) {
  if (method == CAL_ENCODER) {
    Wheel& w = side ? wheel_r : wheel_l;
    long start = w.enc_abs_pulses;
    delay(window_ms);
    return (w.enc_abs_pulses - start) >= 2;
  }
  return watchYaw(window_ms) > cal_yaw_thr;
}

bool rampDeadband(int side, int method, int8_t dir, int* start_db, int* run_db) {
  Wheel& w = side ? wheel_r : wheel_l;
  *start_db = -1;
  *run_db   = -1;

  int hits = 0;
  for (int pwm = 20; pwm <= CAL_PWM_LIMIT && !cal_aborted; pwm += 2) {
    w.apply(dir, pwm);
    if (motionDetected(side, method, CAL_STEP_MS)) {
      if (++hits >= 2) { *start_db = pwm - 2; break; }
    } else {
      hits = 0;
    }
  }
  if (*start_db < 0 || cal_aborted) {
    stopMotors();
    return false;
  }

  int pwm = min(*start_db + 10, CAL_PWM_LIMIT);
  w.apply(dir, pwm);
  motionDetected(side, method, 300);
  int misses = 0;
  for (; pwm >= 10 && !cal_aborted; pwm -= 2) {
    w.apply(dir, pwm);
    if (!motionDetected(side, method, CAL_STEP_MS * 2)) {
      if (++misses >= 2) { *run_db = pwm + 4; break; }
    } else {
      misses = 0;
    }
  }
  if (*run_db < 0) *run_db = 10;
  stopMotors();
  delay(400);
  return !cal_aborted;
}

void runDeadbandCal(int side, int method) {
  cal_aborted = false;
  if (method == CAL_IMU) {
    stopMotors();
    cal_yaw_base = 0.0f;
    readSensors(0.01f);
    cal_pitch_ref = last_accel_pitch;
    pitch_angle   = last_accel_pitch;
    float sum = 0.0f;
    int n = 0;
    for (int i = 0; i < 60; i++) {
      if (readSensors(0.005f)) { sum += gyro_yaw_rate; n++; }
      delay(5);
    }
    cal_yaw_base = n > 0 ? sum / n : 0.0f;
    float noise = watchYaw(300);
    cal_yaw_thr = max(2.0f, 4.0f * noise);
  }

  int sf, rf, sr, rr;
  rampDeadband(side, method, 1, &sf, &rf);
  if (!cal_aborted) rampDeadband(side, method, -1, &sr, &rr);
  stopMotors();
  last_balance_time = micros();

  if (cal_aborted) {
    SerialBT.println("CAL_DB:ABORTED:TILT");
    return;
  }
  SerialBT.printf("CAL_DB:%c,%s,%d,%d,%d,%d\n", side ? 'R' : 'L',
                  method == CAL_ENCODER ? "ENC" : "IMU", sf, sr, rf, rr);
}

// ==========================================
// 10. BLUETOOTH COMMAND PARSER
// ==========================================
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "ARM") {
    safety_tripped = false;
    resetControlStates();
    motors_armed = true;
    stream_log   = true;
    last_balance_time = micros();
    SerialBT.println("ACK:ARMED");
  }
  else if (cmd == "DISARM") {
    motors_armed = false;
    stream_log   = false;
    stopMotors();
    SerialBT.println("ACK:DISARMED");
  }
  else if (cmd == "LOG_START") {
    resetControlStates();
    stream_log = true;
    SerialBT.println("ACK:LOG_START");
  }
  else if (cmd == "LOG_STOP") {
    stream_log = false;
    SerialBT.println("ACK:LOG_STOP");
  }
  else if (cmd == "GET_STATE") {
    SerialBT.printf("STATE:%.2f,%.2f,%.2f,%.2f,%d,%d\n",
                    pitch_angle, wheel_speed, gyro_yaw_rate,
                    tp_trim, safety_tripped ? 1 : 0, motors_armed ? 1 : 0);
  }
  else if (cmd == "GET_INFO") {
    SerialBT.printf("INFO:B,%d,%.1f,%.1f,%d\n", pwm_max,
                    gyro_offset_x, gyro_offset_z, gyro_still ? 1 : 0);
  }
  else if (cmd == "CAL_GYRO") {
    motors_armed = false;
    stopMotors();
    float mx, mz, sd;
    if (sampleGyro(500, GYRO_STILL_STD_DPS, &mx, &mz, &sd)) {
      applyGyroOffsets(mx, mz);
      SerialBT.printf("CAL_GYRO:OK,%.1f,%.1f,%.2f\n", mx, mz, sd);
    } else {
      SerialBT.printf("CAL_GYRO:MOVING,%.2f\n", sd);
    }
    last_balance_time = micros();
  }
  else if (cmd.startsWith("CAL_DB:")) {
    motors_armed = false;
    stopMotors();
    int side   = (cmd.charAt(7) == 'R') ? 1 : 0;
    int method = cmd.endsWith("ENC") ? CAL_ENCODER : CAL_IMU;
    runDeadbandCal(side, method);
  }
  else if (cmd.startsWith("TEST_DB:")) {
    motors_armed = false;
    stopMotors();
    int firstComma = cmd.indexOf(',', 8);
    int secondComma = cmd.indexOf(',', firstComma + 1);
    if (firstComma > 0 && secondComma > 0) {
      int l_pwm = cmd.substring(8, firstComma).toInt();
      int r_pwm = cmd.substring(firstComma + 1, secondComma).toInt();
      int dur   = cmd.substring(secondComma + 1).toInt();

      long start_l = wheel_l.enc_abs_pulses;
      long start_r = wheel_r.enc_abs_pulses;
      wheel_l.apply(1, constrain(l_pwm, 0, 200));
      wheel_r.apply(1, constrain(r_pwm, 0, 200));
      delay(constrain(dur, 50, 1000));
      stopMotors();

      long diff_l = wheel_l.enc_abs_pulses - start_l;
      long diff_r = wheel_r.enc_abs_pulses - start_r;
      SerialBT.printf("DB_RES:%ld,%ld\n", diff_l, diff_r);
    }
  }
  else if (cmd.startsWith("SET:")) {
    int secondColon = cmd.indexOf(':', 4);
    if (secondColon > 0) {
      String param = cmd.substring(4, secondColon);
      float val = cmd.substring(secondColon + 1).toFloat();

      if (param == "TP")        target_pitch = val;
      else if (param == "KP")   Kp_pitch = val;
      else if (param == "KI")   Ki_pitch = val;
      else if (param == "KD")   Kd_pitch = val;
      else if (param == "KPY")  Kp_yaw = val;
      else if (param == "KIY")  Ki_yaw = val;
      else if (param == "KV")   Kv_speed = val;
      else if (param == "KIS")  Ki_speed = val;
      else if (param == "DBL")  left_start_db = (int)val;
      else if (param == "DBR")  right_start_db = (int)val;
      else if (param == "DBLR") left_run_db = (int)val;
      else if (param == "DBRR") right_run_db = (int)val;
      else if (param == "PMAX") pwm_max = constrain((int)val, 60, PWM_MAX_LIMIT);

      resetControlStates();
      SerialBT.printf("ACK:SET:%s:%.3f\n", param.c_str(), val);
    }
  }
}

void pollBluetooth() {
  while (SerialBT.available()) {
    char c = (char)SerialBT.read();
    if (c == '\n') {
      processCommand(bt_rx_buffer);
      bt_rx_buffer = "";
    } else if (c != '\r') {
      bt_rx_buffer += c;
    }
  }
}

// ==========================================
// 11. SETUP & MAIN LOOP
// ==========================================
void setup() {
  Serial.begin(115200);

  esp_reset_reason_t reset_reason = esp_reset_reason();
  Serial.printf("\n[BOOT] Reset reason: %d%s\n", (int)reset_reason,
                reset_reason == ESP_RST_BROWNOUT ? " (BROWNOUT)" : "");

  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_MOTOR_IN3, OUTPUT);
  pinMode(PIN_MOTOR_IN4, OUTPUT);

  ledcAttachChannel(PIN_MOTOR_ENA, PWM_FREQ, PWM_RES, PWM_CH_A);
  ledcAttachChannel(PIN_MOTOR_ENB, PWM_FREQ, PWM_RES, PWM_CH_B);
  stopMotors();

  pinMode(PIN_ENCODER_L, INPUT);
  pinMode(PIN_ENCODER_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_L), isrEncoderL, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_R), isrEncoderR, FALLING);

  bool bt_ok = SerialBT.begin("ESP32_Balance_Bot");
  Serial.printf("[INIT] Bluetooth start %s, MAC %s\n", bt_ok ? "OK" : "FAILED",
                SerialBT.getBtAddressString().c_str());
  initMPU();

  last_balance_time = micros();
  last_yaw_time     = millis();
  wheel_l.stall_timer = millis();
  wheel_r.stall_timer = millis();
  tp_cmd            = target_pitch;
  Serial.println("[INIT] Ready. Motors DISARMED. Waiting for Bluetooth commands...");
}

void emitLogRow(unsigned long now_ms) {
  if (!stream_log) return;
  SerialBT.printf(
    "LOG:%lu,%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,%d,%.3f,%.3f,%.3f,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d\n",
    now_ms, i2c_fail_count,
    raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz,
    last_accel_pitch, gyro_pitch_rate, pitch_angle, last_pitch_err,
    last_p_term, last_i_term, last_d_term, last_balance_eff,
    wheel_l.effort, wheel_r.effort, wheel_l.signed_pwm, wheel_r.signed_pwm,
    wheel_speed, wheel_l.speed, wheel_r.speed,
    wheel_l.enc_signed_delta, wheel_r.enc_signed_delta,
    gyro_yaw_rate, heading_deg, yaw_correction, tp_cmd, tp_trim,
    motors_armed ? 1 : 0, safety_tripped ? 1 : 0
  );
}

void loop() {
  pollBluetooth();

  unsigned long current_micros = micros();

  // --- 100 Hz DETERMINISTIC SENSOR & BALANCE LOOP (dt = 0.010 s) ---
  if ((current_micros - last_balance_time) >= 10000) {
    last_balance_time += 10000;

    // Fallback sync if processing fell behind significantly
    if ((current_micros - last_balance_time) > 20000) {
      last_balance_time = current_micros;
    }

    const float dt_balance = 0.010f;
    readSensors(dt_balance);

    if (motors_armed && !safety_tripped) {
      float pitch_error = pitch_angle - tp_cmd;
      last_pitch_err = pitch_error;

      // 1. Tip-Over Cutoff
      if (fabsf(pitch_angle - target_pitch) > FALL_LIMIT_ANGLE) {
        safety_tripped = true;
        motors_armed   = false;
        stopMotors();
        SerialBT.println("EVENT:TRIP:TIPOVER");
        emitLogRow(millis());
        return;
      }

      // 2. Pitch PID Calculation with Conditional Anti-Windup
      bool saturated = fabsf(last_balance_eff) >= MAX_BALANCE_EFFORT;
      bool same_direction = (last_balance_eff * pitch_error) > 0.0f;
      if (!saturated || !same_direction) {
        pitch_integral += pitch_error * dt_balance;
        pitch_integral = constrain(pitch_integral, -50.0f, 50.0f);
      }

      last_p_term = Kp_pitch * pitch_error;
      last_i_term = Ki_pitch * pitch_integral;
      last_d_term = Kd_pitch * gyro_pitch_rate;

      last_balance_eff = last_p_term + last_i_term + last_d_term;
      last_balance_eff = constrain(last_balance_eff, -MAX_BALANCE_EFFORT, MAX_BALANCE_EFFORT);

      // 3. Heading Hold
      heading_deg += gyro_yaw_rate * dt_balance;
      heading_deg = constrain(heading_deg, -90.0f, 90.0f);
      yaw_correction = -(Kp_yaw * gyro_yaw_rate + Ki_yaw * heading_deg);
      yaw_correction = constrain(yaw_correction, -YAW_EFFORT_LIMIT, YAW_EFFORT_LIMIT);

      setMotors(last_balance_eff, yaw_correction);
    } else {
      stopMotors();
      trackGyroBias();
      if (stream_log) {
        last_pitch_err   = pitch_angle - tp_cmd;
        last_p_term      = 0.0f;
        last_i_term      = 0.0f;
        last_d_term      = 0.0f;
        last_balance_eff = 0.0f;
        yaw_correction   = 0.0f;
      }
    }
  }

  // --- 20 Hz SPEED LOOP, STALL PROTECTION & TELEMETRY LOGGING ---
  unsigned long current_millis = millis();
  if (current_millis - last_yaw_time >= 50) {
    last_yaw_time = current_millis;

    wheel_l.updateSpeed();
    wheel_r.updateSpeed();
    wheel_speed = 0.5f * (wheel_l.speed + wheel_r.speed);

    if (motors_armed && !safety_tripped) {
      // 4. Stall / Jam Protection (both wheels)
      if (wheel_l.checkStall(current_millis) || wheel_r.checkStall(current_millis)) {
        safety_tripped = true;
        motors_armed   = false;
        stopMotors();
        SerialBT.println("EVENT:TRIP:STALL");
        emitLogRow(current_millis);
        return;
      }

      // 5. Speed loop auto-trim
      float gain_sign = (Kp_pitch < 0.0f) ? -1.0f : 1.0f;
      tp_trim -= gain_sign * Ki_speed * wheel_speed * 0.05f;
      tp_trim  = constrain(tp_trim, -TP_TRIM_LIMIT, TP_TRIM_LIMIT);
      float lean = tp_trim - gain_sign * Kv_speed * wheel_speed;
      tp_cmd = target_pitch + constrain(lean, -TP_CMD_LIMIT, TP_CMD_LIMIT);
    }

    emitLogRow(current_millis);
  }
}