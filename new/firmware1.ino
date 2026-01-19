#include <Arduino.h>
#include <ModbusMaster.h>
#include <Servo.h>
#include "Kinematics.h"
#include "JY901_Serial.h"
#include "Encoder2RPM.h"
#include "PPM_Signal.h"

// ================================================================
// CONFIG
// ================================================================
#define COUNTS_PER_REV 3200
#define MAX_RPM 100
#define WHEEL_DIAMETER 0.1709324
#define LR_WHEELS_DISTANCE 0.44835
#define FR_WHEELS_DISTANCE 0.30

// ================================================================
// PIN
// ================================================================
#define TEENSY_LED_PIN 13
#define STATUS_LED_PIN 9
#define EMERGENCY_PIN 28
#define TOUCHLESS_SWITCH_PIN 29
#define PPM_SIGNAL_PIN 8
#define AUTO_DOOR_PIN_1 16
#define AUTO_DOOR_PIN_2 17
#define BMS_RS485_DIR_PIN 6
#define TEENSY_RS485_DIR_PIN 37
#define BUMPER_PIN 24

// ================================================================
// SERIAL
// ================================================================
#define MODBUS_SERIAL Serial5
#define BMS_SERIAL    Serial1
#define IMU_SERIAL    Serial3

// ================================================================
// MODBUS
// ================================================================
#define REG_ENABLE        0x200E
#define REG_TARGET_SPEED  0x2088
#define REG_ACCDEC_TIMES  0x2080
#define REG_ENCODER       0x20A7

#define DRIVE_ENABLE      0x08
#define DRIVE_DISABLE     0x07
#define DRIVE_CLEAR_FAULT 0x06

// ================================================================
// OBJECTS
// ================================================================
Kinematics kinematics(
  Kinematics::DIFFERENTIAL_DRIVE,
  MAX_RPM,
  WHEEL_DIAMETER,
  FR_WHEELS_DISTANCE,
  LR_WHEELS_DISTANCE
);

ModbusMaster modbus_drive;
Encoder2RPM motor_encoder_left(COUNTS_PER_REV);
Encoder2RPM motor_encoder_right(COUNTS_PER_REV);
PPM_Signal remote_chs(PPM_SIGNAL_PIN);

// ================================================================
// STATE
// ================================================================
float g_req_linear_vel_x = 0;
float g_req_linear_vel_y = 0;
float g_req_angular_vel_z = 0;

float current_rpm_left = 0;
float current_rpm_right = 0;

int16_t smooth_motor_rpm_left = 0;
int16_t smooth_motor_rpm_right = 0;

bool b_EnableDrive = false;
bool b_zltech_status = true;

// ================================================================
// PROTOCOL (TX → ROS) 24 bytes
// ================================================================
uint8_t pkg_data[24];
uint8_t frame_counter = 0;

// ================================================================
// SERIAL RX (ROS → Teensy)
// packet: FF | id | len | cmd | vx | vy | wz | cs
// ================================================================
uint8_t rx_buf[16];
uint8_t rx_idx = 0;
elapsedMicros t_rx;
#define RX_TIMEOUT_US 50000   // 50 ms safety stop

// ================================================================
// TIMERS (HARD REALTIME)
// ================================================================
elapsedMicros t_send;
elapsedMicros t_control;
elapsedMicros t_imu;
elapsedMicros t_modbus;

// Target rates
#define SEND_PERIOD_US     20000   // 50 Hz
#define CONTROL_PERIOD_US  20000   // 50 Hz
#define IMU_PERIOD_US      20000   // 50 Hz
#define MODBUS_PERIOD_US   50000   // 20 Hz

// ================================================================
// MODBUS DIR
// ================================================================
void preTransmission()  { digitalWrite(TEENSY_RS485_DIR_PIN, HIGH); }
void postTransmission() { digitalWrite(TEENSY_RS485_DIR_PIN, LOW);  }

// ================================================================
// SERIAL RX TASK (AUTO from ROS)
// ================================================================
void serial_rx_task() {

  while (Serial.available()) {

    uint8_t b = Serial.read();

    if (rx_idx == 0 && b != 0xFF) continue;

    rx_buf[rx_idx++] = b;
    t_rx = 0;

    if (rx_idx >= 10) {

      uint8_t cs = 0;
      for (int i = 0; i < 9; i++) cs += rx_buf[i];

      if (cs == rx_buf[9] &&
          rx_buf[1] == 0x01 &&
          rx_buf[3] == 0x01) {

        int16_t vx = rx_buf[4] | (rx_buf[5] << 8);
        int16_t vy = rx_buf[6] | (rx_buf[7] << 8);
        int16_t wz = rx_buf[8] | (rx_buf[9] << 8);

        g_req_linear_vel_x  = vx / 1000.0f;
        g_req_linear_vel_y  = vy / 1000.0f;
        g_req_angular_vel_z = wz / 1000.0f;

        b_EnableDrive = true;
      }

      rx_idx = 0;
    }
  }

  // safety timeout
  if (t_rx > RX_TIMEOUT_US) {
    g_req_linear_vel_x = 0;
    g_req_angular_vel_z = 0;
    b_EnableDrive = false;
  }
}

// ================================================================
// CONTROL TASK (50 Hz)
// ================================================================
void control_task() {

  bool emergency = digitalRead(EMERGENCY_PIN) == LOW;
  bool bumper    = digitalRead(BUMPER_PIN)    == LOW;

  if (emergency || bumper) {
    g_req_linear_vel_x = 0;
    g_req_angular_vel_z = 0;
    b_EnableDrive = false;
    modbus_drive.writeSingleRegister(REG_ENABLE, DRIVE_DISABLE);
    return;
  }

  int32_t *chs = remote_chs.read_rc();

  if (chs[5] > 750) {   // MANUAL
    float lin_x = (chs[2] - 500) * 0.002;
    float ang_z = (chs[1] - 500) * 0.002;

    if (abs(lin_x) < 0.05) lin_x = 0;
    if (abs(ang_z) < 0.05) ang_z = 0;

    auto rpm = kinematics.getRPM(lin_x, 0, ang_z);
    smooth_motor_rpm_left  = rpm.motor1;
    smooth_motor_rpm_right = rpm.motor2;

  } else {             // AUTO (ROS)
    auto rpm = kinematics.getRPM(
      g_req_linear_vel_x,
      g_req_linear_vel_y,
      g_req_angular_vel_z
    );
    smooth_motor_rpm_left  = -rpm.motor1;
    smooth_motor_rpm_right =  rpm.motor2;
  }

  if (b_EnableDrive) {
    modbus_drive.setTransmitBuffer(0, smooth_motor_rpm_right);
    modbus_drive.setTransmitBuffer(1, smooth_motor_rpm_left);
    modbus_drive.writeMultipleRegisters(REG_TARGET_SPEED, 2);
  }
}

// ================================================================
// MODBUS READ (20 Hz)
// ================================================================
void modbus_task() {
  if (!b_EnableDrive) return;

  if (modbus_drive.readHoldingRegisters(REG_ENCODER, 4)
      == modbus_drive.ku8MBSuccess) {

    uint32_t r = (modbus_drive.getResponseBuffer(0) << 16)
               | modbus_drive.getResponseBuffer(1);
    uint32_t l = (modbus_drive.getResponseBuffer(2) << 16)
               | modbus_drive.getResponseBuffer(3);

    current_rpm_right = motor_encoder_right.getRPM((int32_t)r);
    current_rpm_left  = motor_encoder_left.getRPM(-(int32_t)l);
    b_zltech_status = true;
  } else {
    b_zltech_status = false;
  }
}

// ================================================================
// IMU (50 Hz)
// ================================================================
void imu_task() {
  JY901.receiveSerialData();

  int16_t gx = JY901.getGyroX() * 1000;
  int16_t gy = JY901.getGyroY() * 1000;
  int16_t gz = JY901.getGyroZ() * 1000;

  int16_t ax = JY901.getAccX() * 1000;
  int16_t ay = JY901.getAccY() * 1000;
  int16_t az = JY901.getAccZ() * 1000;

  pkg_data[3]  = gx & 0xFF; pkg_data[4]  = gx >> 8;
  pkg_data[5]  = gy & 0xFF; pkg_data[6]  = gy >> 8;
  pkg_data[7]  = gz & 0xFF; pkg_data[8]  = gz >> 8;

  pkg_data[9]  = ax & 0xFF; pkg_data[10] = ax >> 8;
  pkg_data[11] = ay & 0xFF; pkg_data[12] = ay >> 8;
  pkg_data[13] = az & 0xFF; pkg_data[14] = az >> 8;
}

// ================================================================
// SEND ROS (TX 50 Hz)
// ================================================================
void send_task() {

  auto vel = kinematics.getVelocities(
    current_rpm_left,
    current_rpm_right,
    0, 0
  );

  pkg_data[0] = 0xFF;
  pkg_data[1] = 0xFF;
  pkg_data[2] = 23;

  int16_t vx = vel.linear_x  * 1000;
  int16_t vy = vel.linear_y  * 1000;
  int16_t wz = vel.angular_z * 1000;

  pkg_data[15] = vx & 0xFF; pkg_data[16] = vx >> 8;
  pkg_data[17] = vy & 0xFF; pkg_data[18] = vy >> 8;
  pkg_data[19] = wz & 0xFF; pkg_data[20] = wz >> 8;

  pkg_data[21] = frame_counter++;
  pkg_data[22] = b_zltech_status ? 1 : 0;

  uint8_t cs = 0;
  for (int i = 0; i < 23; i++) cs += pkg_data[i];
  pkg_data[23] = cs;

  Serial.write(pkg_data, 24);
}

// ================================================================
// SETUP
// ================================================================
void setup() {
  Serial.begin(115200);

  pinMode(TEENSY_LED_PIN, OUTPUT);
  pinMode(EMERGENCY_PIN, INPUT);
  pinMode(BUMPER_PIN, INPUT);

  pinMode(BMS_RS485_DIR_PIN, OUTPUT);
  pinMode(TEENSY_RS485_DIR_PIN, OUTPUT);

  MODBUS_SERIAL.begin(115200);
  IMU_SERIAL.begin(115200);

  modbus_drive.begin(1, MODBUS_SERIAL);
  modbus_drive.preTransmission(preTransmission);
  modbus_drive.postTransmission(postTransmission);

  JY901.attach(IMU_SERIAL);

  t_send = t_control = t_imu = t_modbus = 0;
}

// ================================================================
// LOOP (DETERMINISTIC)
// ================================================================
void loop() {

  serial_rx_task();   // 👈 ฟัง cmd_vel จาก ROS

  if (t_control >= CONTROL_PERIOD_US) {
    t_control -= CONTROL_PERIOD_US;
    control_task();
  }

  if (t_modbus >= MODBUS_PERIOD_US) {
    t_modbus -= MODBUS_PERIOD_US;
    modbus_task();
  }

  if (t_imu >= IMU_PERIOD_US) {
    t_imu -= IMU_PERIOD_US;
    imu_task();
  }

  if (t_send >= SEND_PERIOD_US) {
    t_send -= SEND_PERIOD_US;
    send_task();
    digitalWrite(TEENSY_LED_PIN, !digitalRead(TEENSY_LED_PIN));
  }
}
