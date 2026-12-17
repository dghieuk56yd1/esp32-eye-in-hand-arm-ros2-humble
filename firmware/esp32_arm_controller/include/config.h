#pragma once
#include <Arduino.h>

// ---------------- Serial link to PC (ros2_control hardware interface) ----------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t CMD_TIMEOUT_MS = 500;   // watchdog: no J for this long -> freeze at current position

// ---------------- Servo PWM (ESP32 LEDC, no PCA9685) ----------------
// Signal wires go straight to ESP32 GPIOs. Servo V+ comes from the 5 V supply,
// NOT from the ESP32 3V3/USB rail; all grounds common.
constexpr int SERVO_FREQ_HZ = 50;

// ---------------- HC-SR04 ----------------
// ECHO is 5 V: use a divider (e.g. 1k / 2k) before the ESP32 pin.
constexpr int US_TRIG_PIN = 4;
constexpr int US_ECHO_PIN = 18;
constexpr uint32_t US_PERIOD_MS = 50;      // 20 Hz
constexpr float US_MAX_RANGE_M = 2.0f;
constexpr float US_MIN_RANGE_M = 0.02f;

// ---------------- Joints ----------------
// Order MUST match the ros2_control joint order in arm.ros2_control.xacro:
// joint1 base_yaw, joint2 shoulder, joint3 elbow, joint4 wrist_pitch, joint5 wrist_roll, gripper_joint
constexpr int NUM_JOINTS = 6;

struct ServoCal {
  uint8_t pin;          // ESP32 GPIO (PWM-capable output; avoid 0,2,12,15,34-39,6-11)
  float zero_deg;       // servo angle (deg) when joint = 0 rad
  float dir;            // +1 / -1
  float min_deg;        // mechanical limit (servo deg)
  float max_deg;
  uint16_t min_us;      // pulse at 0 deg
  uint16_t max_us;      // pulse at 180 deg
  float max_speed_dps;  // rate limit (servo deg / s)
};

// Servos: MG996R on joint1-3, MG90S on joint4, joint5, gripper.
// Both typ. 500-2500 us for ~180 deg (clones vary: calibrate min_us/max_us).
// TODO: calibrate each servo on the real arm (see README "Calibration").
constexpr ServoCal SERVOS[NUM_JOINTS] = {
  // pin zero  dir   min   max   min_us max_us speed
  { 13,  90.f, 1.f,  0.f, 180.f, 500,  2500,  90.f },  // joint1 base_yaw     MG996R
  { 14,  90.f, 1.f, 10.f, 170.f, 500,  2500,  60.f },  // joint2 shoulder     MG996R
  { 27,  90.f, 1.f, 10.f, 170.f, 500,  2500,  90.f },  // joint3 elbow        MG996R
  { 26,  90.f, 1.f,  0.f, 180.f, 500,  2500, 120.f },  // joint4 wrist_pitch  MG90S
  { 25,  90.f, 1.f,  0.f, 180.f, 500,  2500, 120.f },  // joint5 wrist_roll   MG90S
  { 33,  30.f, 1.f, 30.f,  95.f, 500,  2500, 180.f },  // gripper_joint      MG90S (0 rad = open)
};
