// ESP32 arm controller: servos on ESP32 GPIO PWM (LEDC via ESP32Servo) + HC-SR04, ASCII serial protocol.
//
// PC -> ESP32:  "J,<q1>,<q2>,<q3>,<q4>,<q5>,<q6>\n"   joint targets in rad
//               "P\n"                                  ping
//               "H\n"                                  hold: freeze at current pose, ignore J until E
//               "E\n"                                  enable: accept J again (re-attaches servos)
//               "D\n"                                  detach: stop PWM, servos go limp (arm may drop!)
// Watchdog: after the first J, if no J arrives for CMD_TIMEOUT_MS the targets are frozen
// at the current (rate-limited) position, so a crashed PC stops the arm where it is.
// ESP32 -> PC:  "S,<q1>,...,<q6>\n"                    currently commanded joint positions (rad, after rate limit)
//               "R,<range_m>\n"                        ultrasonic range in m (-1 = invalid)
//               "K\n"                                  pong
#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

static Servo servos[NUM_JOINTS];

static float target_deg[NUM_JOINTS];
static float current_deg[NUM_JOINTS];
static uint32_t last_cmd_ms = 0;
static bool cmd_seen = false;     // watchdog armed after the first J
static bool holding = false;      // set by H (ros2_control on_deactivate)
static bool attached = false;
static bool wd_tripped = false;

// ---------------- servo helpers ----------------
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float rad_to_servo_deg(int i, float rad) {
  const ServoCal &c = SERVOS[i];
  return clampf(c.zero_deg + c.dir * rad * 180.0f / PI, c.min_deg, c.max_deg);
}

static float servo_deg_to_rad(int i, float deg) {
  const ServoCal &c = SERVOS[i];
  return (deg - c.zero_deg) / c.dir * PI / 180.0f;
}

static void attach_all() {
  if (attached) return;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    servos[i].setPeriodHertz(SERVO_FREQ_HZ);
    servos[i].attach(SERVOS[i].pin, SERVOS[i].min_us, SERVOS[i].max_us);
  }
  attached = true;
}

static void detach_all() {
  for (int i = 0; i < NUM_JOINTS; ++i) servos[i].detach();
  attached = false;
}

static void freeze_targets() {
  for (int i = 0; i < NUM_JOINTS; ++i) target_deg[i] = current_deg[i];
}

static void write_servo(int i, float deg) {
  const ServoCal &c = SERVOS[i];
  const float us = c.min_us + (c.max_us - c.min_us) * deg / 180.0f;
  servos[i].writeMicroseconds((int)us);
}

// ---------------- HC-SR04 (interrupt based, non blocking) ----------------
static volatile uint32_t echo_rise_us = 0;
static volatile uint32_t echo_width_us = 0;
static volatile bool echo_ready = false;

static void IRAM_ATTR echo_isr() {
  const uint32_t now = micros();
  if (digitalRead(US_ECHO_PIN)) {
    echo_rise_us = now;
  } else {
    echo_width_us = now - echo_rise_us;
    echo_ready = true;
  }
}

static float range_hist[3] = {-1, -1, -1};
static uint8_t range_idx = 0;

static float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}

static void ultrasonic_update() {
  static uint32_t last_trig_ms = 0;
  const uint32_t now = millis();
  if (now - last_trig_ms < US_PERIOD_MS) return;

  // publish result of previous trigger
  float r = -1.0f;
  if (echo_ready) {
    r = echo_width_us * 343.0f / 2.0f / 1e6f;
    if (r < US_MIN_RANGE_M || r > US_MAX_RANGE_M) r = -1.0f;
  }
  range_hist[range_idx] = r;
  range_idx = (range_idx + 1) % 3;
  const float m = median3(range_hist[0], range_hist[1], range_hist[2]);
  Serial.printf("R,%.3f\n", m);

  // new trigger
  echo_ready = false;
  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);
  last_trig_ms = now;
}

// ---------------- serial protocol ----------------
static char line_buf[128];
static size_t line_len = 0;

static void handle_line(char *line) {
  switch (line[0]) {
    case 'P': Serial.print("K\n"); return;
    case 'H': holding = true; freeze_targets(); return;
    case 'E': holding = false; attach_all(); last_cmd_ms = millis(); return;
    case 'D': freeze_targets(); detach_all(); return;
    default: break;
  }
  if (line[0] != 'J' || line[1] != ',' || holding) return;

  float q[NUM_JOINTS];
  int n = 0;
  char *save = nullptr;
  for (char *tok = strtok_r(line + 2, ",", &save); tok && n < NUM_JOINTS;
       tok = strtok_r(nullptr, ",", &save)) {
    q[n++] = atof(tok);
  }
  if (n != NUM_JOINTS) return;  // malformed -> ignore
  for (int i = 0; i < NUM_JOINTS; ++i) target_deg[i] = rad_to_servo_deg(i, q[i]);
  last_cmd_ms = millis();
  cmd_seen = true;
  wd_tripped = false;
  attach_all();
}

static void serial_update() {
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line_len > 0) {
        line_buf[line_len] = '\0';
        handle_line(line_buf);
        line_len = 0;
      }
    } else if (line_len < sizeof(line_buf) - 1) {
      line_buf[line_len++] = ch;
    } else {
      line_len = 0;  // overflow -> drop line
    }
  }
}

// ---------------- motion (rate limited) ----------------
static void servo_update() {
  static uint32_t last_us = micros();
  const uint32_t now = micros();
  const float dt = (now - last_us) / 1e6f;
  if (dt < 0.01f) return;  // 100 Hz
  last_us = now;

  if (!attached) return;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const float step = SERVOS[i].max_speed_dps * dt;
    current_deg[i] += clampf(target_deg[i] - current_deg[i], -step, step);
    write_servo(i, current_deg[i]);
  }
}

static void state_update() {
  static uint32_t last_ms = 0;
  const uint32_t now = millis();
  if (now - last_ms < 20) return;  // 50 Hz
  last_ms = now;
  Serial.print("S");
  for (int i = 0; i < NUM_JOINTS; ++i) Serial.printf(",%.4f", servo_deg_to_rad(i, current_deg[i]));
  Serial.print("\n");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  // ESP32Servo uses the LEDC timers; reserve all 4 so each servo gets a channel.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (int i = 0; i < NUM_JOINTS; ++i) {
    target_deg[i] = current_deg[i] = rad_to_servo_deg(i, 0.0f);
    servos[i].setPeriodHertz(SERVO_FREQ_HZ);
    servos[i].attach(SERVOS[i].pin, SERVOS[i].min_us, SERVOS[i].max_us);
    write_servo(i, current_deg[i]);
    delay(150);  // stagger start-up to limit inrush current on the 5 V rail
  }
  attached = true;

  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(US_ECHO_PIN), echo_isr, CHANGE);
}

void loop() {
  serial_update();
  if (cmd_seen && !wd_tripped && millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    freeze_targets();  // PC silent: stop where we are (servos keep holding torque)
    wd_tripped = true;
  }
  servo_update();
  ultrasonic_update();
  state_update();
}
