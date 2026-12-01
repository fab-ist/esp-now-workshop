#include <WiFi.h>
#include <esp_now.h>

// ---------------- Motor A pins ----------------
int motor1Pin1 = 27;
int motor1Pin2 = 26;
int enable1Pin = 14;

// ---------------- PWM ----------------
const int freq = 30000;
const int pwmChannel = 0;
const int resolution = 8;       // duty 0..255
const int MAX_DUTY = 255;
const int MIN_DUTY = 150;       // minimum duty that actually spins the motor (stiction) - tune!

// ---------------- PID ----------------
// NOTE: your velocities are tiny (~0.005), so gains must be large to produce
// duty values in the 0..255 range. Start with Kp only, then add Ki, then Kd.
float Kp = 20000.0;
float Ki = 5000.0;
float Kd = 0.0;

float integral = 0.0;
float prevError = 0.0;
const float INTEGRAL_LIMIT = MAX_DUTY;  // anti-windup clamp (in output units, applied to Ki*integral)

// ---------------- Incoming data ----------------
typedef struct {
  float rotational_velocity;  // measured
  float target_velocity;      // setpoint
} Message;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool newData = false;
volatile unsigned long lastRxTime = 0;
Message incoming;

const unsigned long RX_TIMEOUT_MS = 500;  // stop motor if sender goes silent

// Core 3.x signature
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Message)) return;
  portENTER_CRITICAL(&dataMux);
  memcpy(&incoming, data, sizeof(incoming));
  newData = true;
  lastRxTime = millis();
  portEXIT_CRITICAL(&dataMux);
}
// Core 2.x signature instead:
// void onReceive(const uint8_t *mac, const uint8_t *data, int len)

void stopMotor() {
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  ledcWrite(enable1Pin, 0);
}

void resetPID() {
  integral = 0.0;
  prevError = 0.0;
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  ledcAttachChannel(enable1Pin, freq, resolution, pwmChannel);
  stopMotor();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onReceive);

  Serial.println("Receiver ready (PID)");
}

void loop() {
  static unsigned long lastPidTime = 0;

  // Failsafe: no data recently -> stop and reset
  unsigned long lastRx;
  portENTER_CRITICAL(&dataMux);
  lastRx = lastRxTime;
  portEXIT_CRITICAL(&dataMux);

  if (lastRx == 0 || millis() - lastRx > RX_TIMEOUT_MS) {
    stopMotor();
    resetPID();
    lastPidTime = 0;
    return;
  }

  // Only run PID when a fresh packet has arrived
  if (!newData) return;

  Message msg;
  portENTER_CRITICAL(&dataMux);
  msg = incoming;
  newData = false;
  portEXIT_CRITICAL(&dataMux);

  unsigned long now = micros();
  if (lastPidTime == 0) {          // first sample after (re)start
    lastPidTime = now;
    prevError = msg.target_velocity - msg.rotational_velocity;
    return;
  }
  float dt = (now - lastPidTime) / 1e6f;
  lastPidTime = now;
  if (dt <= 0) return;

  // ---- PID ----
  float error = msg.target_velocity - msg.rotational_velocity;

  integral += error * dt;
  // anti-windup: clamp the integral term's contribution
  if (Ki > 0) {
    float iMax = INTEGRAL_LIMIT / Ki;
    integral = constrain(integral, -iMax, iMax);
  }

  float derivative = (error - prevError) / dt;
  prevError = error;

  float output = Kp * error + Ki * integral + Kd * derivative;

  // ---- Drive motor ----
  // positive output = forward (speed up), negative = reverse
  bool forward = output >= 0;
  float mag = fabsf(output);

  int duty = 0;
  if (mag > 0.5f) {
    duty = constrain((int)mag, 0, MAX_DUTY);
    if (duty < MIN_DUTY) duty = MIN_DUTY;   // overcome stiction
  }

  if (duty == 0) {
    stopMotor();
  } else {
    digitalWrite(motor1Pin1, forward ? HIGH : LOW);
    digitalWrite(motor1Pin2, forward ? LOW : HIGH);
    ledcWrite(enable1Pin, duty);
  }

  Serial.printf("target=%.4f meas=%.4f err=%.4f out=%.1f duty=%d %s\n",
                msg.target_velocity, msg.rotational_velocity, error, output, duty,
                forward ? "FWD" : "REV");
}
