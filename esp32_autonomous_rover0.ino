/*
  Autonomous 4WD ESP32 Rover - sensor mounted at the BACK
  Sensor stays CENTERED while driving. Servo moves only to look left/right.
  Flow: drive (sensor at center, continuous readings) -> obstacle <= 25 cm ->
        STOP at once -> back up a little -> look left & right ->
        turn toward open side -> servo back to center -> drive again
  Serial Monitor: 115200 baud. Library: ESP32Servo

  Pins:
    Servo signal -> GPIO18
    HC-SR04 TRIG -> GPIO15
    HC-SR04 ECHO -> GPIO4 (via 2k series resistor)
*/

#include <ESP32Servo.h>

// ---------- Motor driver pins ----------
// Channel A = physical RIGHT side motors, Channel B = physical LEFT side motors
#define PWMA 33
#define AIN1 26
#define AIN2 27
#define STBY 25
#define BIN1 14
#define BIN2 12
#define PWMB 13

// ---------- Sensor / servo pins ----------
#define SERVO_PIN 18
#define TRIG_PIN  15
#define ECHO_PIN  4

// ---------- Tunables ----------
const bool SENSOR_AT_BACK = true;  // true = sensor faces the rear of the rover
const int  SPEED_FWD      = 190;
const int  SPEED_TURN     = 200;
const int  OBSTACLE_CM    = 25;    // stop at or below this distance
const int  EMERGENCY_CM   = 12;    // very close: act on a single reading
const int  CLEAR_CM       = 35;    // a side must be at least this open to turn there
const int  BACKUP_MS      = 350;
const int  TURN_90_MS     = 450;   // calibrate for ~90 deg pivot

const int  SERVO_LEFT     = 170;   // sensor's left; swap with SERVO_RIGHT if reversed
const int  SERVO_CENTER   = 90;    // straight along the forward path
const int  SERVO_RIGHT    = 10;
const int  SERVO_STEP_DEG = 3;     // smooth moves during the left/right look
const int  SERVO_STEP_MS  = 8;

const int  PING_INTERVAL_MS = 30;  // time between distance readings while driving
const int  PING_TIMEOUT_US  = 6000;// ~1 m max range while driving (fast)

const bool INVERT_A       = false; // flip if physical RIGHT side wiring is reversed
const bool INVERT_B       = false; // flip if physical LEFT side wiring is reversed

Servo scanServo;
int servoPos = SERVO_CENTER;
int hits = 0;                      // consecutive obstacle readings
unsigned long lastPing = 0;

// ---------- Smooth servo movement ----------
void smoothMove(int target) {
  target = constrain(target, 0, 180);
  while (servoPos != target) {
    int diff = target - servoPos;
    if (abs(diff) <= SERVO_STEP_DEG) servoPos = target;
    else servoPos += (diff > 0) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
    scanServo.write(servoPos);
    delay(SERVO_STEP_MS);
  }
}

// ---------- PWM helper (ESP32 core 2.x and 3.x) ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmSetup() { ledcAttach(PWMA, 1000, 8); ledcAttach(PWMB, 1000, 8); }
  void pwmWrite(int pin, int duty) { ledcWrite(pin, duty); }
#else
  void pwmSetup() {
    ledcSetup(8, 1000, 8); ledcAttachPin(PWMA, 8);
    ledcSetup(9, 1000, 8); ledcAttachPin(PWMB, 9);
  }
  void pwmWrite(int pin, int duty) { ledcWrite(pin == PWMA ? 8 : 9, duty); }
#endif

// ---------- Physical channel control (speed -255..255) ----------
void chanA(int speed) {            // physical right side
  if (INVERT_A) speed = -speed;
  digitalWrite(AIN1, speed > 0);
  digitalWrite(AIN2, speed < 0);
  pwmWrite(PWMA, abs(speed));
}

void chanB(int speed) {            // physical left side
  if (INVERT_B) speed = -speed;
  digitalWrite(BIN1, speed > 0);
  digitalWrite(BIN2, speed < 0);
  pwmWrite(PWMB, abs(speed));
}

// ---------- Logical drive: "forward" = toward the sensor ----------
void drive(int left, int right) {
  if (SENSOR_AT_BACK) { chanA(-left); chanB(-right); }
  else                { chanB(left);  chanA(right);  }
}

void stopMotors() { drive(0, 0); }
void forward()    { drive(SPEED_FWD, SPEED_FWD); }
void backward()   { drive(-SPEED_FWD, -SPEED_FWD); }
void pivotLeft()  { drive(-SPEED_TURN, SPEED_TURN); }
void pivotRight() { drive(SPEED_TURN, -SPEED_TURN); }

// ---------- Ultrasonic ----------
// Fast single reading used while driving (short timeout, no extra delays)
int readFastCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH, PING_TIMEOUT_US);
  if (dur == 0) return 200;        // no echo in range = far
  return (int)(dur * 0.0343 / 2);
}

// Accurate reading (median of 3) used for the left/right look
long distanceCm() {
  long v[3];
  for (int i = 0; i < 3; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long dur = pulseIn(ECHO_PIN, HIGH, 25000UL);
    v[i] = (dur == 0) ? 400 : (long)(dur * 0.0343 / 2);
    delay(8);
  }
  if (v[0] > v[1]) { long t = v[0]; v[0] = v[1]; v[1] = t; }
  if (v[1] > v[2]) { long t = v[1]; v[1] = v[2]; v[2] = t; }
  if (v[0] > v[1]) { long t = v[0]; v[0] = v[1]; v[1] = t; }
  return v[1];
}

long lookAt(int angle) {
  smoothMove(angle);
  delay(120);                      // let the servo settle
  return distanceCm();
}

// Pivot for turnMs; the servo re-centers during the turn to save time
void turnAndRecenter(bool left, int turnMs) {
  if (left) pivotLeft(); else pivotRight();
  unsigned long t0 = millis();
  smoothMove(SERVO_CENTER);        // sensor back to the forward path
  long remaining = turnMs - (long)(millis() - t0);
  if (remaining > 0) delay(remaining);
  stopMotors();
}

// ---------- Avoidance routine ----------
void avoidObstacle() {
  // 1. stop immediately
  stopMotors();
  delay(100);

  // 2. move a little backward
  backward();
  delay(BACKUP_MS);
  stopMotors();

  // 3. look left and right
  long left  = lookAt(SERVO_LEFT);
  long right = lookAt(SERVO_RIGHT);
  Serial.printf("Scan -> left: %ld cm, right: %ld cm\n", left, right);

  // 4. turn toward the side with more space (servo re-centers during the turn)
  if (left < CLEAR_CM && right < CLEAR_CM) {
    Serial.println("Dead end: turning around");
    turnAndRecenter(true, TURN_90_MS * 2);
  } else if (left >= right) {
    Serial.println("Turning left");
    turnAndRecenter(true, TURN_90_MS);
  } else {
    Serial.println("Turning right");
    turnAndRecenter(false, TURN_90_MS);
  }
  delay(100);

  hits = 0;
  lastPing = millis();
}

void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pwmSetup();
  digitalWrite(STBY, HIGH);        // enable driver
  stopMotors();

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2400);
  scanServo.write(SERVO_CENTER);   // sensor stays here while driving
  servoPos = SERVO_CENTER;

  Serial.println("Rover ready (sensor at back = front of travel)");
  delay(1500);                     // time to place the rover on the floor
  lastPing = millis();
}

void loop() {
  // Read the distance every PING_INTERVAL_MS; nothing else blocks the loop
  if (millis() - lastPing < PING_INTERVAL_MS) return;
  lastPing = millis();

  int d = readFastCm();            // sensor is fixed at center

  if (d <= OBSTACLE_CM) {
    hits++;
    stopMotors();                  // stop at the first sign of an obstacle
    if (hits >= 2 || d <= EMERGENCY_CM) {   // confirmed (or very close)
      Serial.printf("Obstacle at %d cm\n", d);
      avoidObstacle();
    }
    return;
  }

  hits = 0;
  forward();                       // path clear: keep driving
  Serial.printf("Ahead: %d cm\n", d);
}