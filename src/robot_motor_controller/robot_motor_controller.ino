/*
 * robot_motor_controller.ino
 * --------------------------
 * Arduino firmware for the 4-wheel skid steer robot.
 * Uses Adafruit Motor Shield V1 (L293D) with AFMotor.h library.
 *
 * Motor mapping:
 *   motor1 (M1) → Back Right
 *   motor2 (M2) → Back Left
 *   motor3 (M3) → Front Left
 *   motor4 (M4) → Front Right
 *
 * Serial protocol:
 *   Receives a comma-separated line: "PWM3,PWM4,PWM2,PWM1\n"
 *   Values range from -255 to 255.
 *
 *   PWM > 0  → FORWARD  at speed abs(PWM)
 *   PWM < 0  → BACKWARD at speed abs(PWM)
 *   PWM == 0 → RELEASE  (free spin / coast)
 *
 * Safety:
 *   If no valid serial message is received for 500 ms, all motors stop.
 *
 * Baud rate: 115200
 */

#include <AFMotor.h>

// ── Motor objects ─────────────────────────────────────────────────────────────
// Numbering matches the Adafruit shield terminal labels M1–M4
AF_DCMotor motor1(1);   // Back Right  (receives PWM1)
AF_DCMotor motor2(2);   // Back Left   (receives PWM2)
AF_DCMotor motor3(3);   // Front Left  (receives PWM3)
AF_DCMotor motor4(4);   // Front Right (receives PWM4)

// ── Timing constants ──────────────────────────────────────────────────────────
static const unsigned long TIMEOUT_MS = 500UL;   // stop if no cmd for 500 ms

// ── Global state ─────────────────────────────────────────────────────────────
unsigned long lastCmdTime = 0;   // millis() of last valid command

// ─────────────────────────────────────────────────────────────────────────────
// Helper: drive a single motor by signed PWM value
// ─────────────────────────────────────────────────────────────────────────────
void driveMotor(AF_DCMotor &mot, int pwm) {
  if (pwm > 0) {
    mot.setSpeed((uint8_t)constrain(pwm, 0, 255));
    mot.run(FORWARD);
  } else if (pwm < 0) {
    mot.setSpeed((uint8_t)constrain(-pwm, 0, 255));
    mot.run(BACKWARD);
  } else {
    mot.setSpeed(0);
    mot.run(RELEASE);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// Helper: stop all motors
// ─────────────────────────────────────────────────────────────────────────────
void stopAll() {
  motor1.run(RELEASE);
  motor2.run(RELEASE);
  motor3.run(RELEASE);
  motor4.run(RELEASE);
}

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // Initialise all motors stopped
  stopAll();

  lastCmdTime = millis();
  Serial.println("Arduino motor controller ready.");
}

// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  // ── Safety watchdog ─────────────────────────────────────────────────────
  if ((millis() - lastCmdTime) > TIMEOUT_MS) {
    stopAll();
  }

  // ── Read serial line ─────────────────────────────────────────────────────
  if (Serial.available() > 0) {
    // Read until newline (up to 64 chars to avoid buffer overrun)
    String line = Serial.readStringUntil('\n');
    line.trim();

    if (line.length() == 0) return;

    // ── Parse "PWM3,PWM4,PWM2,PWM1" ──────────────────────────────────────
    int values[4];
    int parsed = 0;
    char buf[64];
    line.toCharArray(buf, sizeof(buf));

    char *token = strtok(buf, ",");
    while (token != NULL && parsed < 4) {
      values[parsed++] = atoi(token);
      token = strtok(NULL, ",");
    }

    if (parsed < 4) {
      // Incomplete message – ignore and wait for next
      return;
    }

    // ── Wire up parsed values to motors ──────────────────────────────────
    // Incoming order: PWM3, PWM4, PWM2, PWM1
    int pwm3 = values[0];   // Front Left
    int pwm4 = values[1];   // Front Right
    int pwm2 = values[2];   // Back Left
    int pwm1 = values[3];   // Back Right

    driveMotor(motor3, pwm3);
    driveMotor(motor4, pwm4);
    driveMotor(motor2, pwm2);
    driveMotor(motor1, pwm1);

    lastCmdTime = millis();
  }
}
