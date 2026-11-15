#include <Servo.h>

/*
 - Final Non-Blocking Servo Control (2-Servo Version)  [teammate's code + setup/loop]
 - Servos: PB6 (servo 1) and PB7 (servo 2) ONLY
 - Power: Red to battery +, Brown to shared GND
 - On-board LED: OFF while moving/stowed, ON when fully deployed.

 Demo loop added: deploy (sweep to 180), hold 10 s, stow (sweep to 0), hold 10 s, repeat.
 To use in another sketch: call setupServos() in setup(), call updateServos() every
 loop, and set targetServoAngle = 180 to deploy or 0 to stow.

 NOTE: the Servo library uses timer TIM2 on this board. That's fine here, but when the
 motors are added (PWM on PA0/PA3 = TIM2) it will clash - the main rover code drives
 the servos with TIM4 for that reason.
*/

Servo servo1;
Servo servo2;

const uint8_t PIN_SERVO1 = PB6;
const uint8_t PIN_SERVO2 = PB7;
const uint8_t PIN_LED = PC13;      // Active-LOW LED

// --- Millis() State Variables ---
int currentServoAngle = 0;
int targetServoAngle = 0;          // Set this to 180 to deploy, 0 to stow
unsigned long previousServoMillis = 0;
const unsigned long servoSweepInterval = 15; // Speed of deployment (15ms per degree)

void setupServos() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH); // Start with LED OFF (Active-LOW)

  // Attach servos with the correct pulse widths for 0-180 degrees
  servo1.attach(PIN_SERVO1, 500, 2400);
  servo2.attach(PIN_SERVO2, 500, 2400);

  servo1.write(currentServoAngle);
  servo2.write(currentServoAngle);
}

void writeAll(int angle) {
  servo1.write(angle);
  servo2.write(angle);
}

// --- Call this constantly inside your main loop() ---
void updateServos() {
  if (currentServoAngle != targetServoAngle) {
    unsigned long currentMillis = millis();

    // Check if it is time to move 1 degree
    if (currentMillis - previousServoMillis >= servoSweepInterval) {
      previousServoMillis = currentMillis;

      if (currentServoAngle < targetServoAngle) {
        currentServoAngle++; // Sweeping open
      } else {
        currentServoAngle--; // Sweeping closed
      }

      writeAll(currentServoAngle);
    }
  }

  // Debug LED: Turn ON only when fully deployed at 180 degrees
  if (currentServoAngle == 180) {
    digitalWrite(PIN_LED, LOW);
  } else {
    digitalWrite(PIN_LED, HIGH);
  }
}

// ----------------------- demo -----------------------

const unsigned long HOLD_MS = 10000;   // wait at each end
unsigned long arrivedAt = 0;
bool waiting = false;

void setup() {
  setupServos();
  delay(1000);                 // let servos settle at 0
  targetServoAngle = 180;      // start by deploying
}

void loop() {
  updateServos();

  // when the servos reach their target, hold for HOLD_MS, then go the other way
  if (currentServoAngle == targetServoAngle) {
    if (!waiting) {
      waiting = true;
      arrivedAt = millis();
    } else if (millis() - arrivedAt >= HOLD_MS) {
      waiting = false;
      targetServoAngle = (targetServoAngle == 180) ? 0 : 180;
    }
  }
}
