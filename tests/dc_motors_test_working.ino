/*
 * DC motor test - TB6612FNG on Blue Pill (wiring from the team diagram)
 *
 *   PWMA=PA3  AIN1=PA1  AIN2=PA2   (motor A = FRONT wheels)
 *   PWMB=PA0  BIN1=PC14 BIN2=PC13  (motor B = BACK wheels)
 *
 * Motor A is wired reversed, so MOTOR_A_REVERSED = true flips it in code:
 * positive speed = rover moves forward, for both motors.
 *   STBY=PC15  VCC=3.3V  VM=battery +  GND common (Blue Pill, TB6612, battery)
 *
 * Runs on battery power. Unplug USB before connecting the battery pack.
 * Lift the wheels off the table for the first run.
 *
 * Sequence (repeats every cycle, 3 s pause at the start):
 *   1. Motor A forward       2 s
 *   2. Motor A backward      2 s
 *   3. Motor B forward       2 s
 *   4. Motor B backward      2 s
 *   5. Both forward          2 s
 *   6. Both backward         2 s
 *   7. Front and back in opposite directions, 1.5 s each way
 *      (front/back drive can't turn in place - this just checks both directions)
 *   8. Both ramp up 0 -> full, then down
 */
 
const uint8_t PIN_PWMA = PA3, PIN_AIN1 = PA1, PIN_AIN2 = PA2;
const uint8_t PIN_PWMB = PA0, PIN_BIN1 = PC14, PIN_BIN2 = PC13;
const uint8_t PIN_STBY = PC15;
 
const int SPEED = 180;   // 0-255
 
const bool MOTOR_A_REVERSED = true;    // front motor ran backwards when told forward
const bool MOTOR_B_REVERSED = false;   // back motor is correct
 
void setMotor(uint8_t pwm, uint8_t in1, uint8_t in2, int speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  analogWrite(pwm, constrain(abs(speed), 0, 255));
}
 
void motors(int a, int b) {
  if (MOTOR_A_REVERSED) a = -a;
  if (MOTOR_B_REVERSED) b = -b;
  digitalWrite(PIN_STBY, (a != 0 || b != 0) ? HIGH : LOW);
  setMotor(PIN_PWMA, PIN_AIN1, PIN_AIN2, a);
  setMotor(PIN_PWMB, PIN_BIN1, PIN_BIN2, b);
}
 
void step(int a, int b, uint32_t ms) {
  motors(a, b);
  delay(ms);
  motors(0, 0);
  delay(700);   // short stop between steps so you can tell them apart
}
 
void setup() {
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  motors(0, 0);
}
 
void loop() {
  delay(3000);
 
  step( SPEED,      0, 2000);   // 1. A forward
  step(-SPEED,      0, 2000);   // 2. A backward
  step(     0,  SPEED, 2000);   // 3. B forward
  step(     0, -SPEED, 2000);   // 4. B backward
  step( SPEED,  SPEED, 2000);   // 5. both forward
  step(-SPEED, -SPEED, 2000);   // 6. both backward
  step(-SPEED,  SPEED, 1500);   // 7a. front back, back forward
  step( SPEED, -SPEED, 1500);   // 7b. front forward, back back
 
  // 8. ramp up and down (finds the lowest speed that actually moves)
  for (int s = 0; s <= 255; s += 5)  { motors(s, s); delay(60); }
  for (int s = 255; s >= 0; s -= 5)  { motors(s, s); delay(60); }
  motors(0, 0);
}
 
