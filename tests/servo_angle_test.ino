/*
 * Servo angle test: both servos go to 0 deg, wait 10 s, go to 180 deg, wait 10 s, repeat.
 * Use it to check the real-life angles of each servo.
 *
 * Servos: signal PB6 (servo 1) and PB7 (servo 2), red to battery +, brown to GND
 * (GND shared with the Blue Pill).
 * On-board LED: OFF at 0 deg, ON at 180 deg.
 *
 * If a servo buzzes or strains at an end, it is hitting its stop:
 * raise SERVO_MIN_US (0 deg end) or lower SERVO_MAX_US (180 deg end).
 */
 
const uint8_t PIN_SERVO1 = PB6;
const uint8_t PIN_SERVO2 = PB7;
const uint8_t PIN_LED = PC13;      // on when LOW
 
const int SERVO_MIN_US = 500;      // pulse for 0 deg
const int SERVO_MAX_US = 2400;     // pulse for 180 deg
const uint32_t HOLD_MS = 10000;    // wait at each end
 
HardwareTimer *servoTimer;
uint32_t ch1, ch2;
 
uint32_t channelOf(uint8_t pin) {
  return STM_PIN_CHANNEL(pinmap_function(digitalPinToPinName(pin), PinMap_PWM));
}
 
void writeBoth(int angle) {
  uint32_t us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  servoTimer->setCaptureCompare(ch1, us, MICROSEC_COMPARE_FORMAT);
  servoTimer->setCaptureCompare(ch2, us, MICROSEC_COMPARE_FORMAT);
}
 
void setup() {
  pinMode(PIN_LED, OUTPUT);
 
  servoTimer = new HardwareTimer(TIM4);
  servoTimer->setOverflow(20000, MICROSEC_FORMAT);   // 50 Hz servo signal
  ch1 = channelOf(PIN_SERVO1);
  ch2 = channelOf(PIN_SERVO2);
  servoTimer->setMode(ch1, TIMER_OUTPUT_COMPARE_PWM1, PIN_SERVO1);
  servoTimer->setMode(ch2, TIMER_OUTPUT_COMPARE_PWM1, PIN_SERVO2);
  writeBoth(0);
  servoTimer->resume();
}
 
void loop() {
  writeBoth(0);
  digitalWrite(PIN_LED, HIGH);   // LED off = 0 deg
  delay(HOLD_MS);
 
  writeBoth(180);
  digitalWrite(PIN_LED, LOW);    // LED on = 180 deg
  delay(HOLD_MS);
}
 
