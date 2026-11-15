/*
 * Light + servo test (no Serial needed - the on-board LED shows the state)
 *
 * LIGHT: servo 1 (PB6) sweeps back and forth nonstop, servo 2 (PB7) holds still
 * DARK:  servo 1 stops where it is, servo 2 sweeps back and forth nonstop
 *
 * The MS18 is a positional servo (0-180 deg): it holds an angle and cannot
 * spin continuously, so "spinning" here means sweeping 0 <-> 180 nonstop.
 *
 * Light detection works on the REDUCTION from each sensor's own starting
 * level, so it doesn't matter that the 4 sensors read differently:
 *   - at power-on each sensor's normal level is measured (keep them uncovered
 *     for the first 2 seconds - LED is ON during this)
 *   - each sensor gives a ratio: now / normal (1.0 = normal, 0.5 = half the light)
 *   - DARK  when the average ratio drops below DARK_RATIO  (default 70% = 30% reduction)
 *   - LIGHT when it rises back above LIGHT_RATIO (default 80%)
 *
 * On-board LED (PC13): solid ON for 2 s at startup (measuring), then it
 * blinks at a speed set by the raw light reading:
 *   fast (~10x/s)  = bright light on the sensors
 *   slow (~1x/s)   = little or no light / sensors read ~0 (check 3.3V wiring)
 *   (uses the BRIGHTEST of the 4 sensors, so one working sensor is enough)
 *   Cover the sensors: the blinking should slow down.
 *
 * Photosensors: PA4..PA7, each 3.3V -> photosensor -> pin -> 10k -> GND
 * Servos: signal PB6 / PB7, red to battery +, brown to GND (shared with Blue Pill)
 */
 
const uint8_t PIN_LIGHT[4] = {PA4, PA5, PA6, PA7};
const uint8_t PIN_SERVO1 = PB6;
const uint8_t PIN_SERVO2 = PB7;
const uint8_t PIN_LED = PC13;     // on when LOW
 
const float DARK_RATIO  = 0.70;   // dark  = below 70% of normal light
const float LIGHT_RATIO = 0.80;   // light = back above 80% of normal light
 
const int SWEEP_STEP_DEG = 2;     // degrees per step
const int SWEEP_STEP_MS  = 15;    // ms per step (~1.4 s for a full sweep)
const int SERVO_MIN_US = 500;     // 0 deg
const int SERVO_MAX_US = 2400;    // 180 deg
 
HardwareTimer *servoTimer;
uint32_t ch1, ch2;
 
float normalLevel[4];
bool dark = false;
 
int angle1 = 0, dir1 = 1;
int angle2 = 0, dir2 = 1;
uint32_t lastStep = 0;
 
uint32_t channelOf(uint8_t pin) {
  return STM_PIN_CHANNEL(pinmap_function(digitalPinToPinName(pin), PinMap_PWM));
}
 
void writeServo(uint32_t ch, int angle) {
  servoTimer->setCaptureCompare(ch, map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US),
                                MICROSEC_COMPARE_FORMAT);
}
 
// move one servo a step along its sweep, reversing at the ends
void sweepStep(uint32_t ch, int &angle, int &dir) {
  angle += dir * SWEEP_STEP_DEG;
  if (angle >= 180) { angle = 180; dir = -1; }
  if (angle <= 0)   { angle = 0;   dir = 1; }
  writeServo(ch, angle);
}
 
// average of 8 readings on one sensor
float readSensor(uint8_t i) {
  long sum = 0;
  for (int s = 0; s < 8; s++) sum += analogRead(PIN_LIGHT[i]);
  return sum / 8.0;
}
 
// average of (current / normal) over the 4 sensors
float lightRatio() {
  float total = 0;
  for (uint8_t i = 0; i < 4; i++) total += readSensor(i) / normalLevel[i];
  return total / 4;
}
 
void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);   // LED on while measuring normal light
  for (uint8_t i = 0; i < 4; i++) pinMode(PIN_LIGHT[i], INPUT_ANALOG);
 
  servoTimer = new HardwareTimer(TIM4);
  servoTimer->setOverflow(20000, MICROSEC_FORMAT);   // 50 Hz servo signal
  ch1 = channelOf(PIN_SERVO1);
  ch2 = channelOf(PIN_SERVO2);
  servoTimer->setMode(ch1, TIMER_OUTPUT_COMPARE_PWM1, PIN_SERVO1);
  servoTimer->setMode(ch2, TIMER_OUTPUT_COMPARE_PWM1, PIN_SERVO2);
  writeServo(ch1, angle1);
  writeServo(ch2, angle2);
  servoTimer->resume();
 
  // measure each sensor's normal level for 2 s (keep sensors uncovered)
  float sum[4] = {0, 0, 0, 0};
  const int samples = 20;
  for (int s = 0; s < samples; s++) {
    for (uint8_t i = 0; i < 4; i++) sum[i] += readSensor(i);
    delay(100);
  }
  for (uint8_t i = 0; i < 4; i++) {
    normalLevel[i] = sum[i] / samples;
    if (normalLevel[i] < 1) normalLevel[i] = 1;    // avoid divide by zero
  }
  digitalWrite(PIN_LED, HIGH);  // LED off = light
}
 
uint32_t lastBlink = 0;
bool ledOn = false;
 
// highest raw reading of the 4 sensors (0 = no light/no signal, 1023 = max)
// (highest, not average, so a single working sensor still changes the blink)
int rawAverage() {
  float m = 0;
  for (uint8_t i = 0; i < 4; i++) { float v = readSensor(i); if (v > m) m = v; }
  return (int)m;
}
 
void loop() {
  // LED blink speed follows the raw light reading:
  //   brighter = faster blinking (down to 50 ms), darker = slower (up to 1 s).
  //   Very slow (~1 blink/s) all the time = sensors read ~0: wiring problem.
  int raw = rawAverage();
  uint32_t blinkMs = map(constrain(raw, 0, 1023), 0, 1023, 1000, 50);
  if (millis() - lastBlink >= blinkMs) {
    lastBlink = millis();
    ledOn = !ledOn;
    digitalWrite(PIN_LED, ledOn ? LOW : HIGH);
  }
 
  float r = lightRatio();
  if (!dark && r < DARK_RATIO)  dark = true;
  if (dark  && r > LIGHT_RATIO) dark = false;
 
  if (millis() - lastStep >= (uint32_t)SWEEP_STEP_MS) {
    lastStep = millis();
    if (dark) sweepStep(ch2, angle2, dir2);   // dark: servo 2 sweeps, servo 1 holds
    else      sweepStep(ch1, angle1, dir1);   // light: servo 1 sweeps, servo 2 holds
  }
}
 
