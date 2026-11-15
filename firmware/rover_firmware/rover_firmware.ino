/* SpaceApps Ottawa 2026 - Rover firmware (Blue Pill, ST core). Non-blocking state machine.
 * DEPLOYMENT: WAIT_DARK -> WAIT_DOOR -> DOOR_OPENING -> DRIVE_OUT -> OPEN_PANELS
 * OPERATIONAL: HEARTBEAT +15/-10/+5/-10 cm, 10 s pause, dust opacity (tau) checked live.
 * SURVIVAL at tau >= 3.0: close -> wait for tau < 3.0 for 2 s -> CLEAN (shake x3, open) -> HEARTBEAT
 *   Data: Opportunity saw tau ~0.5 normally and ~10.8 in the June 2018 storm, which ended the mission
 *   (its panels could not stow). NASA estimated tau < ~2.0 was needed for it to recharge.
 * Servos on TIM4 (Servo lib clashes with motor PWM). Never connect battery and USB together. */

// ================================ SETTINGS ================================
const uint8_t PIN_PWMA = PA3, PIN_AIN1 = PA1, PIN_AIN2 = PA2;
const uint8_t PIN_PWMB = PA0, PIN_BIN1 = PC14, PIN_BIN2 = PC13;  // move BIN2 to PB13 to free the LED
const uint8_t PIN_STBY = PC15, PIN_IR = PB12, PIN_LED = PC13;
const uint8_t PIN_SERVO[2] = {PB6, PB7};
const uint8_t PIN_LIGHT[4] = {PA4, PA5, PA6, PA7};
const bool LED_DEBUG = false;          // true only after BIN2 is off PC13: LED shows every state
const bool IR_ACTIVE_LOW = true;       // IR module output is LOW when it sees something
const uint8_t MAJORITY = 3;            // light sensors that must agree

const bool INVERT_FRONT = true, INVERT_BACK = false;
const int DRIVE_SPEED = 180;           // 0-255
const float MS_PER_CM = 40.0;          // drive time per cm at DRIVE_SPEED (tune!)
const int HEARTBEAT_CM[] = {15, -10, 5, -10};   // + forward, - back, must add up to 0
const uint32_t BETWEEN_MOVES_MS = 300, HEARTBEAT_PAUSE_MS = 10000;

// All light thresholds are relative to each sensor's own reference (the box/room need not be fully dark)
const float LANDER_DARK_RATIO = 0.70;  // in the lander = below 70% of the power-on reading
const int ABS_DARK = 150;              // ...or below this raw reading (powered on already in the dark)
const float DOOR_RATIO = 1.25;         // door open = 25% brighter than the lander reading
const uint32_t DARK_CONFIRM_MS = 2000, DOOR_CONFIRM_MS = 500;
const uint32_t GRACE_MS = 400;         // flickers shorter than this don't reset a "held for X s" timer
const uint32_t DOOR_OPEN_WAIT_MS = 5000, DRIVE_OUT_MS = 3600;   // +20% for traction loss
// Tau (optical depth), Beer-Lambert: light = normal * e^-(tau - TAU_CLEAR) / K. The room storm only dims
// the lights, so K scales it onto Mars' range: light at STORM_LIGHT of normal = tau TAU_SURVIVAL.
const float TAU_CLEAR = 0.5;           // typical tau at Opportunity's site = light at deployment
const float TAU_SURVIVAL = 3.0;        // enter survival at or above this
const float TAU_RECOVER = 2.0;         // leave below this: NASA's recharge estimate (~80% of normal light)
const float STORM_LIGHT = 0.70;        // reading at 70% of normal = tau 3.0 (raise to 0.8 if still too hard)
const uint32_t TAU_CONFIRM_MS = 2000;  // tau must stay past the threshold this long

const int SERVO_MIN_US = 500, SERVO_MAX_US = 2400;  // pulse for 0 and 180 deg
const int ANGLE_CLOSED[2] = {0, 0}, ANGLE_PARTIAL[2] = {40, 40}, ANGLE_OPEN[2] = {170, 170};
const uint32_t SERVO_STEP_US = 15000;  // 1 degree per 15 ms: slow open/close, easy on the hinges
const bool RELAX_SERVOS = true;        // survival: stop servo pulses once closed (no humming, saves power)
const float SHAKE_SPEEDUP = 1.3;       // cleaning shakes move 30% faster (final full open stays slow)
const uint8_t SHAKE_PASSES = 3;
// ============================== END SETTINGS ==============================

enum State { WAIT_DARK, WAIT_DOOR, DOOR_OPENING, DRIVE_OUT, OPEN_PANELS,
             HEARTBEAT, SURVIVAL_CLOSE, SURVIVAL_WAIT, CLEAN };
const uint8_t HB_STEPS = sizeof(HEARTBEAT_CM) / sizeof(HEARTBEAT_CM[0]);

State state = WAIT_DARK;
uint32_t stateStart = 0;   // millis() when the current state or sub-step began
uint8_t step = 0;          // sub-step inside HEARTBEAT and CLEAN
bool moving = false;       // heartbeat move in progress
uint32_t heldSince = 0;    // timer for "condition held for X ms"

int light[4], bootLight[4], landerLight[4], normalLight[4];
float tau = TAU_CLEAR;
bool irSawDoor = false;
HardwareTimer *servoTimer;
uint32_t servoCh[2], lastServoStep = 0;   // micros()
int servoAngle[2], servoTarget[2];

void enter(State s) { state = s; stateStart = millis(); step = 0; heldSince = 0; moving = false; }
bool elapsed(uint32_t ms) { return millis() - stateStart >= ms; }

uint32_t lastTrue = 0;
bool held(bool cond, uint32_t ms) {        // true once cond has stayed true for ms (gaps < GRACE_MS ok)
  uint32_t now = millis();
  if (cond) { if (heldSince == 0) heldSince = now; lastTrue = now; }
  else if (now - lastTrue > GRACE_MS) heldSince = 0;
  return cond && heldSince != 0 && now - heldSince >= ms;
}

void readLights() {
  for (uint8_t i = 0; i < 4; i++) {
    long sum = 0;
    for (uint8_t s = 0; s < 4; s++) sum += analogRead(PIN_LIGHT[i]);
    light[i] = sum / 4;
  }
}

bool irSees() { return digitalRead(PIN_IR) == (IR_ACTIVE_LOW ? LOW : HIGH); }

// Per sensor: tau = TAU_CLEAR + K * ln(normal / now). Dirt only pushes a sensor's tau up, so use the
// 2nd-lowest of 4: ignores 2 dirty sensors and 1 bright outlier.
void updateTau() {
  const float K = (TAU_SURVIVAL - TAU_CLEAR) / logf(1.0 / STORM_LIGHT);
  float t[4];
  for (uint8_t i = 0; i < 4; i++)
    t[i] = max(0.0f, TAU_CLEAR + K * logf((float)max(normalLight[i], 1) / max(light[i], 1)));
  for (uint8_t i = 1; i < 4; i++)          // sort ascending
    for (uint8_t j = i; j > 0 && t[j] < t[j - 1]; j--) { float x = t[j]; t[j] = t[j - 1]; t[j - 1] = x; }
  tau = t[4 - MAJORITY];
}

// true if at least MAJORITY sensors pass test(i), e.g. light[i] < ABS_DARK
template <class F> bool majority(F test) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) if (test(i)) n++;
  return n >= MAJORITY;
}

void setMotor(uint8_t pwm, uint8_t in1, uint8_t in2, int speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  analogWrite(pwm, constrain(abs(speed), 0, 255));
}
void drive(int speed) {                    // + forward, - backward, 0 stop
  digitalWrite(PIN_STBY, speed != 0 ? HIGH : LOW);
  setMotor(PIN_PWMA, PIN_AIN1, PIN_AIN2, INVERT_FRONT ? -speed : speed);
  setMotor(PIN_PWMB, PIN_BIN1, PIN_BIN2, INVERT_BACK ? -speed : speed);
  if (speed == 0) digitalWrite(PIN_BIN2, HIGH);   // BIN2 = on-board LED: keep it off (it lights the sensors)
}

void writeServo(uint8_t i, int angle) {
  servoAngle[i] = constrain(angle, 0, 180);
  servoTimer->setCaptureCompare(servoCh[i], map(servoAngle[i], 0, 180, SERVO_MIN_US, SERVO_MAX_US),
                                MICROSEC_COMPARE_FORMAT);
}
void setPanels(const int t[2]) { servoTarget[0] = t[0]; servoTarget[1] = t[1]; }
bool panelsDone() { return servoAngle[0] == servoTarget[0] && servoAngle[1] == servoTarget[1]; }

void updateServos() {                      // 1 degree toward target per step
  bool shaking = state == CLEAN && step < 2 * SHAKE_PASSES;
  uint32_t interval = shaking ? (uint32_t)(SERVO_STEP_US / SHAKE_SPEEDUP) : SERVO_STEP_US;
  if (panelsDone() || micros() - lastServoStep < interval) return;
  lastServoStep = micros();
  for (uint8_t i = 0; i < 2; i++)
    if (servoAngle[i] != servoTarget[i]) writeServo(i, servoAngle[i] + (servoTarget[i] > servoAngle[i] ? 1 : -1));
}

bool landerDark() { return majority([](int i) { return light[i] < ABS_DARK || light[i] < bootLight[i] * LANDER_DARK_RATIO; }); }

// LED (PC13 = BIN2, on = LOW), used only while the motor driver is in standby. Its light reaches the
// sensors, so it stays off in the dark:  WAIT_DARK: short blip every 1 s = not dark yet, off = dark
// seen. WAIT_DOOR: double blip every 2 s. DOOR_OPENING: solid on for 5 s, then it drives.
// With LED_DEBUG (BIN2 moved off PC13) it blinks (state number + 1) times every 3 s, in every state.
void updateLed() {
  bool on;
  uint32_t t = millis() % 2000;
  if (LED_DEBUG) { uint32_t slot = (millis() % 3000) / 150; on = slot % 2 == 0 && slot / 2 <= (uint32_t)state; }
  else if (state == WAIT_DARK) on = !landerDark() && t % 1000 < 40;
  else if (state == WAIT_DOOR) on = t < 40 || (t > 200 && t < 240);
  else if (state == DOOR_OPENING) on = true;
  else return;
  digitalWrite(PIN_LED, on ? LOW : HIGH);
}

bool survivalCheck() {                     // true = tau too high: stop (motor driver to standby), stow
  if (!held(tau >= TAU_SURVIVAL, TAU_CONFIRM_MS)) return false;
  drive(0);
  setPanels(ANGLE_CLOSED);
  enter(SURVIVAL_CLOSE);
  return true;
}

void runState() {
  switch (state) {
    case WAIT_DARK:                        // sealed inside the lander
      if (held(landerDark(), DARK_CONFIRM_MS)) {
        memcpy(landerLight, light, sizeof(light));
        irSawDoor = irSees();
        enter(WAIT_DOOR);
      }
      break;
    case WAIT_DOOR:                        // light rises, or IR stops seeing the door
      if (held(majority([](int i) { return light[i] > landerLight[i] * DOOR_RATIO; }) || (irSawDoor && !irSees()),
               DOOR_CONFIRM_MS)) enter(DOOR_OPENING);
      break;
    case DOOR_OPENING:                     // let the ramp finish opening
      if (elapsed(DOOR_OPEN_WAIT_MS)) { drive(DRIVE_SPEED); enter(DRIVE_OUT); }
      break;
    case DRIVE_OUT:                        // then stop and open the panels
      if (elapsed(DRIVE_OUT_MS)) { drive(0); setPanels(ANGLE_OPEN); enter(OPEN_PANELS); }
      break;
    case OPEN_PANELS:                      // record normal light once panels are open
      if (panelsDone() && elapsed(1000)) { memcpy(normalLight, light, sizeof(light)); enter(HEARTBEAT); }
      break;
    case HEARTBEAT:                        // even steps = move, odd steps = pause
      if (survivalCheck()) break;
      if (step % 2 == 0) {
        int cm = HEARTBEAT_CM[step / 2];
        if (!moving) { drive(cm > 0 ? DRIVE_SPEED : -DRIVE_SPEED); moving = true; stateStart = millis(); }
        if (elapsed((uint32_t)(abs(cm) * MS_PER_CM))) { drive(0); moving = false; step++; stateStart = millis(); }
      } else if (elapsed(step == 2 * HB_STEPS - 1 ? HEARTBEAT_PAUSE_MS : BETWEEN_MOVES_MS)) {
        step = (step + 1) % (2 * HB_STEPS);
      }
      break;
    case SURVIVAL_CLOSE:                   // once closed, servos go limp: low power, no humming
      if (panelsDone() && micros() - lastServoStep > 300000) {   // 0.3 s to finish the last degree
        if (RELAX_SERVOS) for (uint8_t i = 0; i < 2; i++) servoTimer->setCaptureCompare(servoCh[i], 0, MICROSEC_COMPARE_FORMAT);
        enter(SURVIVAL_WAIT);
      }
      break;
    case SURVIVAL_WAIT:                    // only the sky clearing (tau dropping) ends survival
      if (held(tau < TAU_RECOVER, TAU_CONFIRM_MS)) {
        setPanels(ANGLE_PARTIAL);
        enter(CLEAN);
      }
      break;
    case CLEAN:                            // partial / closed x3, then full open
      if (survivalCheck() || !panelsDone()) break;
      step++;
      if (step < 2 * SHAKE_PASSES) setPanels(step % 2 ? ANGLE_CLOSED : ANGLE_PARTIAL);
      else if (step == 2 * SHAKE_PASSES) setPanels(ANGLE_OPEN);
      else enter(HEARTBEAT);
      break;
  }
}

void setup() {
  for (uint8_t p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_STBY}) pinMode(p, OUTPUT);
  pinMode(PIN_IR, INPUT_PULLUP);
  for (uint8_t i = 0; i < 4; i++) pinMode(PIN_LIGHT[i], INPUT_ANALOG);
  pinMode(PIN_LED, OUTPUT);
  drive(0);

  servoTimer = new HardwareTimer(TIM4);
  servoTimer->setOverflow(20000, MICROSEC_FORMAT);   // 50 Hz servo signal
  for (uint8_t i = 0; i < 2; i++) {
    servoCh[i] = STM_PIN_CHANNEL(pinmap_function(digitalPinToPinName(PIN_SERVO[i]), PinMap_PWM));
    servoTimer->setMode(servoCh[i], TIMER_OUTPUT_COMPARE_PWM1, PIN_SERVO[i]);
    writeServo(i, ANGLE_CLOSED[i]);
    servoTarget[i] = ANGLE_CLOSED[i];
  }
  servoTimer->resume();

  delay(1000);                             // settle, then take the power-on light reading
  readLights();
  memcpy(bootLight, light, sizeof(light));
  enter(WAIT_DARK);
}

void loop() {
  readLights();
  if (state >= HEARTBEAT) updateTau();
  updateServos();
  runState();
  updateLed();
}
