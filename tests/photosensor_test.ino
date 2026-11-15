/*
 * Photosensor test - nothing else connected or used.
 * The on-board LED (PC13) blinks faster the more light the sensors see.
 *
 *   ~10 blinks/s = bright      ~1 blink/s = dark / reading ~0
 *
 * Wiring, each sensor:  3.3V -> photosensor -> pin -> 10k resistor -> GND
 * Pins: PA4, PA5, PA6, PA7 (marked A4..A7 on the board)
 *
 * TEST_SENSOR = -1 : uses the brightest of all 4 sensors
 * TEST_SENSOR = 0..3 : uses only that one (0 = PA4, 1 = PA5, 2 = PA6, 3 = PA7)
 *
 * Quick check without sensors: jumper 3.3V straight to PA4 -> LED must blink fast.
 */
 
const int TEST_SENSOR = -1;
 
const uint8_t PIN_LIGHT[4] = {PA4, PA5, PA6, PA7};
const uint8_t PIN_LED = PC13;   // on when LOW
 
int readLight() {
  if (TEST_SENSOR >= 0) return analogRead(PIN_LIGHT[TEST_SENSOR]);
  int best = 0;
  for (int i = 0; i < 4; i++) {
    int v = analogRead(PIN_LIGHT[i]);
    if (v > best) best = v;
  }
  return best;
}
 
void setup() {
  pinMode(PIN_LED, OUTPUT);
  for (int i = 0; i < 4; i++) pinMode(PIN_LIGHT[i], INPUT_ANALOG);
}
 
void loop() {
  int light = readLight();                                   // 0..1023
  int halfPeriod = map(constrain(light, 0, 1023), 0, 1023, 500, 50);
 
  digitalWrite(PIN_LED, LOW);    // on
  delay(halfPeriod);
  digitalWrite(PIN_LED, HIGH);   // off
  delay(halfPeriod);
}
 
