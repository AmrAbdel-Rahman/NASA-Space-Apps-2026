#define LED PC13   // Blue Pill LED, LOW = on

void blink(int onMs, int offMs) {
  digitalWrite(LED, LOW);  delay(onMs);
  digitalWrite(LED, HIGH); delay(offMs);
}

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
}

void loop() {
  blink(100, 150);
  blink(100, 1000);
}