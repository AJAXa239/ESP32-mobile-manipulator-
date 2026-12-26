const int JOY_X = A0;
const int JOY_Y = A1;

void setup() {
  Serial.begin(115200);

  for (int pin = 2; pin <= 8; pin++) {
    pinMode(pin, INPUT_PULLUP);
  }

  Serial.println("JOYSTICK_READY");
}

void loop() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);

  Serial.print(x);
  Serial.print(",");
  Serial.print(y);

  // Pins 2-8 = A, B, C, D, E, F, K (pressed = 1)
  for (int pin = 2; pin <= 8; pin++) {
    Serial.print(",");
    Serial.print(digitalRead(pin) == LOW ? 1 : 0);
  }

  Serial.println();
  delay(50);
}
