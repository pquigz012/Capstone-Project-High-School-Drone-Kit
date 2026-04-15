#include <Arduino.h>

// ===== Pin wiring =====
#define PIN_STBY 18
#define PIN_AIN1 33
#define PIN_AIN2 5
#define PIN_PWMA 32

void setup() {
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, LOW);

  digitalWrite(PIN_PWMA, HIGH);
}

void loop() {
}
