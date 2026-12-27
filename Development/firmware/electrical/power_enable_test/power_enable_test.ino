#define POWER_ENABLE_PIN 7

bool powerEnabled = false;

void setup() {
  pinMode(POWER_ENABLE_PIN, OUTPUT);
  digitalWrite(POWER_ENABLE_PIN, LOW);
  Serial.begin(9600);
  Serial.println("STM Power Enable Control");
  Serial.println("Send 't' to toggle power enable (Pin 7)");
  Serial.print("Current state: OFF\n");
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 't') {
      powerEnabled = !powerEnabled;
      digitalWrite(POWER_ENABLE_PIN, powerEnabled ? HIGH : LOW);
      Serial.print("Power enable: ");
      Serial.println(powerEnabled ? "ON" : "OFF");
    }
  }
}
