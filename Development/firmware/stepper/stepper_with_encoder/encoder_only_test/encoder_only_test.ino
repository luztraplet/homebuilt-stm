#include <SPI.h>

const int CS_PIN = 10;
const uint16_t READ_ANGLE_CMD = 0xFFFF;

SPISettings spiSettings(4000000, MSBFIRST, SPI_MODE1);

// 60 Hz sampling interval (1,000,000 us / 60 = 16,667 us)
const unsigned long SAMPLE_INTERVAL_US = 16667;
unsigned long lastSampleTime = 0;

bool isRecording = true;

uint16_t readRawAngle() {
  SPI.beginTransaction(spiSettings);

  digitalWrite(CS_PIN, LOW);
  SPI.transfer16(READ_ANGLE_CMD);
  digitalWrite(CS_PIN, HIGH);

  delayMicroseconds(1);

  digitalWrite(CS_PIN, LOW);
  uint16_t response = SPI.transfer16(0x0000);
  digitalWrite(CS_PIN, HIGH);

  SPI.endTransaction();

  return response & 0x3FFF;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  SPI.begin();

  // Print CSV Header for Python/Pandas parsing
  Serial.println("timestamp_ms,raw_angle,angle_deg");
}

void loop() {
  // Listen for 'q' command to halt recording
  if (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == 'q' || ch == 'Q') {
      isRecording = false;
      Serial.println("# RECORDING_STOPPED");
    }
  }

  // 60 Hz Non-blocking acquisition loop
  if (isRecording) {
    unsigned long currentMicros = micros();
    if (currentMicros - lastSampleTime >= SAMPLE_INTERVAL_US) {
      lastSampleTime = currentMicros;

      unsigned long timestampMs = millis();
      uint16_t rawAngle = readRawAngle();
      float angleDegrees = (rawAngle / 16384.0f) * 360.0f;

      // Print row: timestamp_ms, raw_angle, angle_deg
      Serial.print(timestampMs);
      Serial.print(',');
      Serial.print(rawAngle);
      Serial.print(',');
      Serial.println(angleDegrees, 2);
    }
  }
}