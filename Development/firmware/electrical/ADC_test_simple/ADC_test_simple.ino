#include <SPI.h>

#define POWER_ENABLE_PIN  7
#define CS_ADC           10
#define BUSY_ADC          9
#define VREF             5.0f   // ADR4550 reference voltage

bool powerEnabled = false;

// LTC2440 32-bit output bit positions
#define LTC2440_BIT_EOC  31
#define LTC2440_BIT_DMY  30
#define LTC2440_BIT_SIG  29
#define LTC2440_BIT_MSB  28

// Read one conversion result. Blocks until BUSY goes LOW.
// Returns signed 24-bit code (sign-extended to int32_t).
int32_t ltc2440_read() {
    while (digitalRead(BUSY_ADC) == HIGH);  // wait for conversion complete

    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    digitalWrite(CS_ADC, LOW);

    uint32_t raw = 0;
    raw  = (uint32_t)SPI.transfer(0x00) << 24;
    raw |= (uint32_t)SPI.transfer(0x00) << 16;
    raw |= (uint32_t)SPI.transfer(0x00) << 8;
    raw |= (uint32_t)SPI.transfer(0x00);

    digitalWrite(CS_ADC, HIGH);  // CS HIGH triggers next conversion automatically
    SPI.endTransaction();

    // Check status bits
    if (raw & (1UL << LTC2440_BIT_EOC)) {
        Serial.println("WARNING: EOC bit set — data may not be valid");
    }

    bool sig = (raw >> LTC2440_BIT_SIG) & 1;
    bool msb = (raw >> LTC2440_BIT_MSB) & 1;
    if (sig == msb) {
        Serial.println(sig ? "OVERRANGE" : "UNDERRANGE");
    }

    // Extract 24-bit result from bits 28:5
    int32_t code = (int32_t)((raw >> 5) & 0x00FFFFFF);

    // Sign-extend from bit 23
    if (code & 0x00800000) code |= 0xFF000000;

    return code;
}

// Convert signed 24-bit code to input voltage.
// Range: -VREF/2 to +VREF/2 (i.e. -2.5V to +2.5V with ADR4550).
float ltc2440_to_volts(int32_t code) {
    return (code / 8388608.0f) * (VREF / 2.0f);
}

void setup() {
    pinMode(POWER_ENABLE_PIN, OUTPUT);
    digitalWrite(POWER_ENABLE_PIN, LOW);

    pinMode(CS_ADC, OUTPUT);
    digitalWrite(CS_ADC, HIGH);
    pinMode(BUSY_ADC, INPUT);

    SPI.begin();
    Serial.begin(115200);
    Serial.println("STM Controller");
    Serial.println("Send 't' to toggle power enable (Pin 7)");
    Serial.println("Power: OFF");
}

void loop() {
    if (Serial.available() > 0) {
        char c = Serial.read();
        if (c == 't') {
            powerEnabled = !powerEnabled;
            digitalWrite(POWER_ENABLE_PIN, powerEnabled ? HIGH : LOW);
            Serial.print("Power: ");
            Serial.println(powerEnabled ? "ON" : "OFF");
        }
    }

    if (!powerEnabled) return;

    int32_t code = ltc2440_read();
    float voltage = ltc2440_to_volts(code);

    Serial.print(code);
    Serial.print(", ");
    Serial.println(voltage, 6);

    delay(1000);
}
