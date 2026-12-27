#include <SPI.h>

#define POWER_ENABLE_PIN  7
#define CS_DAC            8

// DAC8814 channel addresses
#define DAC_CH_Z  0b00   // CH-A
#define DAC_CH_Y  0b01   // CH-B
#define DAC_CH_X  0b10   // CH-C
#define DAC_CH_B  0b11   // CH-D (BIAS)

#define FULL_SCALE_XYZ   10.0f
#define FULL_SCALE_BIAS   2.5f

bool powerEnabled = false;

// Send one 18-bit word to the DAC8814 via SPI1.
// addr: 2-bit channel address; code: 16-bit DAC value.
void dac8814_write(uint8_t addr, uint16_t code) {
    // Right-justified 18-bit word in 24 bits: [000000 A1 A0] [D15..D8] [D7..D0]
    uint8_t b0 = addr & 0x03;
    uint8_t b1 = (code >> 8) & 0xFF;
    uint8_t b2 = code & 0xFF;

    SPI1.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
    digitalWrite(CS_DAC, LOW);
    SPI1.transfer(b0);
    SPI1.transfer(b1);
    SPI1.transfer(b2);
    digitalWrite(CS_DAC, HIGH);
    SPI1.endTransaction();
}

// Convert voltage to 16-bit code and write to the specified DAC channel.
// Midscale (code 32768) = 0 V.
void dac8814_set_voltage(char ch, float voltage) {
    uint8_t addr;
    float full_scale;

    switch (ch) {
        case 'Z': case 'z': addr = DAC_CH_Z; full_scale = FULL_SCALE_XYZ;  break;
        case 'Y': case 'y': addr = DAC_CH_Y; full_scale = FULL_SCALE_XYZ;  break;
        case 'X': case 'x': addr = DAC_CH_X; full_scale = FULL_SCALE_XYZ;  break;
        case 'B': case 'b': addr = DAC_CH_B; full_scale = FULL_SCALE_BIAS; break;
        default:
            Serial.print("Unknown channel '");
            Serial.print(ch);
            Serial.println("' — use X, Y, Z, or B");
            return;
    }

    if (voltage >  full_scale) voltage =  full_scale;
    if (voltage < -full_scale) voltage = -full_scale;

    uint16_t code = (uint16_t)round((voltage / full_scale + 1.0f) * 32767.5f);
    dac8814_write(addr, code);

    Serial.print(ch);
    Serial.print(" = ");
    Serial.print(voltage, 3);
    Serial.print(" V  (code: ");
    Serial.print(code);
    Serial.println(")");
}

void zero_all_channels() {
    dac8814_write(DAC_CH_Z, 0x8000);
    dac8814_write(DAC_CH_Y, 0x8000);
    dac8814_write(DAC_CH_X, 0x8000);
    dac8814_write(DAC_CH_B, 0x8000);
}

void setup() {
    pinMode(POWER_ENABLE_PIN, OUTPUT);
    digitalWrite(POWER_ENABLE_PIN, LOW);

    pinMode(CS_DAC, OUTPUT);
    digitalWrite(CS_DAC, HIGH);

    SPI1.begin();
    Serial.begin(115200);
    Serial.println("STM DAC Test");
    Serial.println("Commands:");
    Serial.println("  t        — toggle power enable");
    Serial.println("  X <V>   — set X piezo (-10 to +10 V)");
    Serial.println("  Y <V>   — set Y piezo (-10 to +10 V)");
    Serial.println("  Z <V>   — set Z piezo (-10 to +10 V)");
    Serial.println("  B <V>   — set bias  (-2.5 to +2.5 V)");
    Serial.println("Power: OFF");
}

void loop() {
    if (Serial.available() > 0) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) return;

        char cmd = line.charAt(0);

        if (cmd == 't' || cmd == 'T') {
            powerEnabled = !powerEnabled;
            if (!powerEnabled) {
                zero_all_channels();
                delay(1);
            }
            digitalWrite(POWER_ENABLE_PIN, powerEnabled ? HIGH : LOW);
            if (powerEnabled) {
                delay(10);  // let LDOs settle before writing DAC
            }
            Serial.print("Power: ");
            Serial.println(powerEnabled ? "ON" : "OFF");
            return;
        }

        if (!powerEnabled) {
            Serial.println("Power is OFF — send 't' to enable");
            return;
        }

        // Expect format: "<channel> <voltage>"
        int space = line.indexOf(' ');
        if (space < 1) {
            Serial.println("Format: X 5.0  or  Z -3.2  or  B 1.0");
            return;
        }

        float voltage = line.substring(space + 1).toFloat();
        dac8814_set_voltage(cmd, voltage);
    }
}
