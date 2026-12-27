#include <SPI.h>
#include <math.h>

#define POWER_ENABLE_PIN  7
#define CS_ADC           10
#define BUSY_ADC          9
#define VREF             5.0    // ADR4550 reference voltage (double for Welford precision)

// LTC2440 32-bit output bit positions
#define LTC2440_BIT_EOC  31
#define LTC2440_BIT_DMY  30
#define LTC2440_BIT_SIG  29
#define LTC2440_BIT_MSB  28

// Speed/OSR selection via SDI (= MOSI in SPI mode).
// During the data output cycle, the first 5 SCK rising edges latch OSR4:OSR0
// from SDI. These are placed in bits [7:3] of the first MOSI byte (MSB first).
// Config byte = (OSR4<<7)|(OSR3<<6)|(OSR2<<5)|(OSR1<<4)|(OSR0<<3), bits[2:0] unused.
// Sending 0x00 is equivalent to tying SDI LOW -> OSR=256, ~880Hz (default).
// The programmed rate takes effect on the conversion FOLLOWING the current read.
// See Table 3 in the LTC2440 datasheet for OSR vs noise/ENOB details.
struct SpeedOption {
    const char* label;
    uint8_t     config;     // first MOSI byte
    uint16_t    osr;
    float       rate_hz;
    float       noise_uv;   // datasheet RMS noise in uV (e.g. 0.2 = 200 nV)
};

static const SpeedOption kSpeeds[] = {
    { "~3520 Hz  OSR 64     21.0 uV",      0x08,    64,  3520.0f, 21.0f   },
    { "~1760 Hz  OSR 128    3.5 uV",       0x10,   128,  1760.0f,  3.5f   },
    { "~880 Hz   OSR 256    2.0 uV  (default)", 0x00, 256, 880.0f, 2.0f   },
    { "~440 Hz   OSR 512    1.4 uV",       0x20,   512,   440.0f,  1.4f   },
    { "~220 Hz   OSR 1024   1.0 uV",       0x28,  1024,   220.0f,  1.0f   },
    { "~110 Hz   OSR 2048   750 nV",       0x30,  2048,   110.0f,  0.75f  },
    { "~55 Hz    OSR 4096   510 nV",       0x38,  4096,    55.0f,  0.51f  },
    { "~27.5 Hz  OSR 8192   375 nV",       0x40,  8192,    27.5f,  0.375f },
    { "~13.75 Hz OSR 16384  250 nV",       0x48, 16384,    13.75f, 0.25f  },
    { "~6.9 Hz   OSR 32768  200 nV  (slowest)", 0x78, 32768, 6.9f, 0.2f  },
};
static const int kNumSpeeds = sizeof(kSpeeds) / sizeof(kSpeeds[0]);

bool     powerEnabled   = false;
int      speedIndex     = 2;     // default: 880 Hz
uint8_t  warmupRemain   = 0;
#define  WARMUP_SAMPLES 30

// ---------------------------------------------------------------------------
// Noise accumulator — Welford's online algorithm.
// Uses double to avoid catastrophic cancellation: noise (~uV) on a ~1 V signal
// has only ~6 significant digits of separation, which float (7 digits) can't
// reliably resolve. Double gives 15+ digits.
// ---------------------------------------------------------------------------
struct NoiseAccum {
    uint32_t n;
    double   mean;
    double   M2;        // sum of squared deviations (for sample variance)
    uint32_t startMs;

    void reset() {
        n       = 0;
        mean    = 0.0;
        M2      = 0.0;
        startMs = millis();
    }

    void update(double v) {
        ++n;
        double delta  = v - mean;
        mean         += delta / n;
        M2           += delta * (v - mean);  // Welford: uses updated mean
    }

    // Standard deviation in uV, or -1 if fewer than 2 samples
    float stddevUv() const {
        if (n < 2) return -1.0f;
        return (float)(sqrt(M2 / (n - 1)) * 1e6);
    }

    float elapsedS() const { return (millis() - startMs) / 1000.0f; }
} accum;

// ---------------------------------------------------------------------------
// LTC2440 SPI read
// ---------------------------------------------------------------------------
int32_t ltc2440_read(uint8_t config) {
    while (digitalRead(BUSY_ADC) == HIGH);  // wait for conversion complete (BUSY LOW)

    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    digitalWrite(CS_ADC, LOW);

    uint32_t raw = 0;
    // First byte drives OSR config on MOSI; OSR4 is latched on 1st SCK rising edge.
    raw  = (uint32_t)SPI.transfer(config) << 24;
    raw |= (uint32_t)SPI.transfer(0x00)   << 16;
    raw |= (uint32_t)SPI.transfer(0x00)   <<  8;
    raw |= (uint32_t)SPI.transfer(0x00);

    digitalWrite(CS_ADC, HIGH);  // CS HIGH: triggers next conversion
    SPI.endTransaction();

    if (raw & (1UL << LTC2440_BIT_EOC))
        Serial.println(F("WARNING: EOC bit set -- data may not be valid"));

    bool sig = (raw >> LTC2440_BIT_SIG) & 1;
    bool msb = (raw >> LTC2440_BIT_MSB) & 1;
    if (sig == msb)
        Serial.println(sig ? F("OVERRANGE") : F("UNDERRANGE"));

    // Bits 28:5 are the 24-bit result MSB first; sign-extend from bit 23.
    int32_t code = (int32_t)((raw >> 5) & 0x00FFFFFF);
    if (code & 0x00800000) code |= 0xFF000000;
    return code;
}

double ltc2440_to_volts(int32_t code) {
    return (code / 8388608.0) * (VREF / 2.0);
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Print a uV value using the same unit as the datasheet column:
// >= 1 uV -> "X.XX uVrms", < 1 uV -> "XXX nVrms"
void printNoiseValue(float uv) {
    if (uv >= 1.0f) {
        Serial.print(uv, 2);
        Serial.print(F(" uVrms"));
    } else {
        Serial.print(uv * 1000.0f, 1);
        Serial.print(F(" nVrms"));
    }
}

void printNoiseReport() {
    float elapsed = accum.elapsedS();
    float measUv  = accum.stddevUv();

    Serial.println(F("\n--- Noise Report ---"));
    Serial.print(F("Window:    "));
    Serial.print(elapsed, 2);
    Serial.print(F(" s  ("));
    Serial.print(accum.n);
    Serial.println(F(" samples)"));

    if (measUv < 0.0f) {
        Serial.println(F("Not enough samples yet (need >= 2)."));
        accum.reset();
        return;
    }

    float expectedUv = kSpeeds[speedIndex].noise_uv;

    Serial.print(F("Mean:      "));
    Serial.print((float)accum.mean, 6);
    Serial.println(F(" V"));

    Serial.print(F("Measured:  "));
    printNoiseValue(measUv);
    Serial.println();

    Serial.print(F("Expected:  "));
    printNoiseValue(expectedUv);
    Serial.print(F("  (datasheet, OSR "));
    Serial.print(kSpeeds[speedIndex].osr);
    Serial.println(F(")"));

    Serial.print(F("Ratio:     "));
    float ratio = measUv / expectedUv;
    Serial.print(ratio, 2);
    Serial.print(F("x"));
    if      (ratio < 1.05f) Serial.println(F("  -- matches spec"));
    else if (ratio < 2.0f)  Serial.println(F("  -- slightly above spec (external noise?)"));
    else                    Serial.println(F("  -- well above spec (check input/board noise)"));

    accum.reset();
    Serial.println(F("Accumulator reset -- new window started."));
}

void printMenu() {
    Serial.println(F("\n--- LTC2440 ADC Test ---"));
    Serial.println(F("Commands:"));
    Serial.println(F("  t   : toggle power"));
    Serial.println(F("  0-9 : select output rate (resets noise window)"));
    Serial.println(F("  n   : print noise report & reset window"));
    Serial.println(F("  ?   : show this menu"));
    Serial.println(F("\nRates (fastest -> slowest):"));
    for (int i = 0; i < kNumSpeeds; i++) {
        Serial.print(F("  "));
        Serial.print(i);
        Serial.print(F(": "));
        Serial.print(kSpeeds[i].label);
        if (i == speedIndex) Serial.print(F("  <--"));
        Serial.println();
    }
    Serial.print(F("\nPower: "));
    Serial.println(powerEnabled ? F("ON") : F("OFF"));
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
    pinMode(POWER_ENABLE_PIN, OUTPUT);
    digitalWrite(POWER_ENABLE_PIN, LOW);

    pinMode(CS_ADC, OUTPUT);
    digitalWrite(CS_ADC, HIGH);
    pinMode(BUSY_ADC, INPUT);

    SPI.begin();
    Serial.begin(115200);
    accum.reset();
    printMenu();
}

void loop() {
    while (Serial.available() > 0) {
        char c = Serial.read();
        if (c == 't') {
            powerEnabled = !powerEnabled;
            digitalWrite(POWER_ENABLE_PIN, powerEnabled ? HIGH : LOW);
            if (powerEnabled) {
                Serial.println(F("Power: ON (settling 500ms...)"));
                delay(500);
                accum.reset();
                warmupRemain = WARMUP_SAMPLES;
                Serial.println(F("Ready."));
            } else {
                Serial.println(F("Power: OFF"));
            }
        } else if (c >= '0' && c <= '9') {
            int idx = c - '0';
            if (idx < kNumSpeeds) {
                speedIndex = idx;
                accum.reset();
                Serial.print(F("Speed: "));
                Serial.println(kSpeeds[speedIndex].label);
            }
        } else if (c == 'n') {
            printNoiseReport();
        } else if (c == '?') {
            printMenu();
        }
    }

    if (!powerEnabled) return;

    int32_t code    = ltc2440_read(kSpeeds[speedIndex].config);
    double  voltage = ltc2440_to_volts(code);

    if (warmupRemain > 0) {
        --warmupRemain;
        Serial.print(F("(warmup) "));
    } else {
        accum.update(voltage);
    }

    Serial.print(code);
    Serial.print(F(", "));
    Serial.println((float)voltage, 6);
}
