/*
 * Salinity Sensing Platform — Rev 3.4 (Noise-Hardened NAU7802 24-Bit Front-End)
 * Author: Vishesh Goyal | Science Olympiad Detector Building (2nd Place State)
 *
 * Hardware Match (Rev 3.4 Schematic):
 *   - Power: 5V_IN -> F1 (500mA PTC) -> D1 (1N5819 Schottky) -> C1/C2 -> +5V_REG
 *   - Probe Excitation (Ratiometric): NAU7802 AVDD (3.0V LDO) -> R_ref (10k 0.1%) -> Probe -> STAR GND
 *   - Protection & Conditioning: D2 (PESD5V0 TVS) -> FB1 (600R@100MHz) -> U1A (MCP6002 buffer) -> RC LPF (10k/1uF, fc=15.9Hz)
 *   - External ADC: U2 Nuvoton NAU7802 (24-bit Delta-Sigma, I2C addr 0x2A, returns signed int32_t)
 *       SDA -> A4, SCL -> A5 (4.7k pull-ups), DRDY -> D2
 *       VIN1P <- RC Filter Out, VIN1N <- STAR GND (Single-ended, PGA=1x, 10 SPS for -90 dB 50/60 Hz rejection)
 *   - Zone Indicator LEDs (Zero pin conflict with I2C):
 *       D7 = LED_LOW  (Red)
 *       D8 = LED_MID  (Green)
 *       D9 = LED_HIGH (Blue)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_NAU7802.h>

// ---- Pin Map (Matches Rev 3.4 Schematic) ----
constexpr uint8_t PIN_NAU_DRDY = 2;
constexpr uint8_t PIN_LED_LOW  = 7;   // Red
constexpr uint8_t PIN_LED_MID  = 8;   // Green
constexpr uint8_t PIN_LED_HIGH = 9;   // Blue

// ---- NAU7802 Full-Scale Conversion Constants ----
// Single-ended input on VIN1P (0..AVDD) with VIN1N = AVSS (0V), PGA = 1x.
// 24-bit signed two's complement range: [-2^23, +2^23 - 1] -> full-scale positive = 8388607 counts.
// Note: Full-scale differential input at PGA=1 is +/- 0.5 * AVDD (~ +/-1.5V) or calibrated against reference;
// scale V_FS_CALIBRATED during bench 2-point calibration with a precision multimeter.
constexpr float   AVDD_NOMINAL_V   = 3.000f;
constexpr float   ADC_FULL_SCALE_V = 1.500f;       // +/-0.5 * AVDD at PGA=1x
constexpr float   ADC_MAX_COUNTS   = 8388607.0f;   // 2^23 - 1
constexpr uint8_t BURST_SAMPLES    = 16;
constexpr uint8_t TRIM_EACH_SIDE   = 3;            // Discard 3 lowest + 3 highest (trimmed mean)
constexpr uint16_t DRDY_TIMEOUT_MS = 300;

// ---- Empirical Calibration: ppm = A*V^2 + B*V + C (0–5000 ppm NaCl) ----
// Fit these coefficients from >=6 known NaCl standards (0, 500, 1000, 2000, 3500, 5000 ppm).
constexpr float CAL_A =  210.4f;
constexpr float CAL_B = -1820.5f;
constexpr float CAL_C =  5180.0f;

// ---- Zone Thresholds with Hysteresis (Prevents LED Flicker at Boundaries) ----
constexpr int LOW_MAX_PPM  = 1500;
constexpr int MID_MAX_PPM  = 3500;
constexpr int HYST_PPM     = 20;

enum SalinityZone : uint8_t { ZONE_LOW = 0, ZONE_MID = 1, ZONE_HIGH = 2 };
SalinityZone currentZone = ZONE_LOW;

Adafruit_NAU7802 nau;

void sortInt32(int32_t *arr, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    int32_t key = arr[i];
    int8_t j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
}

bool readSampleTimeout(int32_t &outRaw) {
  uint32_t t0 = millis();
  while (!nau.available()) {
    if (millis() - t0 > DRDY_TIMEOUT_MS) {
      return false;
    }
    delay(1);
  }
  outRaw = nau.read();
  return true;
}

bool readTrimmedMeanRaw(int32_t &meanRaw) {
  int32_t buf[BURST_SAMPLES];
  for (uint8_t i = 0; i < BURST_SAMPLES; i++) {
    if (!readSampleTimeout(buf[i])) {
      return false;
    }
  }
  sortInt32(buf, BURST_SAMPLES);

  int64_t sum = 0;
  uint8_t kept = 0;
  for (uint8_t i = TRIM_EACH_SIDE; i < (BURST_SAMPLES - TRIM_EACH_SIDE); i++) {
    sum += buf[i];
    kept++;
  }
  meanRaw = static_cast<int32_t>(sum / kept);
  return true;
}

float rawToVoltage(int32_t raw24) {
  // Clamp negative zero-drift noise to 0 V for single-ended conductivity divider
  if (raw24 < 0) raw24 = 0;
  return (static_cast<float>(raw24) / ADC_MAX_COUNTS) * ADC_FULL_SCALE_V;
}

int voltageToPpm(float v) {
  float ppm = (CAL_A * v * v) + (CAL_B * v) + CAL_C;
  return static_cast<int>(constrain(round(ppm), 0.0f, 5000.0f));
}

void updateZoneLeds(int ppm) {
  switch (currentZone) {
    case ZONE_LOW:
      if (ppm > LOW_MAX_PPM + HYST_PPM) currentZone = (ppm > MID_MAX_PPM + HYST_PPM) ? ZONE_HIGH : ZONE_MID;
      break;
    case ZONE_MID:
      if (ppm <= LOW_MAX_PPM - HYST_PPM)      currentZone = ZONE_LOW;
      else if (ppm > MID_MAX_PPM + HYST_PPM)  currentZone = ZONE_HIGH;
      break;
    case ZONE_HIGH:
      if (ppm <= MID_MAX_PPM - HYST_PPM) currentZone = (ppm <= LOW_MAX_PPM - HYST_PPM) ? ZONE_LOW : ZONE_MID;
      break;
  }

  digitalWrite(PIN_LED_LOW,  (currentZone == ZONE_LOW)  ? HIGH : LOW);
  digitalWrite(PIN_LED_MID,  (currentZone == ZONE_MID)  ? HIGH : LOW);
  digitalWrite(PIN_LED_HIGH, (currentZone == ZONE_HIGH) ? HIGH : LOW);
}

void blinkFaultPattern() {
  for (uint8_t k = 0; k < 3; k++) {
    digitalWrite(PIN_LED_LOW, HIGH);
    digitalWrite(PIN_LED_MID, LOW);
    digitalWrite(PIN_LED_HIGH, HIGH);
    delay(150);
    digitalWrite(PIN_LED_LOW, LOW);
    digitalWrite(PIN_LED_HIGH, LOW);
    delay(150);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);  // Standard 100 kHz I2C for high noise immunity

  pinMode(PIN_NAU_DRDY, INPUT);
  pinMode(PIN_LED_LOW,  OUTPUT);
  pinMode(PIN_LED_MID,  OUTPUT);
  pinMode(PIN_LED_HIGH, OUTPUT);

  if (!nau.begin()) {
    Serial.println(F("ERROR: NAU7802 not detected on I2C (0x2A). Check wiring/pull-ups."));
    while (true) { blinkFaultPattern(); }
  }

  // Configure ratiometric 3.0V internal LDO, 1x PGA, 10 SPS (-90 dB 50/60 Hz rejection)
  nau.setLDO(NAU7802_3V0);
  nau.setGain(NAU7802_GAIN_1);
  nau.setRate(NAU7802_RATE_10SPS);

  // Run internal offset & gain calibration and flush initial settling conversions
  while (!nau.calibrate(NAU7802_CALMOD_INTERNAL)) {
    delay(100);
  }
  for (uint8_t i = 0; i < 10; i++) {
    int32_t dummy = 0;
    readSampleTimeout(dummy);
  }

  Serial.println(F("Salinity Detector Rev 3.4 (NAU7802 24-bit I2C) Ready"));
  Serial.println(F("raw_counts,voltage_V,salinity_ppm,zone"));
}

void loop() {
  int32_t raw = 0;
  if (!readTrimmedMeanRaw(raw)) {
    Serial.println(F("WARN: NAU7802 conversion timeout"));
    blinkFaultPattern();
    return;
  }

  float voltage = rawToVoltage(raw);
  int   ppm     = voltageToPpm(voltage);
  updateZoneLeds(ppm);

  // Round displayed ppm to nearest 10 ppm (matches competition calibration spec)
  int ppmRounded = ((ppm + 5) / 10) * 10;

  Serial.print(raw);
  Serial.print(',');
  Serial.print(voltage, 5);
  Serial.print(',');
  Serial.print(ppmRounded);
  Serial.print(',');
  Serial.println(currentZone == ZONE_LOW ? F("LOW") : (currentZone == ZONE_MID ? F("MID") : F("HIGH")));
}
